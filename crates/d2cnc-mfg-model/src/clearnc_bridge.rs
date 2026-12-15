//! Read-only ClearNC CAM IR bridge on top of Layer 2 [`MfgPartModel`].
//!
//! Extracts:
//! - Intra-part [`FeatureDeduplication`] patterns (`MirrorPair`, `BoltCircle`, `LinearGrid`,
//!   `Repeated`) into typed ClearNC `apply` transform and `macro` hints (preserving climb-milling
//!   reversal flags for mirrored placements).
//! - [`FeatureGraph`] `Contains` parent-before-child machining precedence order.
//! - Exact 2D pocket, open-slot, through-cutout, and boss contours (`outer` + `islands`) with
//!   analytical circular-arc `bulge = tan(sweep / 4)` values directly from Tier 0 [`MfgLoop`]
//!   and [`MfgEdge`] geometry.
//!
//! Strictly read-only — ZERO changes to SolidCore STEP parsing or synchronous quote latency.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::ids::EdgeId;
use crate::math::{cross, dot, orthonormal_basis, sub, unit};
use crate::model::MfgPartModel;
use crate::tier0::{CurveClass, FaceAdjacencyGraph, LoopRole, MfgEdge, MfgFace, MfgLoop, SurfaceClass};
use crate::tier1::{
    FeatureGraph, FeaturePrototype, FeatureRelationKind, MfgFeature, MfgFeatureKind, PatternKind,
};

const ENDPOINT_TOL_MM: f64 = 0.02;

/// One vertex of a closed 2D ClearNC polyline/polygon contour.
///
/// `bulge` follows the standard DXF / ClearNC convention (`tan(sweep_angle / 4)`):
/// - `None` (or `0.0`): straight line segment from this vertex to the next vertex.
/// - `Some(b > 0.0)`: counter-clockwise circular arc to the next vertex.
/// - `Some(b < 0.0)`: clockwise circular arc to the next vertex.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncVertex2D {
    pub x: f64,
    pub y: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bulge: Option<f64>,
}

/// Exact 2D contour extracted from a planar milling feature floor/opening loop in local setup coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncContour2D {
    pub feature_id: u32,
    pub kind: String,
    pub approach_dir: [f64; 3],
    pub origin_mm: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub depth_mm: f64,
    pub floor_z_mm: f64,
    pub outer: Vec<ClearncVertex2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub islands: Vec<Vec<ClearncVertex2D>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_corner_radius_mm: Option<f64>,
}

/// Typed ClearNC `apply` / `macro` transform hint derived from [`FeatureDeduplication`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ClearncTransformHint {
    Single,
    Mirror {
        /// `"mirror_x"` or `"mirror_y"` (or `"mirror_plane"` for oblique symmetry planes).
        apply_op: String,
        plane_origin_mm: [f64; 3],
        plane_normal: [f64; 3],
        symmetry_plane_index: usize,
        reverse_contour_for_climb: bool,
    },
    BoltCircle {
        count: usize,
        radius_mm: f64,
        center_mm: [f64; 3],
        start_angle_deg: f64,
    },
    LinearGrid {
        rows: usize,
        cols: usize,
        pitch_x_mm: f64,
        pitch_y_mm: f64,
        origin_mm: [f64; 3],
    },
    MacroRepeat {
        count: usize,
        anchors_mm: Vec<[f64; 3]>,
        mirrored_flags: Vec<bool>,
    },
}

/// Deduplicated feature prototype projected for ClearNC `macro` + `apply` emission.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncPatternGroup {
    pub prototype_id: u32,
    pub macro_name: String,
    pub kind_tag: String,
    pub is_compound: bool,
    pub representative_feature_id: u32,
    pub member_feature_ids: Vec<u32>,
    pub placement_feature_ids: Vec<u32>,
    pub transform: ClearncTransformHint,
    pub has_obstructed_placement: bool,
}

/// Directed parent-before-child machining order edge from `FeatureGraph::Contains`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClearncPrecedenceEdge {
    pub parent_feature_id: u32,
    pub parent_kind: String,
    pub child_feature_id: u32,
    pub child_kind: String,
}

/// Complete read-only ClearNC geometric & pattern bridge extracted from [`MfgPartModel`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncMfgBridge {
    pub patterns: Vec<ClearncPatternGroup>,
    pub precedence_edges: Vec<ClearncPrecedenceEdge>,
    pub machining_order: Vec<u32>,
    pub contours: Vec<ClearncContour2D>,
}

impl ClearncMfgBridge {
    /// Translate all 3D contour origins by `delta_mm` (for example `-raw_part_center_mm` to align
    /// raw STEP B-Rep contours 1:1 with `d2cnc-milling-cam`'s centered `part_mm` coordinate frame).
    /// Local 2D vertices (`outer`, `islands`) are already relative to `origin_mm`, so shifting
    /// `origin_mm` moves every polygon and arc bulge losslessly.
    pub fn translated(&self, delta_mm: [f64; 3]) -> Self {
        let mut out = self.clone();
        if delta_mm[0].abs() <= 1e-9 && delta_mm[1].abs() <= 1e-9 && delta_mm[2].abs() <= 1e-9 {
            return out;
        }
        for c in &mut out.contours {
            c.origin_mm = round_vec3([
                c.origin_mm[0] + delta_mm[0],
                c.origin_mm[1] + delta_mm[1],
                c.origin_mm[2] + delta_mm[2],
            ]);
            let proj = dot(c.origin_mm, c.approach_dir);
            c.floor_z_mm = match c.kind.as_str() {
                "raised_boss" | "through_cutout" => round3(proj - c.depth_mm),
                "outer_profile" => round3(c.floor_z_mm + dot(delta_mm, c.approach_dir)),
                _ => round3(proj),
            };
        }
        out
    }
}

impl MfgPartModel {
    /// Extract ClearNC pattern hints (`apply` / `macro`), `Contains` machining precedence order,
    /// and exact 2D polygon+arc contours for milling pockets, slots, cutouts, and bosses.
    pub fn clearnc_bridge(&self) -> ClearncMfgBridge {
        let graph = self.feature_graph();
        let dedup = self.feature_dedup();
        let topo = self.topology();
        let sym = self.symmetry();

        let patterns: Vec<ClearncPatternGroup> = dedup
            .prototypes
            .iter()
            .filter(|proto| !proto.placements.is_empty())
            .map(|proto| build_pattern_group(proto, sym))
            .collect();

        let (precedence_edges, machining_order) = compute_precedence(graph);

        let mut contours = Vec::new();
        for feat in &graph.features {
            if let Some(contour) = extract_feature_contour(feat, topo) {
                contours.push(contour);
            }
        }
        contours.extend(extract_outer_profile_contours(topo));

        ClearncMfgBridge {
            patterns,
            precedence_edges,
            machining_order,
            contours,
        }
    }
}

fn build_pattern_group(
    proto: &FeaturePrototype,
    sym: &crate::tier0::SymmetryMap,
) -> ClearncPatternGroup {
    let first = &proto.placements[0];
    let macro_name = format!(
        "proto_{}_{}",
        proto.id.0,
        sanitize_ident(&proto.kind_tag)
    );
    let has_obstructed_placement = proto
        .placements
        .iter()
        .any(|pl| !pl.local_clearance.is_clear);
    let placement_feature_ids: Vec<u32> = proto.placements.iter().map(|pl| pl.feature_id.0).collect();
    let member_feature_ids: Vec<u32> = first.member_feature_ids.iter().map(|id| id.0).collect();

    let transform = match proto.pattern {
        PatternKind::Single => ClearncTransformHint::Single,
        PatternKind::MirrorPair {
            symmetry_plane_index,
        } => {
            let (origin, normal, apply_op) = sym
                .planes
                .get(symmetry_plane_index)
                .map(|plane| {
                    let n = plane.normal;
                    let op = if n[0].abs() >= 0.99 {
                        "mirror_x".to_string()
                    } else if n[1].abs() >= 0.99 {
                        "mirror_y".to_string()
                    } else {
                        "mirror_plane".to_string()
                    };
                    (round_vec3(plane.origin), round_vec3(n), op)
                })
                .unwrap_or(([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], "mirror_x".to_string()));
            let reverse_contour_for_climb = proto.placements.iter().any(|pl| pl.is_mirrored);
            ClearncTransformHint::Mirror {
                apply_op,
                plane_origin_mm: origin,
                plane_normal: normal,
                symmetry_plane_index,
                reverse_contour_for_climb,
            }
        }
        PatternKind::BoltCircle {
            count,
            radius_mm,
            center_mm,
        } => {
            let dx = first.anchor_mm[0] - center_mm[0];
            let dy = first.anchor_mm[1] - center_mm[1];
            let start_angle_deg = round3(dy.atan2(dx).to_degrees());
            ClearncTransformHint::BoltCircle {
                count,
                radius_mm: round3(radius_mm),
                center_mm: round_vec3(center_mm),
                start_angle_deg,
            }
        }
        PatternKind::LinearGrid {
            rows,
            cols,
            pitch_x_mm,
            pitch_y_mm,
        } => ClearncTransformHint::LinearGrid {
            rows,
            cols,
            pitch_x_mm: round3(pitch_x_mm),
            pitch_y_mm: round3(pitch_y_mm),
            origin_mm: round_vec3(first.anchor_mm),
        },
        PatternKind::Repeated { count } => ClearncTransformHint::MacroRepeat {
            count,
            anchors_mm: proto
                .placements
                .iter()
                .map(|pl| round_vec3(pl.anchor_mm))
                .collect(),
            mirrored_flags: proto.placements.iter().map(|pl| pl.is_mirrored).collect(),
        },
    };

    ClearncPatternGroup {
        prototype_id: proto.id.0,
        macro_name,
        kind_tag: proto.kind_tag.clone(),
        is_compound: proto.is_compound,
        representative_feature_id: first.feature_id.0,
        member_feature_ids,
        placement_feature_ids,
        transform,
        has_obstructed_placement,
    }
}

fn compute_precedence(graph: &FeatureGraph) -> (Vec<ClearncPrecedenceEdge>, Vec<u32>) {
    let mut edges = Vec::new();
    let mut adj: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut indegree: BTreeMap<u32, usize> = BTreeMap::new();

    for feat in &graph.features {
        if matches!(feat.kind, MfgFeatureKind::SheetPanel(_)) {
            continue;
        }
        indegree.insert(feat.id.0, 0);
    }

    let mut seen: HashSet<(u32, u32)> = HashSet::new();
    for rel in graph.contains_relations() {
        if !matches!(rel.kind, FeatureRelationKind::Contains) {
            continue;
        }
        let p = rel.from.0;
        let c = rel.to.0;
        if p == c || !indegree.contains_key(&p) || !indegree.contains_key(&c) || !seen.insert((p, c))
        {
            continue;
        }
        let pf = graph.feature(rel.from);
        let cf = graph.feature(rel.to);
        edges.push(ClearncPrecedenceEdge {
            parent_feature_id: p,
            parent_kind: pf.kind.kind_tag().to_string(),
            child_feature_id: c,
            child_kind: cf.kind.kind_tag().to_string(),
        });
        adj.entry(p).or_default().push(c);
        *indegree.entry(c).or_insert(0) += 1;
    }

    edges.sort_by_key(|e| (e.parent_feature_id, e.child_feature_id));
    for children in adj.values_mut() {
        children.sort_unstable();
    }

    let mut ready: BTreeSet<u32> = indegree
        .iter()
        .filter_map(|(&id, &deg)| (deg == 0).then_some(id))
        .collect();
    let mut order = Vec::with_capacity(indegree.len());
    while let Some(id) = ready.pop_first() {
        order.push(id);
        if let Some(children) = adj.get(&id) {
            for &c in children {
                if let Some(deg) = indegree.get_mut(&c) {
                    *deg = deg.saturating_sub(1);
                    if *deg == 0 {
                        ready.insert(c);
                    }
                }
            }
        }
    }
    for (&id, &deg) in &indegree {
        if deg > 0 && !order.contains(&id) {
            order.push(id);
        }
    }
    (edges, order)
}

fn extract_feature_contour(
    feat: &MfgFeature,
    topo: &FaceAdjacencyGraph,
) -> Option<ClearncContour2D> {
    match &feat.kind {
        MfgFeatureKind::Pocket(p) => {
            let floor_id = *p.floor_faces.first()?;
            let floor = topo.face(floor_id);
            let outer_loop = floor.loops.iter().find(|l| l.is_outer)?;
            let approach = unit(p.opening_normal).unwrap_or([0.0, 0.0, 1.0]);
            let (origin, x_axis, y_axis) = local_frame(floor.centroid_mm, approach);
            let outer = extract_loop_2d(outer_loop, topo, origin, x_axis, y_axis, approach)?;
            let mut own_faces: HashSet<u32> = HashSet::new();
            for &fid in p
                .floor_faces
                .iter()
                .chain(p.wall_faces.iter())
                .chain(p.corner_fillet_faces.iter())
                .chain(p.island_faces.iter())
            {
                own_faces.insert(fid.0);
            }
            if has_overhanging_roof(
                &own_faces,
                approach,
                p.floor_level_mm,
                origin,
                x_axis,
                y_axis,
                &outer,
                topo,
            ) {
                return None;
            }
            let mut islands = Vec::new();
            for lp in &floor.loops {
                if !lp.is_outer && matches!(lp.role, LoopRole::ProtrudingIsland) {
                    if let Some(island_verts) =
                        extract_loop_2d(lp, topo, origin, x_axis, y_axis, approach)
                    {
                        islands.push(island_verts);
                    }
                }
            }
            Some(ClearncContour2D {
                feature_id: feat.id.0,
                kind: "pocket".to_string(),
                approach_dir: round_vec3(approach),
                origin_mm: round_vec3(origin),
                x_axis: round_vec3(x_axis),
                y_axis: round_vec3(y_axis),
                depth_mm: round3(p.depth_mm),
                floor_z_mm: round3(p.floor_level_mm),
                outer,
                islands,
                min_corner_radius_mm: p.min_corner_radius_mm.map(round3),
            })
        }
        MfgFeatureKind::OpenSlot(s) => {
            let floor_id = *s.floor_faces.first()?;
            let floor = topo.face(floor_id);
            let outer_loop = floor.loops.iter().find(|l| l.is_outer)?;
            let approach = unit(s.opening_normal).unwrap_or([0.0, 0.0, 1.0]);
            let floor_level = dot(floor.centroid_mm, approach);
            let (origin, x_axis, y_axis) = local_frame(floor.centroid_mm, approach);
            let outer = extract_loop_2d(outer_loop, topo, origin, x_axis, y_axis, approach)?;
            let mut own_faces: HashSet<u32> = HashSet::new();
            for &fid in s.floor_faces.iter().chain(s.wall_faces.iter()) {
                own_faces.insert(fid.0);
            }
            if has_overhanging_roof(
                &own_faces,
                approach,
                floor_level,
                origin,
                x_axis,
                y_axis,
                &outer,
                topo,
            ) {
                return None;
            }
            Some(ClearncContour2D {
                feature_id: feat.id.0,
                kind: "open_slot".to_string(),
                approach_dir: round_vec3(approach),
                origin_mm: round_vec3(origin),
                x_axis: round_vec3(x_axis),
                y_axis: round_vec3(y_axis),
                depth_mm: round3(s.depth_mm),
                floor_z_mm: round3(floor_level),
                outer,
                islands: Vec::new(),
                min_corner_radius_mm: None,
            })
        }
        MfgFeatureKind::RaisedBoss(b) => {
            let top_id = *b.top_faces.first()?;
            let top = topo.face(top_id);
            let outer_loop = top.loops.iter().find(|l| l.is_outer)?;
            let approach = unit(b.axis_dir).unwrap_or([0.0, 0.0, 1.0]);
            let (origin, x_axis, y_axis) = local_frame(top.centroid_mm, approach);
            let outer = extract_loop_2d(outer_loop, topo, origin, x_axis, y_axis, approach)?;
            Some(ClearncContour2D {
                feature_id: feat.id.0,
                kind: "raised_boss".to_string(),
                approach_dir: round_vec3(approach),
                origin_mm: round_vec3(origin),
                x_axis: round_vec3(x_axis),
                y_axis: round_vec3(y_axis),
                depth_mm: round3(b.height_mm),
                floor_z_mm: round3(dot(top.centroid_mm, approach) - b.height_mm),
                outer,
                islands: Vec::new(),
                min_corner_radius_mm: None,
            })
        }
        MfgFeatureKind::ThroughCutout(c) => {
            let approach = unit(c.axis_dir).unwrap_or([0.0, 0.0, 1.0]);
            // Pick the opening planar loop on the +approach top-most adjacent face so
            // `origin_mm` and `floor_z_mm = origin_z - depth_mm` are deterministic regardless of STEP order.
            let wall_set: HashSet<u32> = c.wall_faces.iter().map(|f| f.0).collect();
            let mut candidate: Option<(&MfgFace, &MfgLoop, f64)> = None;
            for face in &topo.faces {
                if wall_set.contains(&face.id.0) {
                    continue;
                }
                if dot(face.outward_normal, approach).abs() < 0.99 {
                    continue;
                }
                let lvl = dot(face.centroid_mm, approach);
                for lp in &face.loops {
                    if !lp.is_outer
                        && lp
                            .adjacent_face_ids
                            .iter()
                            .any(|af| wall_set.contains(&af.0))
                    {
                        if candidate.as_ref().is_none_or(|(_, _, best_lvl)| lvl > *best_lvl) {
                            candidate = Some((face, lp, lvl));
                        }
                        break;
                    }
                }
            }
            let (face, lp, _) = candidate?;
            let (origin, x_axis, y_axis) = local_frame(lp.centroid_mm, approach);
            let outer = extract_loop_2d(lp, topo, origin, x_axis, y_axis, approach)?;
            Some(ClearncContour2D {
                feature_id: feat.id.0,
                kind: "through_cutout".to_string(),
                approach_dir: round_vec3(approach),
                origin_mm: round_vec3(origin),
                x_axis: round_vec3(x_axis),
                y_axis: round_vec3(y_axis),
                depth_mm: round3(c.depth_mm),
                floor_z_mm: round3(dot(face.centroid_mm, approach) - c.depth_mm),
                outer,
                islands: Vec::new(),
                min_corner_radius_mm: c.min_corner_radius_mm.map(round3),
            })
        }
        _ => None,
    }
}

/// Extract exact B-Rep `"outer_profile"` contours (preserving circular arc corner radii) along
/// each cardinal axis pair (`±Z`, `±X`, `±Y`) whenever a planar face's outer loop spans the full
/// projected part silhouette (`>= 98%` of both perpendicular extents).
fn extract_outer_profile_contours(topo: &FaceAdjacencyGraph) -> Vec<ClearncContour2D> {
    if topo.faces.is_empty() {
        return Vec::new();
    }
    let mut part_min = [f64::INFINITY; 3];
    let mut part_max = [f64::NEG_INFINITY; 3];
    for face in &topo.faces {
        for k in 0..3 {
            part_min[k] = part_min[k].min(face.aabb_mm.min[k]);
            part_max[k] = part_max[k].max(face.aabb_mm.max[k]);
        }
    }
    let part_ext = [
        (part_max[0] - part_min[0]).max(0.0),
        (part_max[1] - part_min[1]).max(0.0),
        (part_max[2] - part_min[2]).max(0.0),
    ];

    let cardinal_axes: [([f64; 3], usize, usize, usize); 3] = [
        ([0.0, 0.0, 1.0], 0, 1, 2),
        ([1.0, 0.0, 0.0], 1, 2, 0),
        ([0.0, 1.0, 0.0], 2, 0, 1),
    ];
    let mut out = Vec::new();
    for (axis_idx, &(axis, u_idx, v_idx, w_idx)) in cardinal_axes.iter().enumerate() {
        let u_span = part_ext[u_idx];
        let v_span = part_ext[v_idx];
        let w_span = part_ext[w_idx];
        if u_span <= 1.0 || v_span <= 1.0 || w_span <= 0.4 {
            continue;
        }
        let mut best_face: Option<&MfgFace> = None;
        for face in &topo.faces {
            if face.surface_class != SurfaceClass::Plane {
                continue;
            }
            if dot(face.outward_normal, axis).abs() < 0.99 {
                continue;
            }
            let fu = (face.aabb_mm.max[u_idx] - face.aabb_mm.min[u_idx]).max(0.0);
            let fv = (face.aabb_mm.max[v_idx] - face.aabb_mm.min[v_idx]).max(0.0);
            if fu + 0.25 < u_span || fv + 0.25 < v_span {
                continue;
            }
            if !face.loops.iter().any(|l| l.is_outer) {
                continue;
            }
            let replace = match best_face {
                None => true,
                Some(prev) => {
                    face.area_mm2 > prev.area_mm2 + 1e-3
                        || ((face.area_mm2 - prev.area_mm2).abs() <= 1e-3
                            && dot(face.outward_normal, axis) > dot(prev.outward_normal, axis))
                }
            };
            if replace {
                best_face = Some(face);
            }
        }
        let Some(face) = best_face else {
            // Strictly-validated 1-hop chamfer-to-vertical-wall walk for plates whose top/bottom
            // outer edges are chamfered or edge-rounded (leaving planar faces inset by chamfer width).
            if let Some((origin, x_axis, y_axis, outer)) =
                extract_chamfered_outer_profile(topo, axis, u_span, v_span)
            {
                out.push(ClearncContour2D {
                    feature_id: 100_000 + axis_idx as u32,
                    kind: "outer_profile".to_string(),
                    approach_dir: round_vec3(axis),
                    origin_mm: round_vec3(origin),
                    x_axis: round_vec3(x_axis),
                    y_axis: round_vec3(y_axis),
                    depth_mm: round3(w_span),
                    floor_z_mm: round3(part_min[w_idx]),
                    outer,
                    islands: Vec::new(),
                    min_corner_radius_mm: None,
                });
            }
            continue;
        };
        let Some(outer_loop) = face.loops.iter().find(|l| l.is_outer) else {
            continue;
        };
        let (origin, x_axis, y_axis) = local_frame(face.centroid_mm, axis);
        let Some(outer) = extract_loop_2d(outer_loop, topo, origin, x_axis, y_axis, axis) else {
            continue;
        };
        if outer.len() < 2 {
            continue;
        }
        out.push(ClearncContour2D {
            feature_id: 100_000 + axis_idx as u32,
            kind: "outer_profile".to_string(),
            approach_dir: round_vec3(axis),
            origin_mm: round_vec3(origin),
            x_axis: round_vec3(x_axis),
            y_axis: round_vec3(y_axis),
            depth_mm: round3(w_span),
            floor_z_mm: round3(part_min[w_idx]),
            outer,
            islands: Vec::new(),
            min_corner_radius_mm: None,
        });
    }
    out
}

/// Returns `true` when any non-pocket downward-facing surface (e.g. a bridging boss or ceiling)
/// sits strictly above `floor_level` along `approach` and overlaps the pocket's 2D XY envelope.
#[allow(clippy::too_many_arguments)]
fn has_overhanging_roof(
    own_faces: &HashSet<u32>,
    approach: [f64; 3],
    floor_level: f64,
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    outer: &[ClearncVertex2D],
    topo: &FaceAdjacencyGraph,
) -> bool {
    if outer.is_empty() {
        return false;
    }
    let (mut px_min, mut px_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut py_min, mut py_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for v in outer {
        px_min = px_min.min(v.x);
        px_max = px_max.max(v.x);
        py_min = py_min.min(v.y);
        py_max = py_max.max(v.y);
    }
    for face in &topo.faces {
        if own_faces.contains(&face.id.0) {
            continue;
        }
        // Only faces with a downward component (-approach) can form an overhanging ceiling/bridge.
        if dot(face.outward_normal, approach) >= -0.05 {
            continue;
        }
        // Check if any corner of `face.aabb_mm` sits strictly above `floor_level + 0.1`
        // and project the AABB into the pocket's 2D (x_axis, y_axis) frame.
        let mut fz_min = f64::INFINITY;
        let mut fx_min = f64::INFINITY;
        let mut fx_max = f64::NEG_INFINITY;
        let mut fy_min = f64::INFINITY;
        let mut fy_max = f64::NEG_INFINITY;
        for xi in 0..2 {
            let cx = if xi == 0 { face.aabb_mm.min[0] } else { face.aabb_mm.max[0] };
            for yi in 0..2 {
                let cy = if yi == 0 { face.aabb_mm.min[1] } else { face.aabb_mm.max[1] };
                for zi in 0..2 {
                    let cz = if zi == 0 { face.aabb_mm.min[2] } else { face.aabb_mm.max[2] };
                    let p = [cx, cy, cz];
                    fz_min = fz_min.min(dot(p, approach));
                    let p2 = project_2d(p, origin, x_axis, y_axis);
                    fx_min = fx_min.min(p2[0]);
                    fx_max = fx_max.max(p2[0]);
                    fy_min = fy_min.min(p2[1]);
                    fy_max = fy_max.max(p2[1]);
                }
            }
        }
        if fz_min <= floor_level + 0.1 {
            continue;
        }
        let overlap_x = fx_max.min(px_max) - fx_min.max(px_min);
        let overlap_y = fy_max.min(py_max) - fy_min.max(py_min);
        if overlap_x > 0.25 && overlap_y > 0.25 {
            return true;
        }
    }
    false
}

/// Strictly-validated 1-hop chamfer/edge-break walk to recover the exact true outer perimeter
/// on plates whose top/bottom planar faces are inset by perimeter chamfers or corner rounds.
/// Returns `None` on any broken ring, non-horizontal edge, or bounding-box mismatch (safe fallback).
fn extract_chamfered_outer_profile(
    topo: &FaceAdjacencyGraph,
    axis: [f64; 3],
    u_span: f64,
    v_span: f64,
) -> Option<([f64; 3], [f64; 3], [f64; 3], Vec<ClearncVertex2D>)> {
    let is_vertical_wall = |f: &MfgFace| -> bool {
        match f.surface_class {
            SurfaceClass::Plane => dot(f.outward_normal, axis).abs() < 0.02,
            SurfaceClass::Cylinder => f
                .analytic
                .axis_or_normal
                .is_some_and(|ax| dot(ax, axis).abs() > 0.99),
            _ => false,
        }
    };
    let is_edge_break = |f: &MfgFace| -> bool {
        match f.surface_class {
            SurfaceClass::Plane => {
                let d = dot(f.outward_normal, axis).abs();
                d > 0.15 && d < 0.98
            }
            SurfaceClass::Cone | SurfaceClass::Torus | SurfaceClass::Cylinder => !is_vertical_wall(f),
            _ => false,
        }
    };

    // Candidate largest planar face perpendicular to `axis` with an outer loop.
    let mut best_planar: Option<&MfgFace> = None;
    for face in &topo.faces {
        if face.surface_class != SurfaceClass::Plane {
            continue;
        }
        if dot(face.outward_normal, axis).abs() < 0.99 {
            continue;
        }
        if !face.loops.iter().any(|l| l.is_outer) {
            continue;
        }
        if best_planar.is_none_or(|prev| face.area_mm2 > prev.area_mm2 + 1e-3) {
            best_planar = Some(face);
        }
    }
    let face = best_planar?;
    let outer_loop = face.loops.iter().find(|l| l.is_outer)?;

    let mut walked_ids: Vec<EdgeId> = Vec::new();
    let mut seen_eids: HashSet<EdgeId> = HashSet::new();
    for &eid in &outer_loop.edge_ids {
        let e = topo.edge(eid);
        if e.degenerated || e.length_mm <= 1e-6 {
            continue;
        }
        let other_fid = e.incident_faces.iter().copied().find(|&fid| fid != face.id)?;
        let neighbor = topo.face(other_fid);
        let chosen_eid = if is_vertical_wall(neighbor) {
            eid
        } else if is_edge_break(neighbor) {
            // Find the unique horizontal edge on `neighbor` shared with a vertical perimeter wall.
            let mut found: Option<EdgeId> = None;
            for &neid in &neighbor.incident_edges {
                if neid == eid {
                    continue;
                }
                let ne = topo.edge(neid);
                if ne.degenerated || ne.length_mm <= 1e-6 {
                    continue;
                }
                if dot(sub(ne.start, ne.end), axis).abs() > 0.05
                    || dot(sub(ne.mid, ne.start), axis).abs() > 0.05
                {
                    continue;
                }
                let shares_wall = ne
                    .incident_faces
                    .iter()
                    .copied()
                    .any(|wfid| wfid != neighbor.id && is_vertical_wall(topo.face(wfid)));
                if shares_wall {
                    if found.is_some() {
                        return None; // ambiguous multi-edge break
                    }
                    found = Some(neid);
                }
            }
            found?
        } else {
            return None;
        };
        if seen_eids.insert(chosen_eid) {
            walked_ids.push(chosen_eid);
        }
    }
    if walked_ids.len() < 2 {
        return None;
    }

    let (origin, x_axis, y_axis) = local_frame(face.centroid_mm, axis);
    // Strictly chain walked edges with <= 0.05 mm closure on every joint and final wrap-around.
    let mut remaining = walked_ids;
    let first_id = remaining.remove(0);
    let first_edge = topo.edge(first_id);
    let first_start = project_2d(first_edge.start, origin, x_axis, y_axis);
    let mut cur_end = project_2d(first_edge.end, origin, x_axis, y_axis);
    let mut ordered: Vec<(&MfgEdge, bool)> = vec![(first_edge, false)];

    while !remaining.is_empty() {
        let mut best_idx = None;
        let mut best_rev = false;
        let mut best_dist = f64::INFINITY;
        for (idx, &eid) in remaining.iter().enumerate() {
            let e = topo.edge(eid);
            let s2 = project_2d(e.start, origin, x_axis, y_axis);
            let e2 = project_2d(e.end, origin, x_axis, y_axis);
            let ds = dist2(cur_end, s2);
            let de = dist2(cur_end, e2);
            if ds < best_dist {
                best_dist = ds;
                best_idx = Some(idx);
                best_rev = false;
            }
            if de < best_dist {
                best_dist = de;
                best_idx = Some(idx);
                best_rev = true;
            }
        }
        let idx = best_idx?;
        if best_dist > 0.05 {
            return None;
        }
        let eid = remaining.remove(idx);
        let e = topo.edge(eid);
        cur_end = if best_rev {
            project_2d(e.start, origin, x_axis, y_axis)
        } else {
            project_2d(e.end, origin, x_axis, y_axis)
        };
        ordered.push((e, best_rev));
    }
    // Verify closing gap back to `first_start` is strictly <= 0.05 mm.
    if dist2(cur_end, first_start) > 0.05 {
        return None;
    }

    let mut verts = Vec::with_capacity(ordered.len());
    let (mut min_u, mut max_u) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut min_v, mut max_v) = (f64::INFINITY, f64::NEG_INFINITY);
    for (edge, reversed) in ordered {
        let (p_start, p_end) = if reversed {
            (edge.end, edge.start)
        } else {
            (edge.start, edge.end)
        };
        let s2 = project_2d(p_start, origin, x_axis, y_axis);
        let e2 = project_2d(p_end, origin, x_axis, y_axis);
        let m2 = project_2d(edge.mid, origin, x_axis, y_axis);
        for pt in [s2, m2, e2] {
            min_u = min_u.min(pt[0]);
            max_u = max_u.max(pt[0]);
            min_v = min_v.min(pt[1]);
            max_v = max_v.max(pt[1]);
        }
        let bulge = if edge.curve_class == CurveClass::Circle {
            compute_arc_bulge(s2, m2, e2, edge, origin, x_axis, y_axis, axis)
        } else {
            None
        };
        verts.push(ClearncVertex2D {
            x: round4(s2[0]),
            y: round4(s2[1]),
            bulge,
        });
    }
    if verts.len() < 2 {
        return None;
    }
    if signed_area_2d(&verts) < 0.0 {
        reverse_contour_with_bulges(&mut verts);
    }

    let cu = max_u - min_u;
    let cv = max_v - min_v;
    let matches_direct = (cu - u_span).abs() <= 0.25 && (cv - v_span).abs() <= 0.25;
    let matches_swapped = (cu - v_span).abs() <= 0.25 && (cv - u_span).abs() <= 0.25;
    if !(matches_direct || matches_swapped) {
        return None;
    }
    if signed_area_2d(&verts).abs() <= face.area_mm2 + 1e-3 {
        return None;
    }
    Some((origin, x_axis, y_axis, verts))
}

fn local_frame(origin: [f64; 3], approach: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    // Prefer canonical world X/Y axes when approach is aligned with ±Z so ClearNC coordinates match
    // standard setup frames cleanly.
    if approach[2].abs() >= 0.999 {
        if approach[2] >= 0.0 {
            return (origin, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        } else {
            return (origin, [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]);
        }
    }
    let (x_axis, y_axis) = orthonormal_basis(approach);
    (origin, x_axis, y_axis)
}

fn project_2d(p: [f64; 3], origin: [f64; 3], x_axis: [f64; 3], y_axis: [f64; 3]) -> [f64; 2] {
    let d = sub(p, origin);
    [dot(d, x_axis), dot(d, y_axis)]
}

/// Chain a loop's [`EdgeId`]s into a continuous ordered 2D polygon+bulge vertex ring.
fn extract_loop_2d(
    lp: &MfgLoop,
    topo: &FaceAdjacencyGraph,
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    approach: [f64; 3],
) -> Option<Vec<ClearncVertex2D>> {
    let edges: Vec<&MfgEdge> = lp
        .edge_ids
        .iter()
        .map(|&eid| topo.edge(eid))
        .filter(|e| !e.degenerated && e.length_mm > 1e-6)
        .collect();
    if edges.is_empty() {
        return None;
    }

    // Special case: single closed full-circle edge -> 2-vertex circle with bulge = 1.0 each half.
    if edges.len() == 1 && edges[0].closed && edges[0].curve_class == CurveClass::Circle {
        let e = edges[0];
        let c = e.center.unwrap_or(lp.centroid_mm);
        let r = e.radius_mm.unwrap_or(0.0);
        if r <= 1e-4 {
            return None;
        }
        let c2 = project_2d(c, origin, x_axis, y_axis);
        return Some(vec![
            ClearncVertex2D {
                x: round4(c2[0] + r),
                y: round4(c2[1]),
                bulge: Some(1.0),
            },
            ClearncVertex2D {
                x: round4(c2[0] - r),
                y: round4(c2[1]),
                bulge: Some(1.0),
            },
        ]);
    }

    // Chain edges head-to-tail by 2D endpoint proximity.
    let mut remaining: Vec<(EdgeId, bool)> = edges.iter().map(|e| (e.id, false)).collect();
    let mut ordered: Vec<(&MfgEdge, bool)> = Vec::with_capacity(edges.len());
    let first_id = remaining.remove(0).0;
    let first_edge = topo.edge(first_id);
    ordered.push((first_edge, false));
    let mut cur_end = project_2d(first_edge.end, origin, x_axis, y_axis);

    while !remaining.is_empty() {
        let mut best_idx = None;
        let mut best_rev = false;
        let mut best_dist = f64::INFINITY;
        for (idx, &(eid, _)) in remaining.iter().enumerate() {
            let e = topo.edge(eid);
            let s2 = project_2d(e.start, origin, x_axis, y_axis);
            let e2 = project_2d(e.end, origin, x_axis, y_axis);
            let ds = dist2(cur_end, s2);
            let de = dist2(cur_end, e2);
            if ds < best_dist {
                best_dist = ds;
                best_idx = Some(idx);
                best_rev = false;
            }
            if de < best_dist {
                best_dist = de;
                best_idx = Some(idx);
                best_rev = true;
            }
        }
        let Some(idx) = best_idx else {
            break;
        };
        if best_dist > ENDPOINT_TOL_MM.max(0.5) && ordered.len() > 1 {
            // Best-effort chaining even if tolerance is slightly loose; break if disconnected.
            if best_dist > 5.0 {
                break;
            }
        }
        let (eid, _) = remaining.remove(idx);
        let e = topo.edge(eid);
        cur_end = if best_rev {
            project_2d(e.start, origin, x_axis, y_axis)
        } else {
            project_2d(e.end, origin, x_axis, y_axis)
        };
        ordered.push((e, best_rev));
    }

    if ordered.len() < 2 {
        return None;
    }

    let mut verts = Vec::with_capacity(ordered.len());
    for (edge, reversed) in ordered {
        let (p_start, p_end) = if reversed {
            (edge.end, edge.start)
        } else {
            (edge.start, edge.end)
        };
        let s2 = project_2d(p_start, origin, x_axis, y_axis);
        let e2 = project_2d(p_end, origin, x_axis, y_axis);
        let m2 = project_2d(edge.mid, origin, x_axis, y_axis);

        let bulge = if edge.curve_class == CurveClass::Circle {
            compute_arc_bulge(s2, m2, e2, edge, origin, x_axis, y_axis, approach)
        } else {
            None
        };

        verts.push(ClearncVertex2D {
            x: round4(s2[0]),
            y: round4(s2[1]),
            bulge,
        });
    }

    if verts.len() < 2 {
        return None;
    }

    // Ensure consistent CCW orientation for outer loops (standard CAM convention).
    if signed_area_2d(&verts) < 0.0 {
        reverse_contour_with_bulges(&mut verts);
    }

    Some(verts)
}

/// Compute exact circular arc bulge `tan(sweep / 4)` from 2D `(start, mid, end)` points.
#[allow(clippy::too_many_arguments)]
fn compute_arc_bulge(
    s: [f64; 2],
    m: [f64; 2],
    e: [f64; 2],
    edge: &MfgEdge,
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    _approach: [f64; 3],
) -> Option<f64> {
    let center_3d = edge.center?;
    let c = project_2d(center_3d, origin, x_axis, y_axis);
    let r = edge.radius_mm.unwrap_or_else(|| dist2(s, c));
    if r <= 1e-6 || dist2(s, e) <= 1e-6 {
        return None;
    }
    let a_s = (s[1] - c[1]).atan2(s[0] - c[0]);
    let a_m = (m[1] - c[1]).atan2(m[0] - c[0]);
    let a_e = (e[1] - c[1]).atan2(e[0] - c[0]);

    let ccw_sm = normalize_angle_pos(a_m - a_s);
    let ccw_se = normalize_angle_pos(a_e - a_s);

    let sweep = if ccw_sm <= ccw_se + 1e-4 {
        ccw_se
    } else {
        -(std::f64::consts::TAU - ccw_se)
    };
    let bulge = (sweep * 0.25).tan();
    if !bulge.is_finite() || bulge.abs() < 1e-5 {
        None
    } else {
        Some(round6(bulge))
    }
}

fn normalize_angle_pos(mut a: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    a %= tau;
    if a < 0.0 {
        a += tau;
    }
    a
}

fn signed_area_2d(verts: &[ClearncVertex2D]) -> f64 {
    let n = verts.len();
    if n < 3 {
        return 0.0;
    }
    let mut area2 = 0.0;
    for i in 0..n {
        let a = &verts[i];
        let b = &verts[(i + 1) % n];
        area2 += a.x * b.y - b.x * a.y;
    }
    0.5 * area2
}

/// Reverse a closed polyline+bulge loop while preserving every arc's exact geometry
/// (moving each segment's negated bulge to its reversed start vertex).
pub fn reverse_contour_with_bulges(verts: &mut [ClearncVertex2D]) {
    let n = verts.len();
    if n < 2 {
        return;
    }
    // Segment i runs from verts[i] -> verts[(i+1)%n] with bulge verts[i].bulge.
    // Reversed loop visits verts[n-1], verts[n-2], ..., verts[0]:
    // new segment k runs from old[n-1-k] -> old[(n-2-k) mod n], which is old segment (n-2-k) mod n reversed.
    let old = verts.to_vec();
    for k in 0..n {
        let cur_old = n - 1 - k;
        let seg_old = (cur_old + n - 1) % n;
        verts[k] = ClearncVertex2D {
            x: old[cur_old].x,
            y: old[cur_old].y,
            bulge: old[seg_old].bulge.map(|b| -b),
        };
    }
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

fn sanitize_ident(s: &str) -> String {
    let out: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c.to_ascii_lowercase()
            } else {
                '_'
            }
        })
        .collect();
    if out.is_empty() {
        "feat".to_string()
    } else {
        out
    }
}

fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 { 0.0 } else { r }
}

fn round4(v: f64) -> f64 {
    let r = (v * 10_000.0).round() / 10_000.0;
    if r == 0.0 { 0.0 } else { r }
}

fn round6(v: f64) -> f64 {
    let r = (v * 1_000_000.0).round() / 1_000_000.0;
    if r == 0.0 { 0.0 } else { r }
}

fn round_vec3(v: [f64; 3]) -> [f64; 3] {
    let _ = cross;
    [round3(v[0]), round3(v[1]), round3(v[2])]
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcore_ops::boolean::{boolean, BooleanOp};
    use solidcore_ops::{make_box, make_cylinder, Body};

    fn union_solid(a: Body, b: Body) -> Body {
        boolean(a, b, BooleanOp::Union)
            .expect("union")
            .expect("union body")
    }

    fn subtract_solid(a: Body, b: Body) -> Body {
        boolean(a, b, BooleanOp::Subtract)
            .expect("subtract")
            .expect("subtract body")
    }

    fn make_rounded_pocket_cutter(
        cx: f64,
        cy: f64,
        width: f64,
        depth_y: f64,
        r: f64,
        z0: f64,
        z1: f64,
    ) -> Body {
        let h = z1 - z0;
        let bx_a = make_box(
            [cx - width * 0.5 + r, cy - depth_y * 0.5, z0],
            [width - 2.0 * r, depth_y, h],
        )
        .unwrap();
        let bx_b = make_box(
            [cx - width * 0.5, cy - depth_y * 0.5 + r, z0],
            [width, depth_y - 2.0 * r, h],
        )
        .unwrap();
        let mut tool = union_solid(bx_a, bx_b);
        let dx = width * 0.5 - r;
        let dy = depth_y * 0.5 - r;
        for &(sx, sy) in &[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let cyl = make_cylinder([cx + sx * dx, cy + sy * dy, z0], r, h).unwrap();
            tool = union_solid(tool, cyl);
        }
        tool
    }

    #[test]
    fn extracts_rounded_pocket_arc_bulges_patterns_and_contains_order() {
        let mut part = make_box([-70.0, -40.0, 0.0], [140.0, 80.0, 30.0]).unwrap();
        let left_pocket = make_rounded_pocket_cutter(-35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
        let right_pocket = make_rounded_pocket_cutter(35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
        part = subtract_solid(part, left_pocket);
        part = subtract_solid(part, right_pocket);

        // Floor holes inside each pocket (triggers Contains parent->child precedence)
        for &(hx, hy) in &[(-43.0, 6.0), (-28.0, -8.0), (43.0, 6.0), (28.0, -8.0)] {
            let hole = make_cylinder([hx, hy, -2.0], 2.5, 22.0).unwrap();
            part = subtract_solid(part, hole);
        }

        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let bridge = model.clearnc_bridge();

        // 1. Mirrored compound pocket pattern detected with climb-cut reversal flag
        let mirror_proto = bridge
            .patterns
            .iter()
            .find(|p| matches!(p.transform, ClearncTransformHint::Mirror { .. }))
            .expect("mirrored pocket pattern");
        assert_eq!(mirror_proto.kind_tag, "pocket");
        assert!(mirror_proto.is_compound);
        match &mirror_proto.transform {
            ClearncTransformHint::Mirror {
                apply_op,
                reverse_contour_for_climb,
                ..
            } => {
                assert_eq!(apply_op, "mirror_x");
                assert!(*reverse_contour_for_climb);
            }
            other => panic!("expected Mirror hint, got {other:?}"),
        }

        // 2. Contains precedence edges place pockets before contained floor holes
        assert!(
            !bridge.precedence_edges.is_empty(),
            "expected pocket->hole Contains precedence edges"
        );
        for edge in &bridge.precedence_edges {
            let p_pos = bridge
                .machining_order
                .iter()
                .position(|&id| id == edge.parent_feature_id)
                .unwrap();
            let c_pos = bridge
                .machining_order
                .iter()
                .position(|&id| id == edge.child_feature_id)
                .unwrap();
            assert!(
                p_pos < c_pos,
                "parent {} must precede child {}",
                edge.parent_feature_id,
                edge.child_feature_id
            );
        }

        // 3. Exact 2D rounded pocket contours extracted with 90-degree corner arc bulges (~0.414214)
        let pocket_contours: Vec<&ClearncContour2D> = bridge
            .contours
            .iter()
            .filter(|c| c.kind == "pocket")
            .collect();
        assert_eq!(pocket_contours.len(), 2);
        let expected_bulge = (std::f64::consts::FRAC_PI_2 * 0.25).tan();
        for c in pocket_contours {
            assert_eq!(c.outer.len(), 8, "rounded rect pocket has 4 lines + 4 arcs");
            let arc_bulges: Vec<f64> = c.outer.iter().filter_map(|v| v.bulge).collect();
            assert_eq!(arc_bulges.len(), 4, "expected 4 quarter-circle corner arcs");
            for b in arc_bulges {
                assert!(
                    (b - expected_bulge).abs() < 1e-3,
                    "expected CCW quarter-circle bulge ~{expected_bulge:.6}, got {b:.6}"
                );
            }
        }

        // 4. `translated()` shifts raw STEP contour origins into centered `part_mm` cleanly.
        let shifted = bridge.translated([-10.0, 5.0, -3.0]);
        assert_eq!(shifted.contours.len(), bridge.contours.len());
        for (orig, mov) in bridge.contours.iter().zip(shifted.contours.iter()) {
            assert!((mov.origin_mm[0] - (orig.origin_mm[0] - 10.0)).abs() < 1e-2);
            assert!((mov.origin_mm[1] - (orig.origin_mm[1] + 5.0)).abs() < 1e-2);
            assert!((mov.origin_mm[2] - (orig.origin_mm[2] - 3.0)).abs() < 1e-2);
            assert_eq!(mov.outer, orig.outer);
            assert_eq!(mov.islands, orig.islands);
        }
    }

    #[test]
    fn extracts_linear_grid_pattern_hint() {
        let mut part = make_box([0.0, 0.0, 0.0], [100.0, 60.0, 20.0]).unwrap();
        for &x in &[20.0, 50.0, 80.0] {
            for &y in &[15.0, 45.0] {
                let hole = make_cylinder([x, y, -2.0], 3.0, 24.0).unwrap();
                part = subtract_solid(part, hole);
            }
        }
        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let bridge = model.clearnc_bridge();
        let grid = bridge
            .patterns
            .iter()
            .find(|p| matches!(p.transform, ClearncTransformHint::LinearGrid { .. }))
            .expect("linear grid hole pattern");
        assert_eq!(grid.kind_tag, "hole");
        match grid.transform {
            ClearncTransformHint::LinearGrid { rows, cols, .. } => {
                assert_eq!(rows * cols, 6);
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn reverse_contour_preserves_bulge_geometry() {
        let mut verts = vec![
            ClearncVertex2D { x: 0.0, y: 0.0, bulge: None },
            ClearncVertex2D { x: 10.0, y: 0.0, bulge: Some(0.414214) },
            ClearncVertex2D { x: 15.0, y: 5.0, bulge: None },
            ClearncVertex2D { x: 0.0, y: 5.0, bulge: None },
        ];
        reverse_contour_with_bulges(&mut verts);
        // Reversed order starts at (0,5) -> (15,5) [None] -> (10,0) [-0.414214] -> (0,0) [None] -> (0,5) [None]
        assert_eq!(verts[0].x, 0.0);
        assert_eq!(verts[0].y, 5.0);
        assert_eq!(verts[1].x, 15.0);
        assert_eq!(verts[1].y, 5.0);
        assert_eq!(verts[1].bulge, Some(-0.414214));
    }
}
