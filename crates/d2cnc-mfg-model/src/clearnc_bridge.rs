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

use crate::ids::{EdgeId, FaceId};
use crate::math::{cross, dot, orthonormal_basis, project_bbox, sub, unit};
use crate::model::MfgPartModel;
use crate::tier0::{CurveClass, FaceAdjacencyGraph, LoopRole, MaterialSide, MfgEdge, MfgFace, MfgLoop, SurfaceClass};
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

/// Exact 2D slot centerline + width extracted from an open slot, blind straight/stadium slot,
/// or straight through-slot cutout for native ClearNC `slot` operations.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncSlot2D {
    pub feature_id: u32,
    /// `"open_slot"`, `"closed_slot"`, or `"through_slot"`.
    pub kind: String,
    pub approach_dir: [f64; 3],
    pub origin_mm: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    /// Exact slot width (distance between opposing parallel walls) in mm.
    pub width_mm: f64,
    /// Total slot length along the slot axis in mm.
    pub length_mm: f64,
    pub depth_mm: f64,
    pub floor_z_mm: f64,
    /// Ordered 2D centerline vertices relative to `origin_mm` (straight slots: 2 endpoints).
    pub centerline: Vec<ClearncVertex2D>,
    pub is_through: bool,
    /// Number of open ends (`0` = closed, `1` = one end open, `2` = open both ends).
    pub open_ends: u8,
}

/// Exact 2D chamfer / edge-break contour with size, side, top face elevation, and optional floor Z
/// for native ClearNC `edge_break` operations.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncEdgeBreak2D {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_id: Option<u32>,
    /// `"chamfer"` or `"round"`.
    pub break_kind: String,
    /// `"outside"` or `"inside"`.
    pub side: String,
    pub approach_dir: [f64; 3],
    pub origin_mm: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    /// Chamfer leg width or corner-round radius in mm.
    pub size_mm: f64,
    /// Top face Z elevation along `approach_dir` in mm.
    pub z_face_mm: f64,
    /// Optional nearest step/pocket floor Z below this edge along `approach_dir` (for tip clearance).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floor_z_mm: Option<f64>,
    /// `true` for a closed loop, `false` for an open edge chain.
    pub closed: bool,
    pub contour: Vec<ClearncVertex2D>,
}

/// Exact T-slot / undercut cavity metadata extracted from overhanging B-Rep geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncUndercut2D {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_id: Option<u32>,
    /// `"t_slot"` or `"undercut"`.
    pub kind: String,
    pub approach_dir: [f64; 3],
    pub origin_mm: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    /// Centerline start XY relative to `origin_mm` in `(x_axis, y_axis)`.
    pub from_xy: [f64; 2],
    /// Centerline end XY relative to `origin_mm` in `(x_axis, y_axis)`.
    pub to_xy: [f64; 2],
    /// Upper throat opening Z along `approach_dir`.
    pub z_top_mm: f64,
    /// Overhanging ceiling (roof) Z of the wide lower cavity along `approach_dir`.
    pub roof_z_mm: f64,
    /// Wide lower cavity floor Z along `approach_dir`.
    pub z_bottom_mm: f64,
    /// Wide lower cavity width in mm.
    pub slot_width_mm: f64,
    /// Narrow upper throat width in mm (present for T-slots).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_width_mm: Option<f64>,
    /// `"open_edge"` or `"pre_bore"`.
    pub entry: String,
}

/// Complete read-only ClearNC geometric & pattern bridge extracted from [`MfgPartModel`].
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ClearncMfgBridge {
    pub patterns: Vec<ClearncPatternGroup>,
    pub precedence_edges: Vec<ClearncPrecedenceEdge>,
    pub machining_order: Vec<u32>,
    pub contours: Vec<ClearncContour2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub slots: Vec<ClearncSlot2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edge_breaks: Vec<ClearncEdgeBreak2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub undercuts: Vec<ClearncUndercut2D>,
}

impl ClearncMfgBridge {
    /// Translate all 3D origins and pattern anchors by `delta_mm` (for example `-raw_part_center_mm`
    /// to align raw STEP B-Rep contours, slots, edge-breaks, undercuts, and patterns 1:1 with
    /// `d2cnc-milling-cam`'s centered `part_mm` coordinate frame).
    /// Local 2D vertices (`outer`, `islands`, `centerline`, `contour`) are already relative to
    /// `origin_mm`, so shifting `origin_mm` moves every polygon and arc bulge losslessly.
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
        for s in &mut out.slots {
            s.origin_mm = round_vec3([
                s.origin_mm[0] + delta_mm[0],
                s.origin_mm[1] + delta_mm[1],
                s.origin_mm[2] + delta_mm[2],
            ]);
            s.floor_z_mm = round3(s.floor_z_mm + dot(delta_mm, s.approach_dir));
        }
        for eb in &mut out.edge_breaks {
            eb.origin_mm = round_vec3([
                eb.origin_mm[0] + delta_mm[0],
                eb.origin_mm[1] + delta_mm[1],
                eb.origin_mm[2] + delta_mm[2],
            ]);
            let dz = dot(delta_mm, eb.approach_dir);
            eb.z_face_mm = round3(eb.z_face_mm + dz);
            if let Some(fz) = eb.floor_z_mm.as_mut() {
                *fz = round3(*fz + dz);
            }
        }
        for uc in &mut out.undercuts {
            uc.origin_mm = round_vec3([
                uc.origin_mm[0] + delta_mm[0],
                uc.origin_mm[1] + delta_mm[1],
                uc.origin_mm[2] + delta_mm[2],
            ]);
            let dz = dot(delta_mm, uc.approach_dir);
            uc.z_top_mm = round3(uc.z_top_mm + dz);
            uc.roof_z_mm = round3(uc.roof_z_mm + dz);
            uc.z_bottom_mm = round3(uc.z_bottom_mm + dz);
        }
        for pat in &mut out.patterns {
            match &mut pat.transform {
                ClearncTransformHint::Single => {}
                ClearncTransformHint::Mirror { plane_origin_mm, .. } => {
                    *plane_origin_mm = round_vec3([
                        plane_origin_mm[0] + delta_mm[0],
                        plane_origin_mm[1] + delta_mm[1],
                        plane_origin_mm[2] + delta_mm[2],
                    ]);
                }
                ClearncTransformHint::BoltCircle { center_mm, .. } => {
                    *center_mm = round_vec3([
                        center_mm[0] + delta_mm[0],
                        center_mm[1] + delta_mm[1],
                        center_mm[2] + delta_mm[2],
                    ]);
                }
                ClearncTransformHint::LinearGrid { origin_mm, .. } => {
                    *origin_mm = round_vec3([
                        origin_mm[0] + delta_mm[0],
                        origin_mm[1] + delta_mm[1],
                        origin_mm[2] + delta_mm[2],
                    ]);
                }
                ClearncTransformHint::MacroRepeat { anchors_mm, .. } => {
                    for a in anchors_mm {
                        *a = round_vec3([
                            a[0] + delta_mm[0],
                            a[1] + delta_mm[1],
                            a[2] + delta_mm[2],
                        ]);
                    }
                }
            }
        }
        out
    }
}

impl MfgPartModel {
    /// Extract ClearNC pattern hints (`apply` / `macro`), `Contains` machining precedence order,
    /// exact 2D polygon+arc contours, slot centerlines, edge-break contours, and undercut/T-slot metadata.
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

        let slots = extract_slots(graph, topo, &contours);
        let edge_breaks = extract_edge_breaks(graph, topo);
        let undercuts = extract_undercuts(graph, topo);

        ClearncMfgBridge {
            patterns,
            precedence_edges,
            machining_order,
            contours,
            slots,
            edge_breaks,
            undercuts,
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
            let approach = unit(p.opening_normal).unwrap_or([0.0, 0.0, 1.0]);
            let (origin, x_axis, y_axis, floor_level, outer, islands) =
                extract_coplanar_faces_contour(
                    &p.floor_faces,
                    approach,
                    Some(p.floor_level_mm),
                    true,
                    true,
                    topo,
                )?;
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
                floor_level,
                origin,
                x_axis,
                y_axis,
                &outer,
                topo,
            ) {
                return None;
            }
            let min_corner_radius_mm = merge_min_radius(
                p.min_corner_radius_mm,
                min_concave_arc_radius(&outer),
            )
            .map(round3);
            Some(ClearncContour2D {
                feature_id: feat.id.0,
                kind: "pocket".to_string(),
                approach_dir: round_vec3(approach),
                origin_mm: round_vec3(origin),
                x_axis: round_vec3(x_axis),
                y_axis: round_vec3(y_axis),
                depth_mm: round3(p.depth_mm),
                floor_z_mm: round3(floor_level),
                outer,
                islands,
                min_corner_radius_mm,
            })
        }
        MfgFeatureKind::OpenSlot(s) => {
            let approach = unit(s.opening_normal).unwrap_or([0.0, 0.0, 1.0]);
            let (origin, x_axis, y_axis, floor_level, outer, islands) =
                extract_coplanar_faces_contour(&s.floor_faces, approach, None, true, true, topo)?;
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
            let min_corner_radius_mm = min_concave_arc_radius(&outer).map(round3);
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
                islands,
                min_corner_radius_mm,
            })
        }
        MfgFeatureKind::RaisedBoss(b) => {
            let approach = unit(b.axis_dir).unwrap_or([0.0, 0.0, 1.0]);
            // Prefer the highest coplanar top faces of a multi-face boss top.
            let top_level = b
                .top_faces
                .iter()
                .filter_map(|&fid| {
                    let f = topo.face(fid);
                    (f.surface_class == SurfaceClass::Plane
                        && dot(f.outward_normal, approach) > 0.95)
                        .then(|| dot(f.centroid_mm, approach))
                })
                .fold(f64::NEG_INFINITY, f64::max);
            let target = top_level.is_finite().then_some(top_level);
            let (origin, x_axis, y_axis, lvl, outer, _islands) =
                extract_coplanar_faces_contour(&b.top_faces, approach, target, true, false, topo)?;
            Some(ClearncContour2D {
                feature_id: feat.id.0,
                kind: "raised_boss".to_string(),
                approach_dir: round_vec3(approach),
                origin_mm: round_vec3(origin),
                x_axis: round_vec3(x_axis),
                y_axis: round_vec3(y_axis),
                depth_mm: round3(b.height_mm),
                floor_z_mm: round3(lvl - b.height_mm),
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
            let min_corner_radius_mm = merge_min_radius(
                c.min_corner_radius_mm,
                min_concave_arc_radius(&outer),
            )
            .map(round3);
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
                min_corner_radius_mm,
            })
        }
        _ => None,
    }
}

/// Extract the exact outer 2D contour (and optional protruding islands) from one or more coplanar
/// planar faces, automatically canceling internal seam edges shared between faces in the group.
#[allow(clippy::type_complexity)]
fn extract_coplanar_faces_contour(
    face_ids: &[FaceId],
    approach: [f64; 3],
    target_level: Option<f64>,
    require_same_sign: bool,
    collect_islands: bool,
    topo: &FaceAdjacencyGraph,
) -> Option<(
    [f64; 3],
    [f64; 3],
    [f64; 3],
    f64,
    Vec<ClearncVertex2D>,
    Vec<Vec<ClearncVertex2D>>,
)> {
    let mut aligned: Vec<(FaceId, f64, f64)> = Vec::new();
    for &fid in face_ids {
        let f = topo.face(fid);
        if f.surface_class != SurfaceClass::Plane {
            continue;
        }
        let d = dot(f.outward_normal, approach);
        let ok = if require_same_sign {
            d > 0.95
        } else {
            d.abs() > 0.95
        };
        if !ok {
            continue;
        }
        if !f.loops.iter().any(|l| l.is_outer) {
            continue;
        }
        aligned.push((fid, dot(f.centroid_mm, approach), f.area_mm2.max(1e-6)));
    }
    if aligned.is_empty() {
        return None;
    }

    // Select the coplanar subset matching `target_level` (or the largest-area plane bucket).
    let chosen_level = if let Some(lvl) = target_level {
        lvl
    } else {
        let mut buckets: BTreeMap<i64, (f64, f64)> = BTreeMap::new();
        for &(_, lvl, area) in &aligned {
            let key = (lvl * 20.0).round() as i64; // 0.05 mm plane quantization
            let e = buckets.entry(key).or_insert((0.0, 0.0));
            e.0 += area;
            e.1 += lvl * area;
        }
        buckets
            .values()
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|&(a, w)| w / a.max(1e-9))?
    };

    let coplanar: Vec<FaceId> = aligned
        .iter()
        .filter(|&&(_, lvl, _)| (lvl - chosen_level).abs() <= 0.06)
        .map(|&(fid, _, _)| fid)
        .collect();
    if coplanar.is_empty() {
        return None;
    }

    // Fast exact single-face path.
    if coplanar.len() == 1 {
        let face = topo.face(coplanar[0]);
        let outer_loop = face.loops.iter().find(|l| l.is_outer)?;
        let lvl = dot(face.centroid_mm, approach);
        let (origin, x_axis, y_axis) = local_frame(face.centroid_mm, approach);
        let outer = extract_loop_2d(outer_loop, topo, origin, x_axis, y_axis, approach)?;
        let mut islands = Vec::new();
        if collect_islands {
            for lp in &face.loops {
                if !lp.is_outer && matches!(lp.role, LoopRole::ProtrudingIsland) {
                    if let Some(iv) = extract_loop_2d(lp, topo, origin, x_axis, y_axis, approach) {
                        islands.push(iv);
                    }
                }
            }
        }
        return Some((origin, x_axis, y_axis, lvl, outer, islands));
    }

    // Multi-face coplanar union path: cancel internal seam edges and chain boundary rings.
    let group_set: HashSet<FaceId> = coplanar.iter().copied().collect();
    let mut w_centroid = [0.0; 3];
    let mut total_area = 0.0;
    let mut edge_counts: HashMap<EdgeId, usize> = HashMap::new();
    let mut edge_order: Vec<EdgeId> = Vec::new();

    for &fid in &coplanar {
        let f = topo.face(fid);
        let w = f.area_mm2.max(1e-6);
        w_centroid[0] += f.centroid_mm[0] * w;
        w_centroid[1] += f.centroid_mm[1] * w;
        w_centroid[2] += f.centroid_mm[2] * w;
        total_area += w;

        if let Some(outer_lp) = f.loops.iter().find(|l| l.is_outer) {
            for &eid in &outer_lp.edge_ids {
                let e = topo.edge(eid);
                if e.degenerated || e.length_mm <= 1e-6 {
                    continue;
                }
                let is_internal_seam = e.incident_faces.len() >= 2
                    && e.incident_faces.iter().all(|af| group_set.contains(af));
                if is_internal_seam {
                    continue;
                }
                let count = edge_counts.entry(eid).or_insert(0);
                if *count == 0 {
                    edge_order.push(eid);
                }
                *count += 1;
            }
        }
    }

    let boundary_edges: Vec<EdgeId> = edge_order
        .into_iter()
        .filter(|eid| edge_counts.get(eid).copied().unwrap_or(0) == 1)
        .collect();
    if boundary_edges.is_empty() {
        return None;
    }

    let origin_pt = [
        w_centroid[0] / total_area.max(1e-9),
        w_centroid[1] / total_area.max(1e-9),
        w_centroid[2] / total_area.max(1e-9),
    ];
    let lvl = dot(origin_pt, approach);
    let (origin, x_axis, y_axis) = local_frame(origin_pt, approach);

    let mut rings = chain_edges_into_rings(&boundary_edges, topo, origin, x_axis, y_axis, approach);
    if rings.is_empty() {
        return None;
    }
    // Sort rings by descending absolute area: largest is the true outer boundary.
    rings.sort_by(|a, b| {
        signed_area_2d(&b.0)
            .abs()
            .total_cmp(&signed_area_2d(&a.0).abs())
    });
    let (mut outer, _) = rings.remove(0);
    if signed_area_2d(&outer) < 0.0 {
        reverse_contour_with_bulges(&mut outer);
    }

    let mut islands = Vec::new();
    if collect_islands {
        // 1. Any remaining inner boundary ring bordered by rising walls (island straddling a seam).
        for (mut ring, ring_eids) in rings {
            let rises_above = ring_eids.iter().any(|&eid| {
                topo.edge(eid).incident_faces.iter().any(|&af| {
                    !group_set.contains(&af) && {
                        let [_, hi] = project_bbox(&topo.face(af).aabb_mm, approach);
                        hi > lvl + 0.3
                    }
                })
            });
            if rises_above {
                if signed_area_2d(&ring) < 0.0 {
                    reverse_contour_with_bulges(&mut ring);
                }
                islands.push(ring);
            }
        }
        // 2. ProtrudingIsland inner loops on any individual face in the coplanar group.
        for &fid in &coplanar {
            let f = topo.face(fid);
            for lp in &f.loops {
                if !lp.is_outer && matches!(lp.role, LoopRole::ProtrudingIsland) {
                    if let Some(iv) = extract_loop_2d(lp, topo, origin, x_axis, y_axis, approach) {
                        islands.push(iv);
                    }
                }
            }
        }
    }

    Some((origin, x_axis, y_axis, lvl, outer, islands))
}

/// Chain an unordered set of boundary `EdgeId`s into closed 2D rings (preserving exact circular arc bulges).
fn chain_edges_into_rings(
    edge_ids: &[EdgeId],
    topo: &FaceAdjacencyGraph,
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    approach: [f64; 3],
) -> Vec<(Vec<ClearncVertex2D>, Vec<EdgeId>)> {
    let mut remaining: Vec<EdgeId> = edge_ids.to_vec();
    let mut rings: Vec<(Vec<ClearncVertex2D>, Vec<EdgeId>)> = Vec::new();

    while !remaining.is_empty() {
        let first_id = remaining.remove(0);
        let first_edge = topo.edge(first_id);
        if first_edge.closed && first_edge.curve_class == CurveClass::Circle {
            if let (Some(c3), Some(r)) = (first_edge.center, first_edge.radius_mm) {
                if r > 1e-4 {
                    let c2 = project_2d(c3, origin, x_axis, y_axis);
                    rings.push((
                        vec![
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
                        ],
                        vec![first_id],
                    ));
                }
            }
            continue;
        }

        let start_pt = project_2d(first_edge.start, origin, x_axis, y_axis);
        let mut cur_end = project_2d(first_edge.end, origin, x_axis, y_axis);
        let mut ordered: Vec<(&MfgEdge, bool)> = vec![(first_edge, false)];
        let mut used_ids: Vec<EdgeId> = vec![first_id];

        loop {
            if ordered.len() >= 2 && dist2(cur_end, start_pt) <= ENDPOINT_TOL_MM.max(0.05) {
                break;
            }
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
            let Some(idx) = best_idx else {
                break;
            };
            if best_dist > 0.25 {
                break;
            }
            let eid = remaining.remove(idx);
            let e = topo.edge(eid);
            cur_end = if best_rev {
                project_2d(e.start, origin, x_axis, y_axis)
            } else {
                project_2d(e.end, origin, x_axis, y_axis)
            };
            ordered.push((e, best_rev));
            used_ids.push(eid);
        }

        if ordered.len() >= 2 && dist2(cur_end, start_pt) <= 0.25 {
            let verts = edges_to_vertices(&ordered, origin, x_axis, y_axis, approach, true);
            if verts.len() >= 2 {
                rings.push((verts, used_ids));
            }
        }
    }
    rings
}

fn edges_to_vertices(
    ordered: &[(&MfgEdge, bool)],
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    approach: [f64; 3],
    closed: bool,
) -> Vec<ClearncVertex2D> {
    let mut verts = Vec::with_capacity(ordered.len() + usize::from(!closed));
    for &(edge, reversed) in ordered {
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
    if !closed {
        if let Some(&(last_edge, reversed)) = ordered.last() {
            let p_end = if reversed { last_edge.start } else { last_edge.end };
            let e2 = project_2d(p_end, origin, x_axis, y_axis);
            verts.push(ClearncVertex2D {
                x: round4(e2[0]),
                y: round4(e2[1]),
                bulge: None,
            });
        }
    }
    verts
}

/// Minimum internal concave circular arc radius (positive bulge in a CCW contour).
fn min_concave_arc_radius(outer: &[ClearncVertex2D]) -> Option<f64> {
    let n = outer.len();
    if n < 2 {
        return None;
    }
    let mut best: Option<f64> = None;
    for i in 0..n {
        let a = &outer[i];
        let Some(b) = a.bulge.filter(|&b| b > 1e-4) else {
            continue;
        };
        let c = &outer[(i + 1) % n];
        let chord = dist2([a.x, a.y], [c.x, c.y]);
        let half_sweep = 2.0 * b.atan();
        let sin_hs = half_sweep.sin().abs();
        if chord > 1e-4 && sin_hs > 1e-5 {
            let r = chord / (2.0 * sin_hs);
            if r.is_finite() && r > 0.05 {
                best = Some(best.map_or(r, |cur| cur.min(r)));
            }
        }
    }
    best
}

fn merge_min_radius(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match (a.filter(|v| v.is_finite() && *v > 0.0), b.filter(|v| v.is_finite() && *v > 0.0)) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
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
            // Try unioning coplanar planar faces at the same plane level (e.g. STEP/boolean split top/bottom faces).
            if let Some((origin, x_axis, y_axis, outer)) =
                extract_coplanar_outer_profile(topo, axis, u_idx, v_idx, u_span, v_span)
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
                continue;
            }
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

/// Union multiple coplanar planar faces perpendicular to `axis` when no single face spans the full
/// part silhouette (e.g. a STEP-split top or bottom face).
#[allow(clippy::type_complexity)]
fn extract_coplanar_outer_profile(
    topo: &FaceAdjacencyGraph,
    axis: [f64; 3],
    u_idx: usize,
    v_idx: usize,
    u_span: f64,
    v_span: f64,
) -> Option<([f64; 3], [f64; 3], [f64; 3], Vec<ClearncVertex2D>)> {
    // Group coplanar faces sharing the same plane offset and normal sign.
    let mut groups: BTreeMap<(i8, i64), Vec<FaceId>> = BTreeMap::new();
    for face in &topo.faces {
        if face.surface_class != SurfaceClass::Plane {
            continue;
        }
        let d = dot(face.outward_normal, axis);
        if d.abs() < 0.99 {
            continue;
        }
        if !face.loops.iter().any(|l| l.is_outer) {
            continue;
        }
        let sign = if d >= 0.0 { 1i8 } else { -1i8 };
        let bucket = (dot(face.centroid_mm, axis) * 20.0).round() as i64;
        groups.entry((sign, bucket)).or_default().push(face.id);
    }

    let mut best_group: Option<(f64, i8, Vec<FaceId>)> = None;
    for ((sign, _), fids) in groups {
        if fids.len() < 2 {
            continue;
        }
        let (mut u_min, mut u_max) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut v_min, mut v_max) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut total_area = 0.0;
        for &fid in &fids {
            let f = topo.face(fid);
            u_min = u_min.min(f.aabb_mm.min[u_idx]);
            u_max = u_max.max(f.aabb_mm.max[u_idx]);
            v_min = v_min.min(f.aabb_mm.min[v_idx]);
            v_max = v_max.max(f.aabb_mm.max[v_idx]);
            total_area += f.area_mm2;
        }
        if (u_max - u_min) + 0.25 < u_span || (v_max - v_min) + 0.25 < v_span {
            continue;
        }
        let replace = match &best_group {
            None => true,
            Some((prev_area, prev_sign, _)) => {
                total_area > *prev_area + 1e-3
                    || ((total_area - *prev_area).abs() <= 1e-3 && sign > *prev_sign)
            }
        };
        if replace {
            best_group = Some((total_area, sign, fids));
        }
    }

    let (_, _, fids) = best_group?;
    let (origin, x_axis, y_axis, _, outer, _) =
        extract_coplanar_faces_contour(&fids, axis, None, false, false, topo)?;
    if outer.len() < 2 {
        return None;
    }
    Some((origin, x_axis, y_axis, outer))
}

/// Extract exact 2D slot centerlines + widths from straight/stadium `OpenSlot`, island-free
/// `Pocket`, and `ThroughCutout` features for native ClearNC `slot` operations.
fn extract_slots(
    graph: &FeatureGraph,
    topo: &FaceAdjacencyGraph,
    contours: &[ClearncContour2D],
) -> Vec<ClearncSlot2D> {
    let contour_by_feat: HashMap<u32, &ClearncContour2D> =
        contours.iter().map(|c| (c.feature_id, c)).collect();
    let mut slots = Vec::new();

    for feat in &graph.features {
        let (wall_faces, is_through) = match &feat.kind {
            MfgFeatureKind::OpenSlot(s) => (&s.wall_faces, false),
            MfgFeatureKind::Pocket(p) if p.island_faces.is_empty() => (&p.wall_faces, false),
            MfgFeatureKind::ThroughCutout(c) => (&c.wall_faces, true),
            _ => continue,
        };
        let Some(&contour) = contour_by_feat.get(&feat.id.0) else {
            continue;
        };
        if !contour.islands.is_empty() || contour.outer.len() < 3 {
            continue;
        }
        let approach = unit(contour.approach_dir).unwrap_or([0.0, 0.0, 1.0]);

        // Collect planar vertical walls of this feature.
        let planar_walls: Vec<&MfgFace> = wall_faces
            .iter()
            .map(|&fid| topo.face(fid))
            .filter(|f| {
                f.surface_class == SurfaceClass::Plane && dot(f.outward_normal, approach).abs() < 0.08
            })
            .collect();
        if planar_walls.len() < 2 {
            continue;
        }

        // Find the best opposing parallel wall pair (`dot(n1, n2) < -0.99`) matching contour width.
        let mut best_pair: Option<(f64, [f64; 3], [f64; 3], f64, f64, f64, u8)> = None;
        for i in 0..planar_walls.len() {
            for j in (i + 1)..planar_walls.len() {
                let w1 = planar_walls[i];
                let w2 = planar_walls[j];
                if dot(w1.outward_normal, w2.outward_normal) > -0.99 {
                    continue;
                }
                let Some(n_perp) = unit(w1.outward_normal) else {
                    continue;
                };
                let width_mm = dot(sub(w2.centroid_mm, w1.centroid_mm), n_perp).abs();
                if width_mm < 0.3 {
                    continue;
                }
                let Some(dir_3d) = unit(cross(approach, n_perp)) else {
                    continue;
                };
                let u_dir = [dot(dir_3d, contour.x_axis), dot(dir_3d, contour.y_axis)];
                let v_perp = [dot(n_perp, contour.x_axis), dot(n_perp, contour.y_axis)];

                // Project contour vertices & arc midpoints into (u, v).
                let (mut u_min, mut u_max) = (f64::INFINITY, f64::NEG_INFINITY);
                let (mut v_min, mut v_max) = (f64::INFINITY, f64::NEG_INFINITY);
                let n = contour.outer.len();
                let mut shape_ok = true;
                let half_w = 0.5 * width_mm;

                for k in 0..n {
                    let a = &contour.outer[k];
                    let b = &contour.outer[(k + 1) % n];
                    let ua = a.x * u_dir[0] + a.y * u_dir[1];
                    let va = a.x * v_perp[0] + a.y * v_perp[1];
                    u_min = u_min.min(ua);
                    u_max = u_max.max(ua);
                    v_min = v_min.min(va);
                    v_max = v_max.max(va);

                    if let Some(bulge) = a.bulge.filter(|b| b.abs() > 1e-4) {
                        let mid = arc_midpoint_2d([a.x, a.y], [b.x, b.y], bulge);
                        let um = mid[0] * u_dir[0] + mid[1] * u_dir[1];
                        let vm = mid[0] * v_perp[0] + mid[1] * v_perp[1];
                        u_min = u_min.min(um);
                        u_max = u_max.max(um);
                        v_min = v_min.min(vm);
                        v_max = v_max.max(vm);
                    }
                }

                let span_v = v_max - v_min;
                let span_u = u_max - u_min;
                if (span_v - width_mm).abs() > 0.25 || span_u < width_mm * 0.95 {
                    continue;
                }
                let v_mid = 0.5 * (v_min + v_max);

                // Verify every segment lies on the two parallel side walls, flat end caps, or
                // end-cap circular arcs (rejects L-shaped or stepped pockets).
                for k in 0..n {
                    let a = &contour.outer[k];
                    let b = &contour.outer[(k + 1) % n];
                    let ua = a.x * u_dir[0] + a.y * u_dir[1];
                    let va = a.x * v_perp[0] + a.y * v_perp[1];
                    let ub = b.x * u_dir[0] + b.y * u_dir[1];
                    let vb = b.x * v_perp[0] + b.y * v_perp[1];
                    let seg_len = dist2([a.x, a.y], [b.x, b.y]);
                    if seg_len <= 1e-4 {
                        continue;
                    }
                    if a.bulge.is_some_and(|bg| bg.abs() > 1e-4) {
                        // Arc must sit near one of the two ends (stadium / filleted slot end).
                        let near_lo = ua <= u_min + half_w + 0.35 && ub <= u_min + half_w + 0.35;
                        let near_hi = ua >= u_max - half_w - 0.35 && ub >= u_max - half_w - 0.35;
                        if !(near_lo || near_hi) {
                            shape_ok = false;
                            break;
                        }
                    } else {
                        let on_side_lo = (va - v_min).abs() <= 0.25 && (vb - v_min).abs() <= 0.25;
                        let on_side_hi = (va - v_max).abs() <= 0.25 && (vb - v_max).abs() <= 0.25;
                        let on_end_lo = (ua - u_min).abs() <= 0.25 && (ub - u_min).abs() <= 0.25;
                        let on_end_hi = (ua - u_max).abs() <= 0.25 && (ub - u_max).abs() <= 0.25;
                        if !(on_side_lo || on_side_hi || on_end_lo || on_end_hi) {
                            shape_ok = false;
                            break;
                        }
                    }
                }
                if !shape_ok {
                    continue;
                }

                // Determine open ends directly from feature wall faces for both OpenSlot and Pocket
                // (a long 1-end-open slot has wall_ratio > 0.85 so FeatureGraph classifies it as Pocket).
                let (mut end_lo_closed, mut end_hi_closed) = if is_through {
                    (true, true)
                } else {
                    (false, false)
                };
                if !is_through {
                    for &wfid in wall_faces {
                        let wf = topo.face(wfid);
                        if wf.id == w1.id || wf.id == w2.id {
                            continue;
                        }
                        let rel = project_2d(wf.centroid_mm, contour.origin_mm, contour.x_axis, contour.y_axis);
                        let wu = rel[0] * u_dir[0] + rel[1] * u_dir[1];
                        if (wu - u_min).abs() <= half_w + 0.35 {
                            end_lo_closed = true;
                        }
                        if (wu - u_max).abs() <= half_w + 0.35 {
                            end_hi_closed = true;
                        }
                    }
                }
                let open_ends = u8::from(!end_lo_closed) + u8::from(!end_hi_closed);

                let u_start = if end_lo_closed && span_u > width_mm + 0.05 {
                    u_min + half_w
                } else {
                    u_min
                };
                let u_end = if end_hi_closed && span_u > width_mm + 0.05 {
                    u_max - half_w
                } else {
                    u_max
                };
                if u_end < u_start - 1e-3 {
                    continue;
                }

                // Prefer the narrowest valid parallel-wall pair (true slot width, not slot length).
                let better = best_pair
                    .as_ref()
                    .is_none_or(|prev| width_mm < prev.0 - 1e-3 || ((width_mm - prev.0).abs() <= 1e-3 && span_u > (prev.4 - prev.3)));
                if better {
                    best_pair = Some((width_mm, dir_3d, n_perp, u_start, u_end, v_mid, open_ends));
                }
            }
        }

        if let Some((width_mm, dir_3d, n_perp, u_start, u_end, v_mid, open_ends)) = best_pair {
            let u_dir = [dot(dir_3d, contour.x_axis), dot(dir_3d, contour.y_axis)];
            let v_perp = [dot(n_perp, contour.x_axis), dot(n_perp, contour.y_axis)];
            let p0 = [
                u_start * u_dir[0] + v_mid * v_perp[0],
                u_start * u_dir[1] + v_mid * v_perp[1],
            ];
            let p1 = [
                u_end * u_dir[0] + v_mid * v_perp[0],
                u_end * u_dir[1] + v_mid * v_perp[1],
            ];
            let length_mm = dist2(p0, p1)
                + f64::from(2 - open_ends) * 0.5 * width_mm;
            let resolved_kind = if is_through {
                "through_slot"
            } else if open_ends > 0 {
                "open_slot"
            } else {
                "closed_slot"
            };
            slots.push(ClearncSlot2D {
                feature_id: feat.id.0,
                kind: resolved_kind.to_string(),
                approach_dir: contour.approach_dir,
                origin_mm: contour.origin_mm,
                x_axis: contour.x_axis,
                y_axis: contour.y_axis,
                width_mm: round3(width_mm),
                length_mm: round3(length_mm.max(width_mm)),
                depth_mm: contour.depth_mm,
                floor_z_mm: contour.floor_z_mm,
                centerline: vec![
                    ClearncVertex2D {
                        x: round4(p0[0]),
                        y: round4(p0[1]),
                        bulge: None,
                    },
                    ClearncVertex2D {
                        x: round4(p1[0]),
                        y: round4(p1[1]),
                        bulge: None,
                    },
                ],
                is_through,
                open_ends,
            });
        }
    }
    slots
}

/// Extract exact chamfer / edge-break contours, sizes, side (`outside` / `inside`), `z_face_mm`,
/// and optional `floor_z_mm` clearance below the edge along each cardinal approach direction.
fn extract_edge_breaks(
    graph: &FeatureGraph,
    topo: &FaceAdjacencyGraph,
) -> Vec<ClearncEdgeBreak2D> {
    let cardinal_axes: [[f64; 3]; 6] = [
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -1.0],
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
    ];
    let mut results = Vec::new();

    for approach in cardinal_axes {
        let is_vertical_wall = |f: &MfgFace| -> bool {
            match f.surface_class {
                SurfaceClass::Plane => dot(f.outward_normal, approach).abs() < 0.05,
                SurfaceClass::Cylinder => f
                    .analytic
                    .axis_or_normal
                    .is_some_and(|ax| dot(ax, approach).abs() > 0.98),
                _ => false,
            }
        };

        // Group key: (break_kind, side, z_face_q20, size_q20)
        #[allow(clippy::type_complexity)]
        let mut grouped: BTreeMap<
            (&'static str, &'static str, i64, i64),
            (f64, f64, Option<f64>, Option<u32>, Vec<EdgeId>),
        > = BTreeMap::new();

        for face in &topo.faces {
            let break_kind = match face.surface_class {
                SurfaceClass::Plane => {
                    let d = dot(face.outward_normal, approach);
                    if d >= 0.35 && d <= 0.92 {
                        "chamfer"
                    } else {
                        continue;
                    }
                }
                SurfaceClass::Cylinder | SurfaceClass::Torus => {
                    if face.material_side == MaterialSide::External
                        && !is_vertical_wall(face)
                        && face.analytic.radius_mm.is_some_and(|r| (0.05..=10.0).contains(&r))
                        && dot(face.outward_normal, approach) > 0.15
                    {
                        "round"
                    } else {
                        continue;
                    }
                }
                _ => continue,
            };

            // Find top horizontal edge (shared with planar face whose outward_normal == +approach)
            // and bottom horizontal edge (shared with a vertical wall face).
            let mut top_match: Option<(FaceId, EdgeId)> = None;
            let mut wall_match: Option<(FaceId, EdgeId)> = None;

            for &eid in &face.incident_edges {
                let e = topo.edge(eid);
                if e.degenerated || e.length_mm <= 1e-4 {
                    continue;
                }
                if dot(sub(e.end, e.start), approach).abs() > 0.05
                    || dot(sub(e.mid, e.start), approach).abs() > 0.05
                {
                    continue;
                }
                for &other_fid in &e.incident_faces {
                    if other_fid == face.id {
                        continue;
                    }
                    let other = topo.face(other_fid);
                    if other.surface_class == SurfaceClass::Plane
                        && dot(other.outward_normal, approach) > 0.99
                    {
                        top_match = Some((other_fid, eid));
                    } else if is_vertical_wall(other) {
                        wall_match = Some((other_fid, eid));
                    }
                }
            }

            let (Some((top_fid, top_eid)), Some((wall_fid, wall_eid))) = (top_match, wall_match)
            else {
                continue;
            };
            let top_face = topo.face(top_fid);
            let wall_face = topo.face(wall_fid);
            let wall_edge = topo.edge(wall_eid);

            let z_face = dot(top_face.centroid_mm, approach);
            let wall_edge_z = dot(wall_edge.mid, approach);
            let drop_mm = z_face - wall_edge_z;
            if drop_mm <= 0.04 || drop_mm > 15.0 {
                continue;
            }
            let size_mm = if break_kind == "round" {
                face.analytic.radius_mm.unwrap_or(drop_mm)
            } else {
                drop_mm
            };
            if !(0.05..=15.0).contains(&size_mm) {
                continue;
            }

            // Classify side: inner HoleRecess loop on top_face => "inside", else "outside".
            let side = if top_face
                .loops
                .iter()
                .any(|lp| !lp.is_outer && lp.role == LoopRole::HoleRecess && lp.edge_ids.contains(&top_eid))
            {
                "inside"
            } else {
                "outside"
            };

            // Detect step/pocket floor Z below the vertical wall (for chamfer tip clearance checks).
            let [wall_lo, _] = project_bbox(&wall_face.aabb_mm, approach);
            let has_floor_below = wall_face.adjacent_faces.iter().any(|&afid| {
                if afid == face.id || afid == top_fid {
                    return false;
                }
                let af = topo.face(afid);
                af.surface_class == SurfaceClass::Plane
                    && dot(af.outward_normal, approach) > 0.98
                    && (dot(af.centroid_mm, approach) - wall_lo).abs() <= 0.15
            });
            let floor_z = has_floor_below.then_some(wall_lo);

            let feat_id = graph
                .features_of_face(face.id)
                .iter()
                .find(|&&id| matches!(graph.feature(id).kind, MfgFeatureKind::EdgeBreak(_)))
                .map(|id| id.0);

            let key = (
                break_kind,
                side,
                (z_face * 20.0).round() as i64,
                (size_mm * 20.0).round() as i64,
            );
            let entry = grouped
                .entry(key)
                .or_insert_with(|| (z_face, size_mm, floor_z, feat_id, Vec::new()));
            if let Some(fz) = floor_z {
                entry.2 = Some(entry.2.map_or(fz, |cur| cur.max(fz)));
            }
            if entry.3.is_none() {
                entry.3 = feat_id;
            }
            if !entry.4.contains(&wall_eid) {
                entry.4.push(wall_eid);
            }
        }

        for ((break_kind, side, _, _), (z_face, size_mm, floor_z, feat_id, edge_ids)) in grouped {
            if edge_ids.is_empty() {
                continue;
            }
            // Project origin to `z_face` plane using mean midpoint of the group's wall edges.
            let mut sum = [0.0; 3];
            for &eid in &edge_ids {
                let m = topo.edge(eid).mid;
                sum[0] += m[0];
                sum[1] += m[1];
                sum[2] += m[2];
            }
            let cnt = edge_ids.len() as f64;
            let mut avg = [sum[0] / cnt, sum[1] / cnt, sum[2] / cnt];
            let shift_z = z_face - dot(avg, approach);
            avg = [
                avg[0] + approach[0] * shift_z,
                avg[1] + approach[1] * shift_z,
                avg[2] + approach[2] * shift_z,
            ];
            let (origin, x_axis, y_axis) = local_frame(avg, approach);

            let chains = chain_edges_closed_or_open(&edge_ids, topo, origin, x_axis, y_axis, approach);
            for (mut contour, closed) in chains {
                if contour.len() < 2 {
                    continue;
                }
                if closed && signed_area_2d(&contour) < 0.0 {
                    reverse_contour_with_bulges(&mut contour);
                }
                results.push(ClearncEdgeBreak2D {
                    feature_id: feat_id,
                    break_kind: break_kind.to_string(),
                    side: side.to_string(),
                    approach_dir: round_vec3(approach),
                    origin_mm: round_vec3(origin),
                    x_axis: round_vec3(x_axis),
                    y_axis: round_vec3(y_axis),
                    size_mm: round3(size_mm),
                    z_face_mm: round3(z_face),
                    floor_z_mm: floor_z.map(round3),
                    closed,
                    contour,
                });
            }
        }
    }

    results
}

/// Chain unordered edges into closed rings or open edge chains (for partial chamfers/edge-breaks).
fn chain_edges_closed_or_open(
    edge_ids: &[EdgeId],
    topo: &FaceAdjacencyGraph,
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    approach: [f64; 3],
) -> Vec<(Vec<ClearncVertex2D>, bool)> {
    let mut remaining: Vec<EdgeId> = edge_ids.to_vec();
    let mut out = Vec::new();

    while !remaining.is_empty() {
        let first_id = remaining.remove(0);
        let first_edge = topo.edge(first_id);
        if first_edge.closed && first_edge.curve_class == CurveClass::Circle {
            if let (Some(c3), Some(r)) = (first_edge.center, first_edge.radius_mm) {
                if r > 1e-4 {
                    let c2 = project_2d(c3, origin, x_axis, y_axis);
                    out.push((
                        vec![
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
                        ],
                        true,
                    ));
                }
            }
            continue;
        }

        let mut chain: Vec<(&MfgEdge, bool)> = vec![(first_edge, false)];
        let mut head_pt = project_2d(first_edge.start, origin, x_axis, y_axis);
        let mut tail_pt = project_2d(first_edge.end, origin, x_axis, y_axis);

        // Extend forward from tail_pt.
        loop {
            if chain.len() >= 2 && dist2(tail_pt, head_pt) <= 0.1 {
                break;
            }
            let mut best = None;
            let mut best_dist = f64::INFINITY;
            for (idx, &eid) in remaining.iter().enumerate() {
                let e = topo.edge(eid);
                let s2 = project_2d(e.start, origin, x_axis, y_axis);
                let e2 = project_2d(e.end, origin, x_axis, y_axis);
                let ds = dist2(tail_pt, s2);
                let de = dist2(tail_pt, e2);
                if ds < best_dist {
                    best_dist = ds;
                    best = Some((idx, false));
                }
                if de < best_dist {
                    best_dist = de;
                    best = Some((idx, true));
                }
            }
            let Some((idx, rev)) = best else {
                break;
            };
            if best_dist > 0.25 {
                break;
            }
            let eid = remaining.remove(idx);
            let e = topo.edge(eid);
            tail_pt = if rev {
                project_2d(e.start, origin, x_axis, y_axis)
            } else {
                project_2d(e.end, origin, x_axis, y_axis)
            };
            chain.push((e, rev));
        }

        // Extend backward from head_pt if not yet closed.
        let mut closed = chain.len() >= 2 && dist2(tail_pt, head_pt) <= 0.25;
        if !closed {
            loop {
                let mut best = None;
                let mut best_dist = f64::INFINITY;
                for (idx, &eid) in remaining.iter().enumerate() {
                    let e = topo.edge(eid);
                    let s2 = project_2d(e.start, origin, x_axis, y_axis);
                    let e2 = project_2d(e.end, origin, x_axis, y_axis);
                    // To prepend before head_pt, edge's end (if !rev) or start (if rev) must match head_pt.
                    let de = dist2(head_pt, e2);
                    let ds = dist2(head_pt, s2);
                    if de < best_dist {
                        best_dist = de;
                        best = Some((idx, false));
                    }
                    if ds < best_dist {
                        best_dist = ds;
                        best = Some((idx, true));
                    }
                }
                let Some((idx, rev)) = best else {
                    break;
                };
                if best_dist > 0.25 {
                    break;
                }
                let eid = remaining.remove(idx);
                let e = topo.edge(eid);
                head_pt = if rev {
                    project_2d(e.end, origin, x_axis, y_axis)
                } else {
                    project_2d(e.start, origin, x_axis, y_axis)
                };
                chain.insert(0, (e, rev));
                if chain.len() >= 2 && dist2(tail_pt, head_pt) <= 0.25 {
                    closed = true;
                    break;
                }
            }
        }

        let verts = edges_to_vertices(&chain, origin, x_axis, y_axis, approach, closed);
        if verts.len() >= 2 {
            out.push((verts, closed));
        }
    }

    out
}

/// Extract T-slot / undercut cavity metadata whenever an upward-facing channel floor has opposing
/// vertical lower walls topped by overhanging downward-facing planar roof shoulders.
fn extract_undercuts(
    graph: &FeatureGraph,
    topo: &FaceAdjacencyGraph,
) -> Vec<ClearncUndercut2D> {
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

    let mut undercuts = Vec::new();
    let mut seen_floors: HashSet<FaceId> = HashSet::new();

    for floor in &topo.faces {
        if floor.surface_class != SurfaceClass::Plane || seen_floors.contains(&floor.id) {
            continue;
        }
        let Some(approach) = unit(floor.outward_normal) else {
            continue;
        };
        // Only inspect cardinal machining axes.
        if approach[0].abs() < 0.99 && approach[1].abs() < 0.99 && approach[2].abs() < 0.99 {
            continue;
        }
        let z_bottom = dot(floor.centroid_mm, approach);
        let part_top = [
            dot([part_min[0], part_min[1], part_min[2]], approach),
            dot([part_max[0], part_max[1], part_max[2]], approach),
        ]
        .into_iter()
        .fold(f64::NEG_INFINITY, f64::max);
        if part_top - z_bottom < 1.0 {
            continue;
        }

        // Collect rising planar vertical walls adjacent to `floor`.
        let mut rising_walls: Vec<&MfgFace> = Vec::new();
        for &afid in &floor.adjacent_faces {
            let af = topo.face(afid);
            if af.surface_class != SurfaceClass::Plane {
                continue;
            }
            if dot(af.outward_normal, approach).abs() > 0.05 {
                continue;
            }
            let [lo, hi] = project_bbox(&af.aabb_mm, approach);
            if hi > z_bottom + 0.5 && (z_bottom - lo).abs() <= 0.25 {
                rising_walls.push(af);
            }
        }
        if rising_walls.len() < 2 {
            continue;
        }

        // Find opposing parallel wall pair with overhanging downward-facing roof face(s) attached.
        'wall_pairs: for i in 0..rising_walls.len() {
            for j in (i + 1)..rising_walls.len() {
                let w1 = rising_walls[i];
                let w2 = rising_walls[j];
                if dot(w1.outward_normal, w2.outward_normal) > -0.99 {
                    continue;
                }
                let Some(n_perp) = unit(w1.outward_normal) else {
                    continue;
                };
                let slot_width = dot(sub(w2.centroid_mm, w1.centroid_mm), n_perp).abs();
                if slot_width < 1.0 {
                    continue;
                }
                // Check for downward-facing planar roof faces adjacent to w1 and/or w2 above floor.
                let roofs_of = |w: &MfgFace| -> Vec<&MfgFace> {
                    let [_, w_hi] = project_bbox(&w.aabb_mm, approach);
                    w.adjacent_faces
                        .iter()
                        .map(|&rid| topo.face(rid))
                        .filter(|rf| {
                            rf.surface_class == SurfaceClass::Plane
                                && dot(rf.outward_normal, approach) < -0.98
                                && {
                                    let rz = dot(rf.centroid_mm, approach);
                                    rz > z_bottom + 0.5
                                        && rz < part_top - 0.5
                                        && (rz - w_hi).abs() <= 0.25
                                }
                        })
                        .collect()
                };
                let r1 = roofs_of(w1);
                let r2 = roofs_of(w2);
                if r1.is_empty() && r2.is_empty() {
                    continue;
                }
                let all_roofs: Vec<&MfgFace> = r1.iter().chain(r2.iter()).copied().collect();
                let roof_z = all_roofs
                    .iter()
                    .map(|rf| dot(rf.centroid_mm, approach))
                    .sum::<f64>()
                    / all_roofs.len() as f64;
                if all_roofs
                    .iter()
                    .any(|rf| (dot(rf.centroid_mm, approach) - roof_z).abs() > 0.25)
                {
                    continue;
                }

                let Some(dir_3d) = unit(cross(approach, n_perp)) else {
                    continue;
                };
                let (origin, x_axis, y_axis) = local_frame(floor.centroid_mm, approach);
                let [u_lo, u_hi] = project_bbox(&floor.aabb_mm, dir_3d);
                let floor_u_center = dot(floor.centroid_mm, dir_3d);
                let du_lo = u_lo - floor_u_center;
                let du_hi = u_hi - floor_u_center;
                let u_dir_2d = [dot(dir_3d, x_axis), dot(dir_3d, y_axis)];
                let from_xy = [round4(du_lo * u_dir_2d[0]), round4(du_lo * u_dir_2d[1])];
                let to_xy = [round4(du_hi * u_dir_2d[0]), round4(du_hi * u_dir_2d[1])];

                // Measure upper throat width (`neck_width_mm`) between opposing roof inner edges.
                let (kind, neck_width_mm, z_top_mm) = if !r1.is_empty() && !r2.is_empty() {
                    let [r1_lo, r1_hi] = project_bbox(&r1[0].aabb_mm, n_perp);
                    let [r2_lo, r2_hi] = project_bbox(&r2[0].aabb_mm, n_perp);
                    // Gap between the two roof projections along n_perp is the neck throat width.
                    let gap = if r1_hi < r2_lo {
                        r2_lo - r1_hi
                    } else if r2_hi < r1_lo {
                        r1_lo - r2_hi
                    } else {
                        0.0
                    };
                    // Find z_top from throat walls rising above the roof faces.
                    let mut top_z = part_top;
                    for rf in &all_roofs {
                        for &tafid in &rf.adjacent_faces {
                            let taf = topo.face(tafid);
                            if taf.id == w1.id || taf.id == w2.id {
                                continue;
                            }
                            if taf.surface_class == SurfaceClass::Plane
                                && dot(taf.outward_normal, approach).abs() < 0.05
                            {
                                let [tlo, thi] = project_bbox(&taf.aabb_mm, approach);
                                if (tlo - roof_z).abs() <= 0.25 && thi > roof_z + 0.5 {
                                    top_z = top_z.min(thi);
                                }
                            }
                        }
                    }
                    if gap >= 0.5 && gap < slot_width - 0.2 {
                        ("t_slot", Some(round3(gap)), top_z)
                    } else {
                        ("undercut", None, part_top)
                    }
                } else {
                    ("undercut", None, part_top)
                };

                // Check if either end along `dir_3d` breaks out to the part boundary (`open_edge`).
                let [part_u_lo, part_u_hi] = project_bbox(
                    &d2cnc_cad::types::BoundingBox {
                        min: part_min,
                        max: part_max,
                    },
                    dir_3d,
                );
                let has_end_wall_lo = rising_walls.iter().any(|wf| {
                    wf.id != w1.id
                        && wf.id != w2.id
                        && dot(wf.outward_normal, dir_3d).abs() > 0.95
                        && (dot(wf.centroid_mm, dir_3d) - u_lo).abs() <= 0.5
                });
                let has_end_wall_hi = rising_walls.iter().any(|wf| {
                    wf.id != w1.id
                        && wf.id != w2.id
                        && dot(wf.outward_normal, dir_3d).abs() > 0.95
                        && (dot(wf.centroid_mm, dir_3d) - u_hi).abs() <= 0.5
                });
                let open_edge = ((u_lo - part_u_lo).abs() <= 0.25 && !has_end_wall_lo)
                    || ((part_u_hi - u_hi).abs() <= 0.25 && !has_end_wall_hi);

                let feat_id = graph.features_of_face(floor.id).first().map(|id| id.0);
                seen_floors.insert(floor.id);
                undercuts.push(ClearncUndercut2D {
                    feature_id: feat_id,
                    kind: kind.to_string(),
                    approach_dir: round_vec3(approach),
                    origin_mm: round_vec3(origin),
                    x_axis: round_vec3(x_axis),
                    y_axis: round_vec3(y_axis),
                    from_xy,
                    to_xy,
                    z_top_mm: round3(z_top_mm),
                    roof_z_mm: round3(roof_z),
                    z_bottom_mm: round3(z_bottom),
                    slot_width_mm: round3(slot_width),
                    neck_width_mm,
                    entry: if open_edge {
                        "open_edge".to_string()
                    } else {
                        "pre_bore".to_string()
                    },
                });
                break 'wall_pairs;
            }
        }
    }

    undercuts
}

fn arc_midpoint_2d(a: [f64; 2], b: [f64; 2], bulge: f64) -> [f64; 2] {
    let mx = 0.5 * (a[0] + b[0]);
    let my = 0.5 * (a[1] + b[1]);
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    // For CCW bulge > 0, the arc bows to the RIGHT of vector (a -> b), i.e., (+dy, -dx).
    [mx + 0.5 * bulge * dy, my - 0.5 * bulge * dx]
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

    #[test]
    fn extracts_open_slot_and_through_stadium_slot_centerlines_and_widths() {
        // Plate 120 x 80 x 20 with:
        // 1) Open straight slot along X on top (width=10mm in Y=[-5..5], open at +X edge, depth=8mm)
        // 2) Closed stadium through-slot along Y (width=12mm in X=[25..37], length=40mm in Y=[-20..20])
        let mut part = make_box([-60.0, -40.0, 0.0], [120.0, 80.0, 20.0]).unwrap();
        let open_slot = make_box([10.0, -5.0, 12.0], [55.0, 10.0, 12.0]).unwrap();
        part = subtract_solid(part, open_slot);

        let stadium_mid = make_box([-36.0, -14.0, -2.0], [12.0, 28.0, 26.0]).unwrap();
        let stadium_c1 = make_cylinder([-30.0, -14.0, -2.0], 6.0, 26.0).unwrap();
        let stadium_c2 = make_cylinder([-30.0, 14.0, -2.0], 6.0, 26.0).unwrap();
        let stadium = union_solid(union_solid(stadium_mid, stadium_c1), stadium_c2);
        part = subtract_solid(part, stadium);

        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let bridge = model.clearnc_bridge();

        let open = bridge
            .slots
            .iter()
            .find(|s| s.kind == "open_slot")
            .expect("expected open_slot centerline");
        assert!((open.width_mm - 10.0).abs() < 0.2, "got width {}", open.width_mm);
        assert_eq!(open.open_ends, 1, "expected 1 open end on +X edge");
        assert!(!open.is_through);
        assert_eq!(open.centerline.len(), 2);

        let thru = bridge
            .slots
            .iter()
            .find(|s| s.kind == "through_slot")
            .expect("expected stadium through_slot centerline");
        assert!((thru.width_mm - 12.0).abs() < 0.2, "got width {}", thru.width_mm);
        assert!(thru.is_through);
        assert_eq!(thru.open_ends, 0);
        assert_eq!(thru.centerline.len(), 2);
        // Stadium total length 40mm with R=6mm ends -> centerline length = 28mm.
        let cl_len = dist2(
            [thru.centerline[0].x, thru.centerline[0].y],
            [thru.centerline[1].x, thru.centerline[1].y],
        );
        assert!(
            (cl_len - 28.0).abs() < 0.3,
            "expected stadium centerline length ~28mm, got {cl_len}"
        );
    }

    #[test]
    fn extracts_tslot_undercut_metadata() {
        // Block 120 x 80 x 30 with full-length T-slot running along X (open at both X ends):
        // Upper throat: width=10mm (Y=[-5..5]), Z=[16..30]
        // Lower wide T-cavity: width=18mm (Y=[-9..9]), Z=[8..16]
        let mut part = make_box([-60.0, -40.0, 0.0], [120.0, 80.0, 30.0]).unwrap();
        let throat = make_box([-65.0, -5.0, 16.0], [130.0, 10.0, 18.0]).unwrap();
        let cavity = make_box([-65.0, -9.0, 8.0], [130.0, 18.0, 8.0]).unwrap();
        part = subtract_solid(part, throat);
        part = subtract_solid(part, cavity);

        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let bridge = model.clearnc_bridge();

        let tslot = bridge
            .undercuts
            .iter()
            .find(|u| u.kind == "t_slot")
            .expect("expected t_slot undercut metadata");
        assert!((tslot.slot_width_mm - 18.0).abs() < 0.25, "slot_width={}", tslot.slot_width_mm);
        assert!(
            (tslot.neck_width_mm.unwrap_or(0.0) - 10.0).abs() < 0.25,
            "neck_width={:?}",
            tslot.neck_width_mm
        );
        assert!((tslot.roof_z_mm - 16.0).abs() < 0.25, "roof_z={}", tslot.roof_z_mm);
        assert!((tslot.z_bottom_mm - 8.0).abs() < 0.25, "z_bottom={}", tslot.z_bottom_mm);
        assert_eq!(tslot.entry, "open_edge");

        // Verify `translated()` shifts undercut Z levels and origin losslessly.
        let shifted = bridge.translated([0.0, 0.0, -30.0]);
        let st = shifted
            .undercuts
            .iter()
            .find(|u| u.kind == "t_slot")
            .expect("translated t_slot");
        assert!((st.roof_z_mm - (-14.0)).abs() < 0.25);
        assert!((st.z_bottom_mm - (-22.0)).abs() < 0.25);
    }

    #[test]
    fn extracts_chamfer_edge_break_contour_size_and_floor_z() {
        use solidcore_ops::affine::{rotation, translation};
        // Stepped block: lower flange 100 x 60 x 10 (Z=[0..10]), upper boss 60 x 40 x 15 (Z=[10..25]).
        // Cut a 2mm x 45 deg chamfer along the +Y top edge of the boss (Y=20, Z=25).
        let base = make_box([-50.0, -30.0, 0.0], [100.0, 60.0, 10.0]).unwrap();
        let boss = make_box([-30.0, -20.0, 10.0], [60.0, 40.0, 15.0]).unwrap();
        let mut part = union_solid(base, boss);

        // 45-degree wedge positioned so its slanted face passes through (Y=18, Z=25) and (Y=20, Z=23).
        let wedge = make_box([-35.0, 0.0, 0.0], [70.0, 10.0, 10.0]).unwrap();
        let rot = rotation([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], -std::f64::consts::FRAC_PI_4).unwrap();
        wedge.transform(&rot).expect("rotate wedge");
        let tr = translation([0.0, 18.0, 25.0]).unwrap();
        wedge.transform(&tr).expect("translate wedge");
        part = subtract_solid(part, wedge);

        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let bridge = model.clearnc_bridge();

        let eb = bridge
            .edge_breaks
            .iter()
            .find(|e| {
                e.break_kind == "chamfer"
                    && e.approach_dir[2] > 0.99
                    && (e.z_face_mm - 25.0).abs() < 0.2
            })
            .expect("expected 2mm top-edge chamfer on +Z face");
        assert_eq!(eb.side, "outside");
        assert!((eb.size_mm - 2.0).abs() < 0.25, "size_mm={}", eb.size_mm);
        assert!(
            eb.floor_z_mm.is_some_and(|fz| (fz - 10.0).abs() < 0.25),
            "expected step floor_z ~10.0, got {:?}",
            eb.floor_z_mm
        );
        assert!(eb.contour.len() >= 2);
    }

    #[test]
    fn translated_shifts_patterns_too() {
        let mut part = make_box([10.0, 20.0, 0.0], [100.0, 60.0, 20.0]).unwrap();
        for &x in &[30.0, 60.0, 90.0] {
            for &y in &[35.0, 65.0] {
                let hole = make_cylinder([x, y, -2.0], 3.0, 24.0).unwrap();
                part = subtract_solid(part, hole);
            }
        }
        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let bridge = model.clearnc_bridge();
        let shifted = bridge.translated([-60.0, -50.0, -10.0]);
        let orig_grid = bridge
            .patterns
            .iter()
            .find(|p| matches!(p.transform, ClearncTransformHint::LinearGrid { .. }))
            .expect("orig grid");
        let mov_grid = shifted
            .patterns
            .iter()
            .find(|p| matches!(p.transform, ClearncTransformHint::LinearGrid { .. }))
            .expect("shifted grid");
        match (&orig_grid.transform, &mov_grid.transform) {
            (
                ClearncTransformHint::LinearGrid { origin_mm: o0, .. },
                ClearncTransformHint::LinearGrid { origin_mm: o1, .. },
            ) => {
                assert!((o1[0] - (o0[0] - 60.0)).abs() < 1e-2);
                assert!((o1[1] - (o0[1] - 50.0)).abs() < 1e-2);
                assert!((o1[2] - (o0[2] - 10.0)).abs() < 1e-2);
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn stitches_multi_face_coplanar_floor_canceling_internal_seam() {
        use crate::tier0::{AnalyticParams, ConvexityBand, CurvatureBounds};
        use d2cnc_cad::types::BoundingBox;
        use smallvec::smallvec;

        let mk_edge = |id: u32, s: [f64; 3], e: [f64; 3], faces: &[FaceId]| MfgEdge {
            id: EdgeId(id),
            curve_class: CurveClass::Line,
            length_mm: ((e[0] - s[0]).powi(2) + (e[1] - s[1]).powi(2) + (e[2] - s[2]).powi(2)).sqrt(),
            start: s,
            end: e,
            mid: [0.5 * (s[0] + e[0]), 0.5 * (s[1] + e[1]), 0.5 * (s[2] + e[2])],
            closed: false,
            degenerated: false,
            radius_mm: None,
            center: None,
            axis: None,
            dihedral_angle_deg: Some(0.0),
            signed_dihedral_deg: Some(0.0),
            convexity_band: ConvexityBand::Tangent,
            incident_faces: faces.iter().copied().collect(),
        };

        // Two coplanar floor halves at Z=5: left [0..20, 0..30], right [20..50, 0..30] sharing seam x=20.
        let f0 = FaceId(0);
        let f1 = FaceId(1);
        let edges = vec![
            mk_edge(0, [0.0, 0.0, 5.0], [20.0, 0.0, 5.0], &[f0]),
            mk_edge(1, [20.0, 0.0, 5.0], [20.0, 30.0, 5.0], &[f0, f1]), // internal seam!
            mk_edge(2, [20.0, 30.0, 5.0], [0.0, 30.0, 5.0], &[f0]),
            mk_edge(3, [0.0, 30.0, 5.0], [0.0, 0.0, 5.0], &[f0]),
            mk_edge(4, [20.0, 0.0, 5.0], [50.0, 0.0, 5.0], &[f1]),
            mk_edge(5, [50.0, 0.0, 5.0], [50.0, 30.0, 5.0], &[f1]),
            mk_edge(6, [50.0, 30.0, 5.0], [20.0, 30.0, 5.0], &[f1]),
        ];
        let mk_face = |id: FaceId, x0: f64, x1: f64, eids: Vec<EdgeId>, adj: FaceId| MfgFace {
            id,
            forward: true,
            surface_class: SurfaceClass::Plane,
            analytic: AnalyticParams::default(),
            outward_normal: [0.0, 0.0, 1.0],
            centroid_mm: [0.5 * (x0 + x1), 15.0, 5.0],
            area_mm2: (x1 - x0) * 30.0,
            aabb_mm: BoundingBox {
                min: [x0, 0.0, 5.0],
                max: [x1, 30.0, 5.0],
            },
            material_side: MaterialSide::Planar,
            curvature: CurvatureBounds::default(),
            loops: vec![MfgLoop {
                index: 0,
                is_outer: true,
                role: LoopRole::Outer,
                edge_ids: eids.clone(),
                adjacent_face_ids: vec![adj],
                bounds_mm: BoundingBox {
                    min: [x0, 0.0, 5.0],
                    max: [x1, 30.0, 5.0],
                },
                centroid_mm: [0.5 * (x0 + x1), 15.0, 5.0],
                signed_wall_extent_mm: 0.0,
            }],
            incident_edges: eids.into_iter().collect(),
            adjacent_faces: smallvec![adj],
        };
        let topo = FaceAdjacencyGraph {
            faces: vec![
                mk_face(f0, 0.0, 20.0, vec![EdgeId(0), EdgeId(1), EdgeId(2), EdgeId(3)], f1),
                mk_face(f1, 20.0, 50.0, vec![EdgeId(4), EdgeId(5), EdgeId(6), EdgeId(1)], f0),
            ],
            edges,
        };

        let (origin, x_axis, y_axis, level, outer, islands) =
            extract_coplanar_faces_contour(&[f0, f1], [0.0, 0.0, 1.0], Some(5.0), true, true, &topo)
                .expect("stitched multi-face contour");
        assert!((level - 5.0).abs() < 1e-3);
        assert!(islands.is_empty());
        assert_eq!(x_axis, [1.0, 0.0, 0.0]);
        assert_eq!(y_axis, [0.0, 1.0, 0.0]);
        let area = signed_area_2d(&outer);
        assert!((area - 1500.0).abs() < 1.0, "expected merged area 1500 mm2, got {area}");
        // Verify world X span covers [0..50] and Y covers [0..30].
        let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
        for v in &outer {
            min_x = min_x.min(origin[0] + v.x);
            max_x = max_x.max(origin[0] + v.x);
            min_y = min_y.min(origin[1] + v.y);
            max_y = max_y.max(origin[1] + v.y);
        }
        assert!((min_x - 0.0).abs() < 1e-2 && (max_x - 50.0).abs() < 1e-2);
        assert!((min_y - 0.0).abs() < 1e-2 && (max_y - 30.0).abs() < 1e-2);
    }
}
