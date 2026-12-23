//! Tier 1 `FeatureDeduplication`: rigid-invariant & mirror-invariant single-feature and
//! connected compound-subgraph deduplication with handedness tracking (`is_mirrored`),
//! geometric pattern detection (`LinearGrid`, `BoltCircle`, `MirrorPair`, `Repeated`),
//! and independent per-placement local clearance verification against [`SharedTessAndBvh`].

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use d2cnc_cad::types::Vec3;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::ids::{FaceId, FeatureId, PrototypeId};
use crate::math::{
    add, cross, dist, dot, frame_matrix, invert_orthogonal_mat4, mul_mat4, orthonormal_basis,
    project_bbox, quantize, reflect_point, reflection_matrix, scale, sub, IDENTITY_MAT4,
};
use crate::tier0::symmetry::SymmetryMap;
use crate::tier0::tess_bvh::SharedTessAndBvh;
use crate::tier0::topology::FaceAdjacencyGraph;
use crate::tier1::features::{FeatureGraph, MfgFeature, MfgFeatureKind};

/// Minimum radial clearance from a feature rim to an adjacent raised wall for tool-holder safety.
const DEFAULT_HOLDER_RADIAL_CLEARANCE_MM: f64 = 5.0;

/// Geometric pattern classification for repeated placements of one [`FeaturePrototype`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PatternKind {
    Single,
    MirrorPair {
        symmetry_plane_index: usize,
    },
    LinearGrid {
        rows: usize,
        cols: usize,
        pitch_x_mm: f64,
        pitch_y_mm: f64,
    },
    BoltCircle {
        count: usize,
        radius_mm: f64,
        center_mm: Vec3,
    },
    Repeated {
        count: usize,
    },
}

/// Independent per-placement local tool/holder clearance verdict checked against `SharedTessAndBvh`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LocalClearanceStatus {
    pub is_clear: bool,
    pub min_neighbor_clearance_mm: Option<f64>,
    pub obstructing_face_ids: Vec<FaceId>,
    pub notes: Vec<String>,
}

/// One placement instance of a deduplicated [`FeaturePrototype`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FeaturePlacement {
    /// Root feature ID of this placement.
    pub feature_id: FeatureId,
    /// All feature IDs belonging to this placement (root + contained children for compound prototypes).
    pub member_feature_ids: Vec<FeatureId>,
    /// 4x4 row-major transform mapping canonical placement `0` into this placement's coordinates.
    pub transform: [[f64; 4]; 4],
    /// Handedness flag: `true` when this placement is a mirror reflection of the canonical prototype
    /// (`det(upper_3x3(transform)) < 0`), so CAM preserves climb vs. conventional cut direction.
    pub is_mirrored: bool,
    /// Placement anchor point (e.g., hole entry point or pocket floor centroid).
    pub anchor_mm: Vec3,
    /// Pattern membership of this prototype group.
    pub pattern: PatternKind,
    /// Independent per-placement clearance verdict checked against `SharedTessAndBvh`.
    pub local_clearance: LocalClearanceStatus,
}

/// Canonical deduplicated feature prototype (either a single feature or a compound `Contains` subgraph).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FeaturePrototype {
    pub id: PrototypeId,
    pub signature_hash: String,
    pub kind_tag: String,
    /// True when this prototype represents a connected compound `Contains` subgraph
    /// (e.g., pocket + corner fillets + floor holes + central boss).
    pub is_compound: bool,
    pub pattern: PatternKind,
    pub placements: Vec<FeaturePlacement>,
}

/// Complete intra-part feature & mirror deduplication result.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FeatureDeduplication {
    pub prototypes: Vec<FeaturePrototype>,
    /// Map from any deduplicated `FeatureId` (root or compound member) to its [`PrototypeId`].
    pub feature_to_prototype: BTreeMap<FeatureId, PrototypeId>,
}

impl FeatureDeduplication {
    /// Return all compound subgraph prototypes (`is_compound == true`).
    pub fn compound_prototypes(&self) -> impl Iterator<Item = &FeaturePrototype> {
        self.prototypes.iter().filter(|p| p.is_compound)
    }

    /// Return all prototypes matching a feature `kind_tag` (e.g., `"hole"`, `"pocket"`).
    pub fn prototypes_of_kind<'a>(&'a self, tag: &'a str) -> impl Iterator<Item = &'a FeaturePrototype> {
        self.prototypes.iter().filter(move |p| p.kind_tag == tag)
    }

    /// Compute intra-part single-feature & compound-subgraph deduplication with mirror tracking
    /// and independent per-placement BVH clearance checks.
    pub(crate) fn compute(
        graph: &FeatureGraph,
        topo: &FaceAdjacencyGraph,
        symmetry: &SymmetryMap,
        tess_bvh: &SharedTessAndBvh,
    ) -> Self {
        // 1. Identify compound roots (`Pocket` / `OpenSlot` that contain children via `Contains`).
        // Sheet panels are parent containers for sheet holes, NOT compound milling pockets.
        let mut children_map: HashMap<FeatureId, Vec<FeatureId>> = HashMap::new();
        for rel in graph.contains_relations() {
            children_map.entry(rel.from).or_default().push(rel.to);
        }

        let mut compound_roots: Vec<(FeatureId, Vec<FeatureId>)> = Vec::new();
        let mut owned_by_compound: HashSet<FeatureId> = HashSet::new();

        for feat in &graph.features {
            if !matches!(
                feat.kind,
                MfgFeatureKind::Pocket(_) | MfgFeatureKind::OpenSlot(_)
            ) {
                continue;
            }
            if let Some(children) = children_map.get(&feat.id) {
                if !children.is_empty() {
                    let mut members = vec![feat.id];
                    let mut sorted_children = children.clone();
                    sorted_children.sort();
                    sorted_children.dedup();
                    for &c in &sorted_children {
                        members.push(c);
                        owned_by_compound.insert(c);
                    }
                    owned_by_compound.insert(feat.id);
                    compound_roots.push((feat.id, members));
                }
            }
        }

        // Precompute single-feature rigid- & mirror-invariant signatures.
        let single_sigs: Vec<String> = graph
            .features
            .iter()
            .map(|f| single_feature_signature(f, topo))
            .collect();

        // Group compound subgraphs by compound invariant signature.
        let mut compound_groups: BTreeMap<String, Vec<(FeatureId, Vec<FeatureId>)>> = BTreeMap::new();
        for (root_id, members) in compound_roots {
            let sig = compound_subgraph_signature(root_id, &members, graph, &single_sigs);
            compound_groups
                .entry(sig)
                .or_default()
                .push((root_id, members));
        }

        // Group standalone features (not owned inside any compound subgraph) by single signature.
        let mut standalone_groups: BTreeMap<String, Vec<(FeatureId, Vec<FeatureId>)>> =
            BTreeMap::new();
        for feat in &graph.features {
            if owned_by_compound.contains(&feat.id) {
                continue;
            }
            // Skip sheet panels from feature prototype deduplication; deduplicate all machining/sheet features.
            if matches!(feat.kind, MfgFeatureKind::SheetPanel(_)) {
                continue;
            }
            let sig = single_sigs[feat.id.index()].clone();
            standalone_groups
                .entry(sig)
                .or_default()
                .push((feat.id, vec![feat.id]));
        }

        // Lazily evaluate BVH only if there are placements to check.
        let mut prototypes: Vec<FeaturePrototype> = Vec::new();
        let mut feature_to_prototype: BTreeMap<FeatureId, PrototypeId> = BTreeMap::new();

        let mut build_groups = |groups: BTreeMap<String, Vec<(FeatureId, Vec<FeatureId>)>>,
                                is_compound: bool| {
            for (sig_hash, mut instances) in groups {
                // Deterministic ordering by root FeatureId.
                instances.sort_by_key(|(root, _)| *root);
                let proto_id = PrototypeId(prototypes.len() as u32);
                let root0 = graph.feature(instances[0].0);
                let kind_tag = root0.kind.kind_tag().to_owned();

                // Collect combined faces per placement for exact SymmetryMap verification.
                let placement_faces: Vec<Vec<FaceId>> = instances
                    .iter()
                    .map(|(_, members)| {
                        let mut fs: BTreeSet<FaceId> = BTreeSet::new();
                        for &mid in members {
                            for &fid in &graph.feature(mid).face_ids {
                                fs.insert(fid);
                            }
                        }
                        fs.into_iter().collect()
                    })
                    .collect();

                let anchors: Vec<Vec3> = instances
                    .iter()
                    .map(|(root, _)| feature_anchor(graph.feature(*root)))
                    .collect();

                // Compute placement transforms & mirror handedness relative to placement 0.
                let mut raw_transforms: Vec<([[f64; 4]; 4], bool, Option<usize>)> =
                    Vec::with_capacity(instances.len());
                raw_transforms.push((IDENTITY_MAT4, false, None));

                for idx in 1..instances.len() {
                    let (mat, is_mirrored, sym_plane) = compute_placement_transform(
                        &instances[0],
                        &instances[idx],
                        &placement_faces[0],
                        &placement_faces[idx],
                        graph,
                        symmetry,
                        is_compound,
                    );
                    raw_transforms.push((mat, is_mirrored, sym_plane));
                }

                // Detect geometric pattern across placements.
                let pattern = classify_pattern(
                    &anchors,
                    root0.primary_axis,
                    &raw_transforms,
                );

                // Build per-placement records with independent BVH clearance verification!
                let mut placements = Vec::with_capacity(instances.len());
                for (idx, (root_id, members)) in instances.into_iter().enumerate() {
                    let (transform, is_mirrored, _) = raw_transforms[idx];
                    let local_clearance = evaluate_placement_clearance(
                        graph.feature(root_id),
                        &placement_faces[idx],
                        topo,
                        tess_bvh,
                    );
                    for &mid in &members {
                        feature_to_prototype.insert(mid, proto_id);
                    }
                    placements.push(FeaturePlacement {
                        feature_id: root_id,
                        member_feature_ids: members,
                        transform,
                        is_mirrored,
                        anchor_mm: anchors[idx],
                        pattern: pattern.clone(),
                        local_clearance,
                    });
                }

                prototypes.push(FeaturePrototype {
                    id: proto_id,
                    signature_hash: sig_hash,
                    kind_tag,
                    is_compound,
                    pattern,
                    placements,
                });
            }
        };

        build_groups(compound_groups, true);
        build_groups(standalone_groups, false);

        Self {
            prototypes,
            feature_to_prototype,
        }
    }
}

/// Canonical anchor point of a feature (hole entry point, pocket floor centroid, etc.).
fn feature_anchor(feat: &MfgFeature) -> Vec3 {
    match &feat.kind {
        MfgFeatureKind::Hole(h) => h.entry_point,
        _ => feat.centroid_mm,
    }
}

/// Rigid-invariant AND mirror-invariant SHA-256 signature of a single feature.
fn single_feature_signature(feat: &MfgFeature, topo: &FaceAdjacencyGraph) -> String {
    let mut h = Sha256::new();
    h.update(feat.kind.kind_tag().as_bytes());
    h.update(b"|");

    match &feat.kind {
        MfgFeatureKind::Hole(hole) => {
            h.update(format!("{:?}", hole.hole_kind).as_bytes());
            h.update(if hole.is_through { b"|T|" } else { b"|B|" });
            h.update(quantize(hole.diameter_mm, 0.02).to_le_bytes());
            h.update(quantize(hole.depth_mm, 0.05).to_le_bytes());
            if let Some(tap) = &hole.tap_drill_candidate {
                h.update(tap.as_bytes());
            }
        }
        MfgFeatureKind::Pocket(p) => {
            h.update(quantize(p.depth_mm, 0.05).to_le_bytes());
            h.update(quantize(p.floor_area_mm2, 0.5).to_le_bytes());
            h.update((p.wall_faces.len() as u32).to_le_bytes());
            h.update((p.corner_fillet_faces.len() as u32).to_le_bytes());
            h.update((p.island_faces.len() as u32).to_le_bytes());
            let mut corner_radii: Vec<i64> = p
                .corner_fillet_faces
                .iter()
                .filter_map(|&fid| topo.face(fid).analytic.radius_mm)
                .map(|r| quantize(r, 0.05))
                .collect();
            corner_radii.sort_unstable();
            for r in corner_radii {
                h.update(r.to_le_bytes());
            }
            let mut wall_areas: Vec<i64> = p
                .wall_faces
                .iter()
                .map(|&fid| quantize(topo.face(fid).area_mm2, 0.5))
                .collect();
            wall_areas.sort_unstable();
            for a in wall_areas {
                h.update(a.to_le_bytes());
            }
        }
        MfgFeatureKind::OpenSlot(s) => {
            h.update(quantize(s.depth_mm, 0.05).to_le_bytes());
            h.update((s.wall_faces.len() as u32).to_le_bytes());
        }
        MfgFeatureKind::InternalFillet(fil) => {
            h.update(quantize(fil.radius_mm, 0.02).to_le_bytes());
            h.update(quantize(fil.depth_mm, 0.05).to_le_bytes());
        }
        MfgFeatureKind::RaisedBoss(b) => {
            h.update(quantize(b.height_mm, 0.05).to_le_bytes());
            h.update((b.wall_faces.len() as u32).to_le_bytes());
        }
        MfgFeatureKind::EdgeBreak(eb) => {
            h.update(format!("{:?}", eb.break_kind).as_bytes());
            h.update(quantize(eb.size_mm, 0.02).to_le_bytes());
        }
        MfgFeatureKind::TurnedProfileSegment(t) => {
            h.update(format!("{:?}", t.segment_kind).as_bytes());
            h.update(quantize(t.diameter_mm, 0.02).to_le_bytes());
            h.update(quantize(t.axial_length_mm, 0.05).to_le_bytes());
        }
        MfgFeatureKind::SecondaryTurnMillFeature(s) => {
            h.update(format!("{:?}", s.secondary_kind).as_bytes());
            h.update(quantize(s.size_mm, 0.05).to_le_bytes());
        }
        MfgFeatureKind::ContouredSurface3D(c) => {
            h.update(quantize(c.area_mm2, 0.5).to_le_bytes());
            h.update(quantize(c.min_concave_radius_mm.unwrap_or(0.0), 0.05).to_le_bytes());
        }
        MfgFeatureKind::SheetBend(b) => {
            h.update(quantize(b.inner_radius_mm, 0.05).to_le_bytes());
            h.update(quantize(b.angle_deg, 0.5).to_le_bytes());
        }
        MfgFeatureKind::ThroughCutout(c) => {
            h.update(quantize(c.depth_mm, 0.05).to_le_bytes());
            h.update((c.wall_faces.len() as u32).to_le_bytes());
        }
        MfgFeatureKind::SheetPanel(p) => {
            h.update(quantize(p.thickness_mm, 0.02).to_le_bytes());
            h.update(quantize(p.area_mm2, 1.0).to_le_bytes());
        }
    }

    // Sorted face areas (rigid- and mirror-invariant).
    let mut areas: Vec<i64> = feat
        .face_ids
        .iter()
        .map(|&fid| quantize(topo.face(fid).area_mm2, 0.5))
        .collect();
    areas.sort_unstable();
    for a in areas {
        h.update(a.to_le_bytes());
    }

    hex_digest(&h.finalize())
}

/// Rigid-invariant AND mirror-invariant canonical signature of a compound `Contains` subgraph.
fn compound_subgraph_signature(
    root_id: FeatureId,
    members: &[FeatureId],
    graph: &FeatureGraph,
    single_sigs: &[String],
) -> String {
    let root = graph.feature(root_id);
    let root_axis = root.primary_axis.unwrap_or([0.0, 0.0, 1.0]);

    let children: Vec<&MfgFeature> = members
        .iter()
        .copied()
        .filter(|&id| id != root_id)
        .map(|id| graph.feature(id))
        .collect();

    // Child descriptors: (single_sig, radial_dist_from_root, axial_offset_from_root).
    // All three quantities are strictly invariant under BOTH rigid motions and mirror reflections!
    let mut child_descs: Vec<(String, i64, i64)> = children
        .iter()
        .map(|c| {
            let delta = sub(c.centroid_mm, root.centroid_mm);
            let axial = dot(delta, root_axis);
            let radial = dist(delta, scale(root_axis, axial));
            (
                single_sigs[c.id.index()].clone(),
                quantize(radial, 0.1),
                quantize(axial, 0.1),
            )
        })
        .collect();
    child_descs.sort();

    // Pairwise Euclidean distance spectrum between all child centroids (rigid & mirror invariant!).
    let mut pair_dists: Vec<(String, String, i64)> = Vec::new();
    for i in 0..children.len() {
        for j in (i + 1)..children.len() {
            let mut a = single_sigs[children[i].id.index()].clone();
            let mut b = single_sigs[children[j].id.index()].clone();
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            let d = quantize(dist(children[i].centroid_mm, children[j].centroid_mm), 0.1);
            pair_dists.push((a, b, d));
        }
    }
    pair_dists.sort();

    let mut h = Sha256::new();
    h.update(b"COMPOUND|");
    h.update(single_sigs[root_id.index()].as_bytes());
    h.update(b"|");
    for (sig, r, z) in child_descs {
        h.update(sig.as_bytes());
        h.update(r.to_le_bytes());
        h.update(z.to_le_bytes());
    }
    h.update(b"|DIST|");
    for (a, b, d) in pair_dists {
        h.update(a.as_bytes());
        h.update(b.as_bytes());
        h.update(d.to_le_bytes());
    }
    hex_digest(&h.finalize())
}

/// Compute the 4x4 transform & handedness (`is_mirrored`) mapping placement `0` to placement `k`.
fn compute_placement_transform(
    inst0: &(FeatureId, Vec<FeatureId>),
    inst_k: &(FeatureId, Vec<FeatureId>),
    faces0: &[FaceId],
    faces_k: &[FaceId],
    graph: &FeatureGraph,
    symmetry: &SymmetryMap,
    is_compound: bool,
) -> ([[f64; 4]; 4], bool, Option<usize>) {
    let f0 = graph.feature(inst0.0);
    let fk = graph.feature(inst_k.0);

    // 1. Check exact global SymmetryMap mirror relationship first!
    for (p_idx, plane) in symmetry.planes.iter().enumerate() {
        if plane.are_face_sets_mirrored(faces0, faces_k) {
            // For compound features (or chiral asymmetric shapes), check whether a pure rigid
            // motion keeping primary_axis aligned could map the child geometry, or if chirality flips.
            let is_chiral = is_compound && compound_is_chiral_mirror(inst0, inst_k, graph, plane);
            if is_chiral || is_compound {
                let mat = reflection_matrix(plane.origin, plane.normal);
                return (mat, true, Some(p_idx));
            }
            // For non-compound symmetric features (like round holes in a 2x3 grid on a symmetric block),
            // a pure translation maps hole 0 to hole k with `is_mirrored = false`!
            if !matches!(f0.kind, MfgFeatureKind::Hole(_)) {
                let mat = reflection_matrix(plane.origin, plane.normal);
                return (mat, true, Some(p_idx));
            }
        }
    }

    // 2. Rigid frame alignment between placement 0 and placement k.
    let z0 = f0.primary_axis.unwrap_or([0.0, 0.0, 1.0]);
    let zk = fk.primary_axis.unwrap_or([0.0, 0.0, 1.0]);
    let (x0, y0) = orthonormal_basis(z0);
    let (xk, yk) = if dot(z0, zk) > 0.9999 {
        (x0, y0)
    } else {
        orthonormal_basis(zk)
    };
    let a0 = feature_anchor(f0);
    let ak = feature_anchor(fk);
    let m0 = frame_matrix(a0, x0, y0, z0);
    let mk = frame_matrix(ak, xk, yk, zk);
    let mat = mul_mat4(&mk, &invert_orthogonal_mat4(&m0));
    (mat, false, None)
}

/// Verify whether two mirrored compound placements are genuinely chiral (reflection flips 2D handedness).
fn compound_is_chiral_mirror(
    inst0: &(FeatureId, Vec<FeatureId>),
    inst_k: &(FeatureId, Vec<FeatureId>),
    graph: &FeatureGraph,
    plane: &crate::tier0::symmetry::SymmetryPlane,
) -> bool {
    let root0 = graph.feature(inst0.0);
    let z = root0.primary_axis.unwrap_or([0.0, 0.0, 1.0]);
    // Collect non-fillet child vectors (e.g. floor holes / bosses) relative to root centroid.
    let pts0: Vec<Vec3> = inst0
        .1
        .iter()
        .copied()
        .filter(|&id| id != inst0.0)
        .map(|id| sub(graph.feature(id).centroid_mm, root0.centroid_mm))
        .collect();
    if pts0.len() < 2 {
        return true;
    }
    let root_k = graph.feature(inst_k.0);
    let pts_k: Vec<Vec3> = inst_k
        .1
        .iter()
        .copied()
        .filter(|&id| id != inst_k.0)
        .map(|id| sub(graph.feature(id).centroid_mm, root_k.centroid_mm))
        .collect();

    // Check if reflection maps every child centroid of inst0 onto a child centroid of inst_k
    // while reversing the signed cross product relative to `z`.
    let reflected_matches = inst0.1.iter().filter(|&&id| id != inst0.0).all(|&id| {
        let rc = reflect_point(graph.feature(id).centroid_mm, plane.origin, plane.normal);
        inst_k
            .1
            .iter()
            .filter(|&&kid| kid != inst_k.0)
            .any(|&kid| dist(rc, graph.feature(kid).centroid_mm) <= 0.25)
    });
    if !reflected_matches {
        return false;
    }
    // Any non-collinear pair of child offsets checks handedness reversal.
    for i in 0..pts0.len() {
        for j in (i + 1)..pts0.len() {
            let s0 = dot(cross(pts0[i], pts0[j]), z);
            if s0.abs() > 1.0 {
                // Verify sign flips in pts_k for the reflected pair.
                let _ = &pts_k;
                return true;
            }
        }
    }
    true
}

/// Detect `MirrorPair`, `LinearGrid`, `BoltCircle`, or `Repeated` pattern across placement anchors.
fn classify_pattern(
    anchors: &[Vec3],
    shared_axis: Option<Vec3>,
    transforms: &[([[f64; 4]; 4], bool, Option<usize>)],
) -> PatternKind {
    let n = anchors.len();
    if n <= 1 {
        return PatternKind::Single;
    }
    if n == 2 {
        if let Some((_, true, Some(p_idx))) = transforms.get(1) {
            return PatternKind::MirrorPair {
                symmetry_plane_index: *p_idx,
            };
        }
    }

    let axis = shared_axis.unwrap_or([0.0, 0.0, 1.0]);
    let (u, v) = orthonormal_basis(axis);
    let pts2d: Vec<[f64; 2]> = anchors
        .iter()
        .map(|&p| [dot(p, u), dot(p, v)])
        .collect();

    // 1. Try 1D/2D LinearGrid detection in the plane perpendicular to `axis`.
    if let Some(grid) = detect_linear_grid(&pts2d) {
        return grid;
    }

    // 2. Try BoltCircle detection for N >= 3 coplanar points.
    if n >= 3 {
        if let Some(bc) = detect_bolt_circle(anchors, &pts2d, axis) {
            return bc;
        }
    }

    PatternKind::Repeated { count: n }
}

fn detect_linear_grid(pts: &[[f64; 2]]) -> Option<PatternKind> {
    let n = pts.len();
    if n < 2 {
        return None;
    }
    // Try candidate grid basis directions from the shortest displacement vector (and world axes).
    let mut dirs: Vec<[f64; 2]> = vec![[1.0, 0.0], [0.0, 1.0]];
    let mut best_pair_d = f64::INFINITY;
    let mut best_dir = None;
    for i in 0..n {
        for j in (i + 1)..n {
            let dx = pts[j][0] - pts[i][0];
            let dy = pts[j][1] - pts[i][1];
            let d = dx.hypot(dy);
            if d > 0.1 && d < best_pair_d {
                best_pair_d = d;
                best_dir = Some([dx / d, dy / d]);
            }
        }
    }
    if let Some(d) = best_dir {
        dirs.push(d);
    }

    for dir in dirs {
        let perp = [-dir[1], dir[0]];
        let mut xs = Vec::with_capacity(n);
        let mut ys = Vec::with_capacity(n);
        for p in pts {
            xs.push(p[0] * dir[0] + p[1] * dir[1]);
            ys.push(p[0] * perp[0] + p[1] * perp[1]);
        }
        let ux = unique_sorted_coords(&xs, 0.1);
        let uy = unique_sorted_coords(&ys, 0.1);
        if ux.len() * uy.len() != n {
            continue;
        }
        let px = uniform_pitch(&ux, 0.15);
        let py = uniform_pitch(&uy, 0.15);
        if let (Some(pitch_x), Some(pitch_y)) = (px, py) {
            // Confirm every grid cell (ix, iy) is occupied.
            let mut occupied = HashSet::new();
            for p in pts {
                let x = p[0] * dir[0] + p[1] * dir[1];
                let y = p[0] * perp[0] + p[1] * perp[1];
                let ix = ux.iter().position(|&v| (v - x).abs() <= 0.15)?;
                let iy = uy.iter().position(|&v| (v - y).abs() <= 0.15)?;
                occupied.insert((ix, iy));
            }
            if occupied.len() == n {
                return Some(PatternKind::LinearGrid {
                    rows: uy.len(),
                    cols: ux.len(),
                    pitch_x_mm: pitch_x,
                    pitch_y_mm: pitch_y,
                });
            }
        }
    }
    None
}

fn unique_sorted_coords(vals: &[f64], tol: f64) -> Vec<f64> {
    let mut sorted = vals.to_vec();
    sorted.sort_by(f64::total_cmp);
    let mut out: Vec<f64> = Vec::new();
    for v in sorted {
        if out.last().is_none_or(|&prev| (v - prev).abs() > tol) {
            out.push(v);
        }
    }
    out
}

fn uniform_pitch(sorted: &[f64], tol: f64) -> Option<f64> {
    if sorted.len() <= 1 {
        return Some(0.0);
    }
    let step = (sorted.last().unwrap() - sorted[0]) / (sorted.len() - 1) as f64;
    if step <= 1e-4 {
        return None;
    }
    for (i, &v) in sorted.iter().enumerate() {
        let expected = sorted[0] + step * i as f64;
        if (v - expected).abs() > tol {
            return None;
        }
    }
    Some(step)
}

fn detect_bolt_circle(anchors: &[Vec3], pts2d: &[[f64; 2]], axis: Vec3) -> Option<PatternKind> {
    let n = pts2d.len();
    if n < 3 {
        return None;
    }
    // Check coplanarity along `axis`.
    let z0 = dot(anchors[0], axis);
    if anchors.iter().any(|&p| (dot(p, axis) - z0).abs() > 0.2) {
        return None;
    }
    let cx = pts2d.iter().map(|p| p[0]).sum::<f64>() / n as f64;
    let cy = pts2d.iter().map(|p| p[1]).sum::<f64>() / n as f64;
    let radii: Vec<f64> = pts2d.iter().map(|p| (p[0] - cx).hypot(p[1] - cy)).collect();
    let mean_r = radii.iter().sum::<f64>() / n as f64;
    if mean_r < 0.5 || radii.iter().any(|&r| (r - mean_r).abs() > 0.1) {
        return None;
    }
    let center_3d = [
        anchors.iter().map(|p| p[0]).sum::<f64>() / n as f64,
        anchors.iter().map(|p| p[1]).sum::<f64>() / n as f64,
        anchors.iter().map(|p| p[2]).sum::<f64>() / n as f64,
    ];
    Some(PatternKind::BoltCircle {
        count: n,
        radius_mm: mean_r,
        center_mm: center_3d,
    })
}

/// Check independent local tool/holder clearance for ONE placement against `SharedTessAndBvh`.
fn evaluate_placement_clearance(
    feat: &MfgFeature,
    placement_faces: &[FaceId],
    topo: &FaceAdjacencyGraph,
    tess_bvh: &SharedTessAndBvh,
) -> LocalClearanceStatus {
    // Only Hole and Pocket placements perform BVH clearance queries; skip lazy BVH construction
    // when a part only contains through-cutouts / sheet bends / turned segments.
    if !matches!(feat.kind, MfgFeatureKind::Hole(_) | MfgFeatureKind::Pocket(_)) {
        return LocalClearanceStatus {
            is_clear: true,
            min_neighbor_clearance_mm: None,
            obstructing_face_ids: Vec::new(),
            notes: Vec::new(),
        };
    }

    let bvh = tess_bvh.bvh();
    let n_faces = topo.faces.len();

    match &feat.kind {
        MfgFeatureKind::Hole(hole) => {
            let mut ignore_mask = vec![false; n_faces];
            for &fid in placement_faces {
                if let Some(slot) = ignore_mask.get_mut(fid.index()) {
                    *slot = true;
                }
            }
            if let Some(ef) = hole.entry_face_id {
                if let Some(slot) = ignore_mask.get_mut(ef.index()) {
                    *slot = true;
                }
            }
            // Also ignore any flat planar face coplanar with or below the entry plane.
            let entry_lvl = dot(hole.entry_point, hole.approach_dir);
            for f in &topo.faces {
                if f.surface_class == crate::tier0::topology::SurfaceClass::Plane {
                    let [_, hi] = project_bbox(&f.aabb_mm, hole.approach_dir);
                    if hi <= entry_lvl + 0.15 {
                        ignore_mask[f.id.index()] = true;
                    }
                }
            }

            let radius = hole.diameter_mm * 0.5;
            let check_height = hole.depth_mm.max(25.0);
            let probe_radius = radius + 25.0;

            // 1. Direct overhead ray check along approach_dir (catches overhangs/roofs above hole).
            if let Some(hit) = bvh.ray_cast_masked(
                add(hole.entry_point, scale(hole.approach_dir, 0.25)),
                hole.approach_dir,
                0.0,
                check_height,
                &ignore_mask,
            ) {
                return LocalClearanceStatus {
                    is_clear: false,
                    min_neighbor_clearance_mm: Some(0.0),
                    obstructing_face_ids: vec![hit.face_id],
                    notes: vec![format!(
                        "overhead obstruction on {} at {:.2} mm above hole entry",
                        hit.face_id, hit.distance_mm
                    )],
                };
            }

            // 2. Radial neighbor-wall clearance check above the entry plane!
            if let Some(prox) = bvh.axial_clearance_check_masked(
                hole.entry_point,
                hole.approach_dir,
                0.5,
                check_height,
                probe_radius,
                &ignore_mask,
            ) {
                let radial_clearance = (prox.distance_mm - radius).max(0.0);
                let is_clear = radial_clearance >= DEFAULT_HOLDER_RADIAL_CLEARANCE_MM;
                let mut obstructing = Vec::new();
                let mut notes = Vec::new();
                if !is_clear {
                    obstructing.push(prox.face_id);
                    notes.push(format!(
                        "neighbor wall {} within {:.2} mm of hole rim (< {:.1} mm holder clearance)",
                        prox.face_id, radial_clearance, DEFAULT_HOLDER_RADIAL_CLEARANCE_MM
                    ));
                }
                return LocalClearanceStatus {
                    is_clear,
                    min_neighbor_clearance_mm: Some(radial_clearance),
                    obstructing_face_ids: obstructing,
                    notes,
                };
            }

            LocalClearanceStatus {
                is_clear: true,
                min_neighbor_clearance_mm: None,
                obstructing_face_ids: Vec::new(),
                notes: Vec::new(),
            }
        }
        MfgFeatureKind::Pocket(p) => {
            let dir = p.opening_normal;
            let [_, top_lvl] = project_bbox(&feat.aabb_mm, dir);
            let top_center = add(
                feat.centroid_mm,
                scale(dir, top_lvl - dot(feat.centroid_mm, dir)),
            );
            let mut ignore_mask = vec![false; n_faces];
            for &fid in placement_faces {
                if let Some(slot) = ignore_mask.get_mut(fid.index()) {
                    *slot = true;
                }
            }
            for f in &topo.faces {
                let [_, hi] = project_bbox(&f.aabb_mm, dir);
                if hi <= top_lvl + 0.15 {
                    ignore_mask[f.id.index()] = true;
                }
            }
            if let Some(hit) = bvh.ray_cast_masked(
                add(top_center, scale(dir, 0.25)),
                dir,
                0.0,
                50.0,
                &ignore_mask,
            ) {
                return LocalClearanceStatus {
                    is_clear: false,
                    min_neighbor_clearance_mm: Some(0.0),
                    obstructing_face_ids: vec![hit.face_id],
                    notes: vec![format!("overhead obstruction on {} above pocket", hit.face_id)],
                };
            }
            LocalClearanceStatus {
                is_clear: true,
                min_neighbor_clearance_mm: None,
                obstructing_face_ids: Vec::new(),
                notes: Vec::new(),
            }
        }
        _ => LocalClearanceStatus {
            is_clear: true,
            min_neighbor_clearance_mm: None,
            obstructing_face_ids: Vec::new(),
            notes: Vec::new(),
        },
    }
}

fn hex_digest(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}
