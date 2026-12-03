//! Two-Stage Manufacturing-Grade Solid Fingerprinting & Assembly Deduplication.
//!
//! Computes rigid-invariant fingerprints for CAD solids so identical instances inside a large
//! assembly — or across revisions of an uploaded STEP file — can be deduplicated safely:
//!
//! - **Stage 1 (`bucket_key`)**: Fast rigid-invariant bucket key from topology counts,
//!   surface-type histogram, quantized exact volume & surface area, sorted stock-frame extents,
//!   and sorted principal moments of inertia.
//! - **Stage 2 (`wl_topology_hash`)**: 3-round Weisfeiler-Lehman B-rep face-adjacency refinement
//!   using rigid- & mirror-invariant face features (surface type, material side, area,
//!   radius/perimeter/extent, centroid distance to center of mass, adjacency degree, wire count).
//!   Distinguishes shifted holes, swapped pockets, and relocated fillets in microseconds.
//! - **Dual Keys**:
//!   - `pricing_key`: Stage 1 + Stage 2 (**mirror-invariant**, so Left/Right mirror pairs safely
//!     share pricing and cycle-time estimates).
//!   - `manufacturing_key`: Stage 1 + Stage 2 + chirality bit (**chirality-sensitive**, derived
//!     from `det(upper_3x3(transform)) < 0.0`, so Left/Right CNC setups, toolpaths, and bend
//!     programs never collide).

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::types::{BrepEdge, BrepFace, BrepTopology, MaterialSide, SolidRecord, SurfaceType, Vec3};

/// Number of Weisfeiler-Lehman neighborhood aggregation rounds over B-rep face adjacency.
const WL_ROUNDS: u8 = 3;

/// Significant digits used for Stage 1 scalar quantization (volume, area, extents, moments).
const STAGE1_SIG_DIGITS: u32 = 5;

/// Significant digits used for Stage 2 face feature quantization (area, radius, distance).
const STAGE2_SIG_DIGITS: u32 = 4;

/// Histogram of B-rep face surface types bucketed into the 6 canonical geometric classes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct SurfaceTypeHistogram {
    pub plane: u32,
    pub cylinder: u32,
    pub cone: u32,
    pub sphere: u32,
    pub torus: u32,
    /// BSpline, Bezier, SurfaceOfRevolution, SurfaceOfExtrusion, Offset, Other.
    pub freeform_or_other: u32,
}

impl SurfaceTypeHistogram {
    /// Build a surface-type histogram from a [`BrepTopology`].
    pub fn from_topology(topology: &BrepTopology) -> Self {
        let mut hist = Self::default();
        for face in &topology.faces {
            match face.surface_type {
                SurfaceType::Plane => hist.plane = hist.plane.saturating_add(1),
                SurfaceType::Cylinder => hist.cylinder = hist.cylinder.saturating_add(1),
                SurfaceType::Cone => hist.cone = hist.cone.saturating_add(1),
                SurfaceType::Sphere => hist.sphere = hist.sphere.saturating_add(1),
                SurfaceType::Torus => hist.torus = hist.torus.saturating_add(1),
                SurfaceType::Bezier
                | SurfaceType::BSpline
                | SurfaceType::SurfaceOfRevolution
                | SurfaceType::SurfaceOfExtrusion
                | SurfaceType::Offset
                | SurfaceType::Other => {
                    hist.freeform_or_other = hist.freeform_or_other.saturating_add(1);
                }
            }
        }
        hist
    }
}

/// Two-stage manufacturing-grade solid fingerprint.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SolidFingerprint {
    /// Stage 1 rigid-invariant coarse bucket key (SHA-256 hex).
    pub bucket_key: String,
    /// Stage 1 + Stage 2 mirror-invariant key for pricing & cycle-time reuse (SHA-256 hex).
    pub pricing_key: String,
    /// Stage 1 + Stage 2 + handedness chirality-sensitive key for CNC/bend/CAM reuse (SHA-256 hex).
    pub manufacturing_key: String,
    /// Stage 2 Weisfeiler-Lehman B-rep topology hash (present when `BrepTopology` was supplied).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wl_topology_hash: Option<String>,
    /// True when `det(upper_3x3(transform)) < 0.0` (mirrored / reflected instance).
    pub is_mirrored: bool,
    /// Deterministic scheduling score for Longest-Job-First (LJF) execution.
    pub complexity_score: u64,
    /// Fast geometric & name heuristic flagging standard hardware/fasteners for short-circuiting.
    pub fastener_candidate: bool,
    /// Surface-type counts extracted from `BrepTopology`, when available.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub surface_histogram: Option<SurfaceTypeHistogram>,
}

/// Canonical group of geometrically equivalent solid instances.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DedupGroup {
    /// Canonical key (`pricing_key` or `manufacturing_key`).
    pub key: String,
    /// Representative `node_id` (first occurrence in input order).
    pub representative_node_id: String,
    /// All member `node_id`s in input order (including the representative).
    pub member_node_ids: Vec<String>,
    /// Maximum complexity score among members (for LJF scheduling).
    pub complexity_score: u64,
    /// Whether the canonical solid is flagged as a fastener candidate.
    pub fastener_candidate: bool,
}

/// Aggregate deduplication statistics for an assembly.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DedupStats {
    pub total_instances: usize,
    pub unique_bucket_keys: usize,
    pub unique_pricing_keys: usize,
    pub unique_manufacturing_keys: usize,
    /// Fraction of instances eliminated by pricing deduplication (`0.0` when empty).
    pub pricing_dedup_ratio: f64,
    /// Fraction of instances eliminated by manufacturing deduplication (`0.0` when empty).
    pub manufacturing_dedup_ratio: f64,
    pub mirrored_instances: usize,
    pub fastener_candidates: usize,
}

/// Full assembly deduplication result across both pricing (mirror-invariant) and
/// manufacturing (chirality-sensitive) equivalence classes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssemblyDeduplication {
    /// Computed fingerprint for each input solid, keyed by `node_id`.
    pub fingerprints: HashMap<String, SolidFingerprint>,
    /// Canonical pricing groups (mirror-invariant: Left/Right mirror pairs share one group).
    pub pricing_groups: Vec<DedupGroup>,
    /// Canonical manufacturing groups (chirality-sensitive: Left/Right are kept separate).
    pub manufacturing_groups: Vec<DedupGroup>,
    /// Map from every instance `node_id` to its canonical pricing representative `node_id`.
    pub instance_to_pricing_rep: HashMap<String, String>,
    /// Map from every instance `node_id` to its canonical manufacturing representative `node_id`.
    pub instance_to_manufacturing_rep: HashMap<String, String>,
    /// Aggregate deduplication metrics.
    pub stats: DedupStats,
}

impl AssemblyDeduplication {
    /// Return pricing groups ordered descending by `complexity_score` (Longest-Job-First),
    /// tie-broken deterministically by `representative_node_id`.
    pub fn pricing_groups_ljf(&self) -> Vec<&DedupGroup> {
        let mut out: Vec<&DedupGroup> = self.pricing_groups.iter().collect();
        out.sort_by(|a, b| {
            b.complexity_score
                .cmp(&a.complexity_score)
                .then_with(|| a.representative_node_id.cmp(&b.representative_node_id))
        });
        out
    }

    /// Return manufacturing groups ordered descending by `complexity_score` (Longest-Job-First),
    /// tie-broken deterministically by `representative_node_id`.
    pub fn manufacturing_groups_ljf(&self) -> Vec<&DedupGroup> {
        let mut out: Vec<&DedupGroup> = self.manufacturing_groups.iter().collect();
        out.sort_by(|a, b| {
            b.complexity_score
                .cmp(&a.complexity_score)
                .then_with(|| a.representative_node_id.cmp(&b.representative_node_id))
        });
        out
    }
}

/// Compute lowercase hex SHA-256 digest of an arbitrary byte slice.
pub fn sha256_hex(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    bytes_to_hex(&digest)
}

/// Determinant of the upper-left 3x3 linear block of a row-major 4x4 homogeneous transform.
pub fn upper_3x3_determinant(transform: &[[f64; 4]; 4]) -> f64 {
    let a = transform[0][0];
    let b = transform[0][1];
    let c = transform[0][2];
    let d = transform[1][0];
    let e = transform[1][1];
    let f = transform[1][2];
    let g = transform[2][0];
    let h = transform[2][1];
    let i = transform[2][2];
    a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
}

/// Returns `true` when the transform is orientation-reversing (reflection / mirror).
pub fn is_mirrored_transform(transform: &[[f64; 4]; 4]) -> bool {
    let det = upper_3x3_determinant(transform);
    det.is_finite() && det < -1e-9
}

/// Compute a deterministic scheduling complexity score for Longest-Job-First (LJF) ordering.
pub fn compute_complexity_score(
    solid: &SolidRecord,
    histogram: Option<&SurfaceTypeHistogram>,
) -> u64 {
    let base = (solid.face_count as u64).saturating_add(solid.edge_count as u64);
    let Some(hist) = histogram else {
        return base;
    };
    let weighted_curved = (hist.cylinder as u64)
        .saturating_mul(2)
        .saturating_add((hist.cone as u64).saturating_mul(3))
        .saturating_add((hist.sphere as u64).saturating_mul(5))
        .saturating_add((hist.torus as u64).saturating_mul(6))
        .saturating_add((hist.freeform_or_other as u64).saturating_mul(12));
    base.saturating_add(weighted_curved)
}

/// Fast geometric + name heuristic identifying standard hardware/fasteners
/// (bolts, screws, nuts, washers, dowel pins, circlips, studs) for short-circuiting.
pub fn is_fastener_candidate(
    solid: &SolidRecord,
    histogram: Option<&SurfaceTypeHistogram>,
) -> bool {
    let extents = canonical_sorted_extents(solid);
    let max_extent = extents[2];
    let volume = solid.volume_mm3.abs();

    // Very large parts are never standard off-the-shelf fasteners.
    if !max_extent.is_finite() || max_extent > 250.0 {
        return false;
    }

    let name_signal = classify_name_as_fastener(&solid.name, max_extent);
    if matches!(name_signal, NameFastenerSignal::ExplicitFastener) {
        return true;
    }
    if matches!(name_signal, NameFastenerSignal::ExplicitMachinedPart) {
        return false;
    }

    // Pure geometric fallback for unnamed/generic STEP parts (e.g. "Solid1", "Part1"):
    // Compact envelope (<= 60 mm max extent, <= 15,000 mm^3 volume, positive volume).
    if max_extent <= 0.0 || max_extent > 60.0 || volume <= 0.0 || volume > 15_000.0 {
        return false;
    }

    let Some(hist) = histogram else {
        return false;
    };
    if hist.freeform_or_other > 0 {
        return false;
    }

    // Washer / dowel pin / cylindrical bushing: small face count, cylindrical + planar only,
    // two transverse extents nearly equal (circular symmetry).
    let two_equal_transverse =
        nearly_equal_ratio(extents[0], extents[1], 0.05) || nearly_equal_ratio(extents[1], extents[2], 0.05);
    if (3..=8).contains(&solid.face_count)
        && hist.cylinder >= 1
        && hist.plane >= 2
        && two_equal_transverse
    {
        return true;
    }

    // Hex nut / hex bolt / socket-head cap screw: compact with >= 6 planar faces (hex flats
    // + end faces) and >= 1 cylindrical face (shank or bore), hexagonal aspect ratio (<= 1.16).
    let hex_transverse =
        nearly_equal_ratio(extents[0], extents[1], 0.17) || nearly_equal_ratio(extents[1], extents[2], 0.17);
    if (8..=45).contains(&solid.face_count)
        && hist.plane >= 6
        && hist.cylinder >= 1
        && hex_transverse
    {
        return true;
    }

    false
}

/// Compute the full two-stage [`SolidFingerprint`] for a single solid record and optional B-rep topology.
pub fn fingerprint_solid(
    solid: &SolidRecord,
    topology: Option<&BrepTopology>,
) -> SolidFingerprint {
    let histogram = topology.map(SurfaceTypeHistogram::from_topology);
    let is_mirrored = is_mirrored_transform(&solid.transform);

    // Stage 1: Rigid-invariant coarse bucket key.
    let bucket_key = compute_stage1_bucket_key(solid, histogram.as_ref());

    // Stage 2: Weisfeiler-Lehman B-rep face-adjacency refinement (when topology is provided).
    let wl_topology_hash = topology.map(|topo| compute_stage2_wl_hash(solid, topo));

    // Mirror-invariant pricing key (Stage 1 + Stage 2).
    let mut pricing_hasher = Sha256::new();
    pricing_hasher.update(b"d2o:fp:pricing:v1");
    pricing_hasher.update(bucket_key.as_bytes());
    match &wl_topology_hash {
        Some(wl) => {
            pricing_hasher.update([1u8]);
            pricing_hasher.update(wl.as_bytes());
        }
        None => {
            pricing_hasher.update([0u8]);
        }
    }
    let pricing_key = bytes_to_hex(&pricing_hasher.finalize());

    // Chirality-sensitive manufacturing key (Stage 1 + Stage 2 + handedness bit).
    let mut mfg_hasher = Sha256::new();
    mfg_hasher.update(b"d2o:fp:mfg:v1");
    mfg_hasher.update(pricing_key.as_bytes());
    mfg_hasher.update([u8::from(is_mirrored)]);
    let manufacturing_key = bytes_to_hex(&mfg_hasher.finalize());

    let complexity_score = compute_complexity_score(solid, histogram.as_ref());
    let fastener_candidate = is_fastener_candidate(solid, histogram.as_ref());

    SolidFingerprint {
        bucket_key,
        pricing_key,
        manufacturing_key,
        wl_topology_hash,
        is_mirrored,
        complexity_score,
        fastener_candidate,
        surface_histogram: histogram,
    }
}

/// Fingerprint and deduplicate all solids in an assembly into mirror-invariant pricing groups
/// and chirality-sensitive manufacturing groups.
pub fn deduplicate_solids(
    solids: &[SolidRecord],
    topologies: Option<&HashMap<String, BrepTopology>>,
) -> AssemblyDeduplication {
    let mut fingerprints = HashMap::with_capacity(solids.len());
    let mut bucket_keys = HashSet::new();
    let mut pricing_group_indices: HashMap<String, usize> = HashMap::new();
    let mut mfg_group_indices: HashMap<String, usize> = HashMap::new();
    let mut pricing_groups: Vec<DedupGroup> = Vec::new();
    let mut manufacturing_groups: Vec<DedupGroup> = Vec::new();
    let mut instance_to_pricing_rep = HashMap::with_capacity(solids.len());
    let mut instance_to_manufacturing_rep = HashMap::with_capacity(solids.len());
    let mut mirrored_instances = 0usize;
    let mut fastener_candidates = 0usize;

    for solid in solids {
        let topo = topologies.and_then(|map| map.get(&solid.node_id));
        let fp = fingerprint_solid(solid, topo);

        bucket_keys.insert(fp.bucket_key.clone());
        if fp.is_mirrored {
            mirrored_instances += 1;
        }
        if fp.fastener_candidate {
            fastener_candidates += 1;
        }

        // Pricing group (mirror-invariant)
        if let Some(&idx) = pricing_group_indices.get(&fp.pricing_key) {
            let group = &mut pricing_groups[idx];
            group.member_node_ids.push(solid.node_id.clone());
            group.complexity_score = group.complexity_score.max(fp.complexity_score);
            instance_to_pricing_rep.insert(
                solid.node_id.clone(),
                group.representative_node_id.clone(),
            );
        } else {
            let idx = pricing_groups.len();
            pricing_group_indices.insert(fp.pricing_key.clone(), idx);
            instance_to_pricing_rep.insert(solid.node_id.clone(), solid.node_id.clone());
            pricing_groups.push(DedupGroup {
                key: fp.pricing_key.clone(),
                representative_node_id: solid.node_id.clone(),
                member_node_ids: vec![solid.node_id.clone()],
                complexity_score: fp.complexity_score,
                fastener_candidate: fp.fastener_candidate,
            });
        }

        // Manufacturing group (chirality-sensitive)
        if let Some(&idx) = mfg_group_indices.get(&fp.manufacturing_key) {
            let group = &mut manufacturing_groups[idx];
            group.member_node_ids.push(solid.node_id.clone());
            group.complexity_score = group.complexity_score.max(fp.complexity_score);
            instance_to_manufacturing_rep.insert(
                solid.node_id.clone(),
                group.representative_node_id.clone(),
            );
        } else {
            let idx = manufacturing_groups.len();
            mfg_group_indices.insert(fp.manufacturing_key.clone(), idx);
            instance_to_manufacturing_rep.insert(solid.node_id.clone(), solid.node_id.clone());
            manufacturing_groups.push(DedupGroup {
                key: fp.manufacturing_key.clone(),
                representative_node_id: solid.node_id.clone(),
                member_node_ids: vec![solid.node_id.clone()],
                complexity_score: fp.complexity_score,
                fastener_candidate: fp.fastener_candidate,
            });
        }

        fingerprints.insert(solid.node_id.clone(), fp);
    }

    let total_instances = solids.len();
    let unique_pricing_keys = pricing_groups.len();
    let unique_manufacturing_keys = manufacturing_groups.len();

    let pricing_dedup_ratio = if total_instances == 0 {
        0.0
    } else {
        1.0 - (unique_pricing_keys as f64 / total_instances as f64)
    };
    let manufacturing_dedup_ratio = if total_instances == 0 {
        0.0
    } else {
        1.0 - (unique_manufacturing_keys as f64 / total_instances as f64)
    };

    AssemblyDeduplication {
        fingerprints,
        pricing_groups,
        manufacturing_groups,
        instance_to_pricing_rep,
        instance_to_manufacturing_rep,
        stats: DedupStats {
            total_instances,
            unique_bucket_keys: bucket_keys.len(),
            unique_pricing_keys,
            unique_manufacturing_keys,
            pricing_dedup_ratio,
            manufacturing_dedup_ratio,
            mirrored_instances,
            fastener_candidates,
        },
    }
}

// ---------------------------------------------------------------------------
// Stage 1: Rigid-invariant coarse bucket key
// ---------------------------------------------------------------------------

fn compute_stage1_bucket_key(
    solid: &SolidRecord,
    histogram: Option<&SurfaceTypeHistogram>,
) -> String {
    let mut hasher = Sha256::new();
    hasher.update(b"d2o:fp:stage1:v1");
    hasher.update((solid.solid_count as u64).to_le_bytes());
    hasher.update((solid.face_count as u64).to_le_bytes());
    hasher.update((solid.edge_count as u64).to_le_bytes());
    hasher.update((solid.vertex_count as u64).to_le_bytes());

    match histogram {
        Some(h) => {
            hasher.update([1u8]);
            hasher.update(h.plane.to_le_bytes());
            hasher.update(h.cylinder.to_le_bytes());
            hasher.update(h.cone.to_le_bytes());
            hasher.update(h.sphere.to_le_bytes());
            hasher.update(h.torus.to_le_bytes());
            hasher.update(h.freeform_or_other.to_le_bytes());
        }
        None => {
            hasher.update([0u8]);
        }
    }

    hash_quantized(&mut hasher, solid.volume_mm3.abs(), STAGE1_SIG_DIGITS, 1e-6);
    hash_quantized(
        &mut hasher,
        solid.surface_area_mm2.abs(),
        STAGE1_SIG_DIGITS,
        1e-6,
    );

    let sorted_extents = canonical_sorted_extents(solid);
    for ext in sorted_extents {
        hash_quantized(&mut hasher, ext, STAGE1_SIG_DIGITS, 1e-4);
    }

    match solid.principal_moments {
        Some(mut moments) => {
            hasher.update([1u8]);
            for m in &mut moments {
                *m = if m.is_finite() { m.abs() } else { 0.0 };
            }
            moments.sort_by(f64::total_cmp);
            for m in moments {
                hash_quantized(&mut hasher, m, STAGE1_SIG_DIGITS, 1e-6);
            }
        }
        None => {
            hasher.update([0u8]);
        }
    }

    bytes_to_hex(&hasher.finalize())
}

fn canonical_sorted_extents(solid: &SolidRecord) -> [f64; 3] {
    let raw = solid
        .stock_frame
        .as_ref()
        .map(|sf| sf.finished_bounds_mm.extents())
        .filter(|ext| ext.iter().all(|v| v.is_finite()) && ext.iter().any(|&v| v > 0.0))
        .unwrap_or_else(|| solid.bounding_box_mm.extents());
    let mut sorted = [
        if raw[0].is_finite() { raw[0].abs() } else { 0.0 },
        if raw[1].is_finite() { raw[1].abs() } else { 0.0 },
        if raw[2].is_finite() { raw[2].abs() } else { 0.0 },
    ];
    sorted.sort_by(f64::total_cmp);
    sorted
}

// ---------------------------------------------------------------------------
// Stage 2: Weisfeiler-Lehman B-rep face-adjacency refinement
// ---------------------------------------------------------------------------

fn compute_stage2_wl_hash(solid: &SolidRecord, topology: &BrepTopology) -> String {
    let n = topology.faces.len();
    if n == 0 {
        return sha256_hex(b"d2o:wl:empty:v1");
    }

    let edge_by_id: HashMap<u32, &BrepEdge> = topology.edges.iter().map(|e| (e.id, e)).collect();
    let face_idx_by_id: HashMap<u32, usize> = topology
        .faces
        .iter()
        .enumerate()
        .map(|(idx, f)| (f.id, idx))
        .collect();

    let com = solid.center_of_mass_mm;

    // Pre-build deduplicated neighbor index lists for each face.
    let mut neighbors: Vec<Vec<usize>> = Vec::with_capacity(n);
    for (idx, face) in topology.faces.iter().enumerate() {
        let mut adj: Vec<usize> = face
            .adjacent_face_ids
            .iter()
            .filter_map(|adj_id| face_idx_by_id.get(adj_id).copied())
            .filter(|&adj_idx| adj_idx != idx)
            .collect();
        adj.sort_unstable();
        adj.dedup();
        neighbors.push(adj);
    }

    // Round 0: rigid- & mirror-invariant intrinsic face labels.
    let mut labels: Vec<[u8; 32]> = Vec::with_capacity(n);
    for (idx, face) in topology.faces.iter().enumerate() {
        let degree = neighbors[idx].len() as u32;
        labels.push(initial_face_label(face, degree, com, &edge_by_id));
    }

    // Rounds 1..=WL_ROUNDS: neighborhood multiset aggregation.
    let mut next_labels: Vec<[u8; 32]> = vec![[0u8; 32]; n];
    let mut neighbor_hashes: Vec<[u8; 32]> = Vec::new();
    for round in 1..=WL_ROUNDS {
        for idx in 0..n {
            neighbor_hashes.clear();
            for &nbr in &neighbors[idx] {
                neighbor_hashes.push(labels[nbr]);
            }
            neighbor_hashes.sort_unstable();

            let mut hasher = Sha256::new();
            hasher.update(b"d2o:wl:round:v1");
            hasher.update([round]);
            hasher.update(labels[idx]);
            hasher.update((neighbor_hashes.len() as u32).to_le_bytes());
            for nh in &neighbor_hashes {
                hasher.update(nh);
            }
            next_labels[idx].copy_from_slice(&hasher.finalize());
        }
        std::mem::swap(&mut labels, &mut next_labels);
    }

    // Canonical multiset fold of all final face labels.
    labels.sort_unstable();
    let mut final_hasher = Sha256::new();
    final_hasher.update(b"d2o:wl:final:v1");
    final_hasher.update((n as u64).to_le_bytes());
    for label in &labels {
        final_hasher.update(label);
    }
    bytes_to_hex(&final_hasher.finalize())
}

fn initial_face_label(
    face: &BrepFace,
    degree: u32,
    com: Vec3,
    edge_by_id: &HashMap<u32, &BrepEdge>,
) -> [u8; 32] {
    let mut hasher = Sha256::new();
    hasher.update(b"d2o:wl:init:v1");
    hasher.update([surface_type_code(face.surface_type)]);
    hasher.update([material_side_code(face.material_side)]);
    hash_quantized(&mut hasher, face.area_mm2.abs(), STAGE2_SIG_DIGITS, 1e-6);

    // Rigid- & mirror-invariant radius or characteristic extent:
    // 1) Analytic radius (Cylinder/Cone/Sphere/Torus)
    // 2) Exact incident edge perimeter (100% invariant under arbitrary 3D rotation & reflection)
    // 3) Fallback: face bounding-box diagonal (for synthetic topologies without edges)
    if let Some(r) = face.radius_mm.filter(|v| v.is_finite() && *v > 0.0) {
        hasher.update([1u8]);
        hash_quantized(&mut hasher, r, STAGE2_SIG_DIGITS, 1e-5);
    } else if let Some(perimeter) = face_edge_perimeter(face, edge_by_id) {
        hasher.update([2u8]);
        hash_quantized(&mut hasher, perimeter, STAGE2_SIG_DIGITS, 1e-5);
    } else {
        hasher.update([3u8]);
        hash_quantized(
            &mut hasher,
            face.bounding_box_mm.diagonal(),
            STAGE2_SIG_DIGITS,
            1e-5,
        );
    }

    match face.minor_radius_mm.filter(|v| v.is_finite() && *v > 0.0) {
        Some(mr) => {
            hasher.update([1u8]);
            hash_quantized(&mut hasher, mr, STAGE2_SIG_DIGITS, 1e-5);
        }
        None => hasher.update([0u8]),
    }

    match face.semi_angle_rad.filter(|v| v.is_finite()) {
        Some(ang) => {
            hasher.update([1u8]);
            hash_quantized(&mut hasher, ang.abs(), STAGE2_SIG_DIGITS, 1e-5);
        }
        None => hasher.update([0u8]),
    }

    // Rigid- & mirror-invariant distance from face centroid to solid center of mass.
    let centroid = face_invariant_centroid(face, edge_by_id);
    let dist_to_com = euclidean_distance(centroid, com);
    hash_quantized(&mut hasher, dist_to_com, STAGE2_SIG_DIGITS, 1e-4);

    hasher.update(degree.to_le_bytes());
    hasher.update((face.wire_count as u32).to_le_bytes());

    let digest = hasher.finalize();
    let mut out = [0u8; 32];
    out.copy_from_slice(&digest);
    out
}

fn face_edge_perimeter(face: &BrepFace, edge_by_id: &HashMap<u32, &BrepEdge>) -> Option<f64> {
    if face.edge_ids.is_empty() || edge_by_id.is_empty() {
        return None;
    }
    let mut total = 0.0;
    let mut count = 0usize;
    for eid in &face.edge_ids {
        if let Some(edge) = edge_by_id.get(eid) {
            if edge.length_mm.is_finite() && edge.length_mm > 0.0 {
                total += edge.length_mm;
                count += 1;
            }
        }
    }
    (count > 0 && total > 1e-6).then_some(total)
}

/// Compute a face representative point that transforms rigidly under any 3D rotation or mirror:
/// 1. Length-weighted average of incident edge midpoints (independent of UV parameterization).
/// 2. Average of UV surface sample points (rigidly transformed with the B-rep surface).
/// 3. Fallback: face bounding-box center (for synthetic topologies without edges or UV samples).
fn face_invariant_centroid(face: &BrepFace, edge_by_id: &HashMap<u32, &BrepEdge>) -> Vec3 {
    if !face.edge_ids.is_empty() && !edge_by_id.is_empty() {
        let mut weighted = [0.0; 3];
        let mut total_len = 0.0;
        for eid in &face.edge_ids {
            if let Some(edge) = edge_by_id.get(eid) {
                if edge.length_mm.is_finite()
                    && edge.length_mm > 0.0
                    && edge.mid_point.iter().all(|v| v.is_finite())
                {
                    weighted[0] += edge.mid_point[0] * edge.length_mm;
                    weighted[1] += edge.mid_point[1] * edge.length_mm;
                    weighted[2] += edge.mid_point[2] * edge.length_mm;
                    total_len += edge.length_mm;
                }
            }
        }
        if total_len > 1e-9 {
            return [
                weighted[0] / total_len,
                weighted[1] / total_len,
                weighted[2] / total_len,
            ];
        }
    }

    if !face.uv_samples.is_empty() {
        let mut sum = [0.0; 3];
        let mut count = 0usize;
        for sample in &face.uv_samples {
            if sample.point.iter().all(|v| v.is_finite()) {
                sum[0] += sample.point[0];
                sum[1] += sample.point[1];
                sum[2] += sample.point[2];
                count += 1;
            }
        }
        if count > 0 {
            let inv = 1.0 / count as f64;
            return [sum[0] * inv, sum[1] * inv, sum[2] * inv];
        }
    }

    face.bounding_box_mm.center()
}

fn euclidean_distance(a: Vec3, b: Vec3) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

// ---------------------------------------------------------------------------
// Quantization, hashing & fastener helpers
// ---------------------------------------------------------------------------

/// Scale-aware significant-digit quantizer returning `(base10_exponent, signed_mantissa)`.
///
/// Immune to floating-point jitter across arbitrary magnitudes (from `0.05 mm` fillets to
/// `1e12 mm^5` inertia moments) while preserving relative precision.
fn quantize_significant(value: f64, sig_digits: u32, zero_floor: f64) -> (i32, i64) {
    if !value.is_finite() || value.abs() < zero_floor {
        return (0, 0);
    }
    let sign = if value < 0.0 { -1i64 } else { 1i64 };
    let abs_v = value.abs();
    let mut exp = abs_v.log10().floor() as i32;
    let power = 10_f64.powi(sig_digits as i32 - 1 - exp);
    let mut mantissa = (abs_v * power).round() as i64;
    let upper = 10_i64.pow(sig_digits);
    if mantissa >= upper {
        mantissa /= 10;
        exp += 1;
    }
    (exp, sign * mantissa)
}

fn hash_quantized(hasher: &mut Sha256, value: f64, sig_digits: u32, zero_floor: f64) {
    let (exp, mantissa) = quantize_significant(value, sig_digits, zero_floor);
    hasher.update(exp.to_le_bytes());
    hasher.update(mantissa.to_le_bytes());
}

fn surface_type_code(st: SurfaceType) -> u8 {
    match st {
        SurfaceType::Plane => 1,
        SurfaceType::Cylinder => 2,
        SurfaceType::Cone => 3,
        SurfaceType::Sphere => 4,
        SurfaceType::Torus => 5,
        SurfaceType::Bezier => 6,
        SurfaceType::BSpline => 7,
        SurfaceType::SurfaceOfRevolution => 8,
        SurfaceType::SurfaceOfExtrusion => 9,
        SurfaceType::Offset => 10,
        SurfaceType::Other => 11,
    }
}

fn material_side_code(ms: MaterialSide) -> u8 {
    match ms {
        MaterialSide::External => 1,
        MaterialSide::Internal => 2,
        MaterialSide::Unverified => 3,
    }
}

fn bytes_to_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

fn nearly_equal_ratio(a: f64, b: f64, rel_tol: f64) -> bool {
    let hi = a.max(b);
    if hi <= 1e-6 {
        return false;
    }
    (a - b).abs() / hi <= rel_tol
}

enum NameFastenerSignal {
    ExplicitFastener,
    ExplicitMachinedPart,
    Neutral,
}

fn classify_name_as_fastener(name: &str, max_extent_mm: f64) -> NameFastenerSignal {
    let lower = name.to_ascii_lowercase();
    let tokens: Vec<&str> = lower
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|t| !t.is_empty())
        .collect();
    if tokens.is_empty() {
        return NameFastenerSignal::Neutral;
    }

    const MACHINED_EXCLUSIONS: &[&str] = &[
        "plate", "bracket", "housing", "frame", "block", "jaw", "fixture", "manifold", "mount",
        "cover", "chassis", "base", "flange", "body", "enclosure", "panel", "arm", "lever",
    ];
    let has_machined_word = tokens.iter().any(|t| MACHINED_EXCLUSIONS.contains(t));

    // Standard hardware codes (e.g. DIN912, ISO4762, SHCS, M6x20).
    let has_standard_code = tokens.iter().any(|&t| {
        matches!(
            t,
            "shcs"
                | "bhcs"
                | "fhcs"
                | "fhms"
                | "din912"
                | "din933"
                | "din934"
                | "din125"
                | "din7991"
                | "din985"
                | "iso4762"
                | "iso4014"
                | "iso4017"
                | "iso4032"
                | "iso7089"
                | "iso7380"
                | "iso10642"
        ) || is_metric_thread_size_token(t)
    }) || has_standard_pair(&tokens);

    if has_standard_code && !has_machined_word {
        return NameFastenerSignal::ExplicitFastener;
    }

    const FASTENER_WORDS: &[&str] = &[
        "bolt",
        "screw",
        "nut",
        "hexnut",
        "locknut",
        "nyloc",
        "washer",
        "circlip",
        "snapring",
        "dowel",
        "rollpin",
        "springpin",
        "cotter",
        "rivet",
        "stud",
        "grub",
        "setscrew",
        "fastener",
        "hexbolt",
        "capscrew",
    ];
    let has_fastener_word = tokens.iter().any(|t| FASTENER_WORDS.contains(t));
    if has_fastener_word && !has_machined_word {
        return NameFastenerSignal::ExplicitFastener;
    }

    if tokens.contains(&"pin") && !has_machined_word && max_extent_mm <= 80.0 {
        return NameFastenerSignal::ExplicitFastener;
    }

    if has_machined_word {
        return NameFastenerSignal::ExplicitMachinedPart;
    }

    NameFastenerSignal::Neutral
}

fn has_standard_pair(tokens: &[&str]) -> bool {
    for pair in tokens.windows(2) {
        let is_din_fastener = pair[0] == "din"
            && matches!(pair[1], "912" | "933" | "934" | "125" | "7991" | "985" | "916" | "7984");
        let is_iso_fastener = pair[0] == "iso"
            && matches!(
                pair[1],
                "4762" | "4014" | "4017" | "4032" | "7089" | "7380" | "10642" | "2338" | "8734"
            );
        if is_din_fastener || is_iso_fastener {
            return true;
        }
    }
    false
}

/// Recognizes metric fastener tokens like `"m3x10"`, `"m6x20"`, `"m10x35"`.
fn is_metric_thread_size_token(token: &str) -> bool {
    let Some(rest) = token.strip_prefix('m') else {
        return false;
    };
    let Some((dia, len)) = rest.split_once('x') else {
        return false;
    };
    let Ok(dia_num) = dia.parse::<u32>() else {
        return false;
    };
    let Ok(len_num) = len.parse::<u32>() else {
        return false;
    };
    (1..=36).contains(&dia_num) && (2..=250).contains(&len_num)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{
        BoundingBox, CurveType, EdgeConvexity, FaceOrientation, MeshKind, StockFrame, UvSample,
    };

    const IDENTITY: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];

    fn apply_mat4_point(m: &[[f64; 4]; 4], p: Vec3) -> Vec3 {
        [
            m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
            m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
            m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
        ]
    }

    fn rotation_z_and_translate(angle_rad: f64, tx: f64, ty: f64, tz: f64) -> [[f64; 4]; 4] {
        let c = angle_rad.cos();
        let s = angle_rad.sin();
        [
            [c, -s, 0.0, tx],
            [s, c, 0.0, ty],
            [0.0, 0.0, 1.0, tz],
            [0.0, 0.0, 0.0, 1.0],
        ]
    }

    fn mirror_x_and_translate(tx: f64, ty: f64, tz: f64) -> [[f64; 4]; 4] {
        [
            [-1.0, 0.0, 0.0, tx],
            [0.0, 1.0, 0.0, ty],
            [0.0, 0.0, 1.0, tz],
            [0.0, 0.0, 0.0, 1.0],
        ]
    }

    fn make_face(
        id: u32,
        surface_type: SurfaceType,
        area_mm2: f64,
        radius_mm: Option<f64>,
        center: Vec3,
        half_ext: Vec3,
        adjacent_face_ids: Vec<u32>,
        edge_ids: Vec<u32>,
    ) -> BrepFace {
        let min = [
            center[0] - half_ext[0],
            center[1] - half_ext[1],
            center[2] - half_ext[2],
        ];
        let max = [
            center[0] + half_ext[0],
            center[1] + half_ext[1],
            center[2] + half_ext[2],
        ];
        BrepFace {
            id,
            surface_type,
            orientation: FaceOrientation::Forward,
            area_mm2,
            bounding_box_mm: BoundingBox::new(min, max),
            origin: Some(center),
            axis: Some([0.0, 0.0, 1.0]),
            x_dir: None,
            y_dir: None,
            outward_normal: Some([0.0, 0.0, 1.0]),
            radius_mm,
            minor_radius_mm: None,
            semi_angle_rad: None,
            u_bounds: [0.0, 1.0],
            v_bounds: [0.0, 1.0],
            angular_span_deg: radius_mm.map(|_| 360.0),
            material_side: if radius_mm.is_some() {
                MaterialSide::Internal
            } else {
                MaterialSide::Unverified
            },
            min_curvature: None,
            max_curvature: None,
            min_concave_radius_mm: None,
            uv_samples: vec![UvSample {
                u: 0.5,
                v: 0.5,
                point: center,
                normal: [0.0, 0.0, 1.0],
                min_curvature: 0.0,
                max_curvature: 0.0,
            }],
            adjacent_face_ids,
            edge_ids,
            wire_count: 1,
        }
    }

    fn make_edge(id: u32, length_mm: f64, mid_point: Vec3, adjacent_face_ids: Vec<u32>) -> BrepEdge {
        BrepEdge {
            id,
            curve_type: CurveType::Line,
            length_mm,
            start_point: mid_point,
            end_point: mid_point,
            mid_point,
            closed: false,
            degenerated: false,
            radius_mm: None,
            center: None,
            axis: None,
            convexity: EdgeConvexity::Convex,
            dihedral_angle_deg: Some(90.0),
            adjacent_face_ids,
            sample_points: vec![],
        }
    }

    /// Build a synthetic machined bracket (100x50x10 plate with a cylindrical hole at `hole_x`).
    fn build_bracket_fixture(
        node_id: &str,
        name: &str,
        transform: [[f64; 4]; 4],
        hole_x_local: f64,
        fillet_on_face_2: bool,
    ) -> (SolidRecord, BrepTopology) {
        let local_com = [0.0, 0.0, 0.0];
        let world_com = apply_mat4_point(&transform, local_com);

        // 6 box faces + 1 cylindrical bore + 1 fillet face (attached either to face 2 or face 3).
        let f0_c = apply_mat4_point(&transform, [0.0, 0.0, 5.0]);
        let f1_c = apply_mat4_point(&transform, [0.0, 0.0, -5.0]);
        let f2_c = apply_mat4_point(&transform, [50.0, 0.0, 0.0]);
        let f3_c = apply_mat4_point(&transform, [-50.0, 0.0, 0.0]);
        let f4_c = apply_mat4_point(&transform, [0.0, 25.0, 0.0]);
        let f5_c = apply_mat4_point(&transform, [0.0, -25.0, 0.0]);
        let hole_c = apply_mat4_point(&transform, [hole_x_local, 5.0, 0.0]);
        let fillet_local = if fillet_on_face_2 {
            [48.0, 0.0, 3.0]
        } else {
            [-48.0, 0.0, 3.0]
        };
        let fillet_c = apply_mat4_point(&transform, fillet_local);

        let f2_adj = if fillet_on_face_2 {
            vec![0, 1, 4, 5, 7]
        } else {
            vec![0, 1, 4, 5]
        };
        let f3_adj = if fillet_on_face_2 {
            vec![0, 1, 4, 5]
        } else {
            vec![0, 1, 4, 5, 7]
        };
        let fillet_adj = if fillet_on_face_2 {
            vec![0, 2]
        } else {
            vec![0, 3]
        };

        let faces = vec![
            make_face(0, SurfaceType::Plane, 4921.46, None, f0_c, [50.0, 25.0, 0.0], vec![2, 3, 4, 5, 6, 7], vec![0]),
            make_face(1, SurfaceType::Plane, 4921.46, None, f1_c, [50.0, 25.0, 0.0], vec![2, 3, 4, 5, 6], vec![1]),
            make_face(2, SurfaceType::Plane, 500.0, None, f2_c, [0.0, 25.0, 5.0], f2_adj, vec![2]),
            make_face(3, SurfaceType::Plane, 500.0, None, f3_c, [0.0, 25.0, 5.0], f3_adj, vec![3]),
            make_face(4, SurfaceType::Plane, 1000.0, None, f4_c, [50.0, 0.0, 5.0], vec![0, 1, 2, 3], vec![4]),
            make_face(5, SurfaceType::Plane, 1000.0, None, f5_c, [50.0, 0.0, 5.0], vec![0, 1, 2, 3], vec![5]),
            make_face(6, SurfaceType::Cylinder, 314.159, Some(5.0), hole_c, [5.0, 5.0, 5.0], vec![0, 1], vec![6]),
            make_face(7, SurfaceType::Cylinder, 157.08, Some(2.0), fillet_c, [2.0, 25.0, 2.0], fillet_adj, vec![7]),
        ];

        let edges = vec![
            make_edge(0, 300.0, f0_c, vec![0, 2]),
            make_edge(1, 300.0, f1_c, vec![1, 2]),
            make_edge(2, 120.0, f2_c, vec![2, 0]),
            make_edge(3, 120.0, f3_c, vec![3, 0]),
            make_edge(4, 220.0, f4_c, vec![4, 0]),
            make_edge(5, 220.0, f5_c, vec![5, 0]),
            make_edge(6, 31.4159, hole_c, vec![6, 0]),
            make_edge(7, 50.0, fillet_c, vec![7, 0]),
        ];

        let stock_bbox = BoundingBox::new([-50.0, -25.0, -5.0], [50.0, 25.0, 5.0]);
        let solid = SolidRecord {
            node_id: node_id.to_string(),
            name: name.to_string(),
            mesh_index: 0,
            kind: MeshKind::Solid,
            exact: true,
            valid_solid: true,
            closed_shells: true,
            solid_count: 1,
            face_count: faces.len(),
            edge_count: edges.len(),
            vertex_count: 16,
            volume_mm3: 49_214.6018,
            surface_area_mm2: 13_314.159,
            center_of_mass_mm: world_com,
            bounding_box_mm: stock_bbox,
            assembly_bounds_mm: BoundingBox::new(
                [world_com[0] - 60.0, world_com[1] - 60.0, world_com[2] - 10.0],
                [world_com[0] + 60.0, world_com[1] + 60.0, world_com[2] + 10.0],
            ),
            transform,
            color_rgba: None,
            principal_moments: Some([1.05e7, 4.16e7, 5.12e7]),
            stock_frame: Some(StockFrame {
                schema: 1,
                source: "principal_axes".into(),
                units: "mm".into(),
                assembly_to_stock: IDENTITY,
                finished_bounds_mm: stock_bbox,
            }),
        };

        let topo = BrepTopology {
            node_id: Some(node_id.to_string()),
            bounding_box_mm: solid.assembly_bounds_mm,
            volume_mm3: solid.volume_mm3,
            surface_area_mm2: solid.surface_area_mm2,
            faces,
            edges,
            hole_candidates: vec![],
        };

        (solid, topo)
    }

    #[test]
    fn translation_and_arbitrary_rotation_are_invariant() {
        let (solid_a, topo_a) = build_bracket_fixture("0.0", "Bracket_A", IDENTITY, 20.0, true);
        let rot = rotation_z_and_translate(0.731, 425.5, -180.25, 92.0);
        let (solid_b, topo_b) = build_bracket_fixture("0.1", "Bracket_B", rot, 20.0, true);

        let fp_a = fingerprint_solid(&solid_a, Some(&topo_a));
        let fp_b = fingerprint_solid(&solid_b, Some(&topo_b));

        assert!(!fp_a.is_mirrored);
        assert!(!fp_b.is_mirrored);
        assert_eq!(fp_a.bucket_key, fp_b.bucket_key);
        assert_eq!(fp_a.wl_topology_hash, fp_b.wl_topology_hash);
        assert_eq!(fp_a.pricing_key, fp_b.pricing_key);
        assert_eq!(fp_a.manufacturing_key, fp_b.manufacturing_key);
        assert_eq!(fp_a.complexity_score, fp_b.complexity_score);
        assert!(!fp_a.fastener_candidate);
    }

    #[test]
    fn mirrored_solid_shares_pricing_key_but_differs_in_manufacturing_key() {
        let (solid_l, topo_l) = build_bracket_fixture("0.0", "Bracket_LH", IDENTITY, 20.0, true);
        let mirror = mirror_x_and_translate(250.0, -40.0, 12.0);
        let (solid_r, topo_r) = build_bracket_fixture("0.1", "Bracket_RH", mirror, 20.0, true);

        let fp_l = fingerprint_solid(&solid_l, Some(&topo_l));
        let fp_r = fingerprint_solid(&solid_r, Some(&topo_r));

        assert!(!fp_l.is_mirrored);
        assert!(fp_r.is_mirrored);
        assert_eq!(fp_l.bucket_key, fp_r.bucket_key);
        assert_eq!(fp_l.wl_topology_hash, fp_r.wl_topology_hash);
        // Mirror-invariant pricing key matches!
        assert_eq!(fp_l.pricing_key, fp_r.pricing_key);
        // Chirality-sensitive manufacturing key MUST differ!
        assert_ne!(fp_l.manufacturing_key, fp_r.manufacturing_key);
    }

    #[test]
    fn shifted_hole_with_identical_volume_area_and_counts_produces_different_keys() {
        let (solid_a, topo_a) = build_bracket_fixture("0.0", "Plate_HoleAt20", IDENTITY, 20.0, true);
        let (solid_b, topo_b) = build_bracket_fixture("0.1", "Plate_HoleAt35", IDENTITY, 35.0, true);

        let fp_a = fingerprint_solid(&solid_a, Some(&topo_a));
        let fp_b = fingerprint_solid(&solid_b, Some(&topo_b));

        // Same coarse Stage 1 invariants...
        assert_eq!(fp_a.bucket_key, fp_b.bucket_key);
        // ...but Stage 2 WL detects the shifted hole position relative to COM!
        assert_ne!(fp_a.wl_topology_hash, fp_b.wl_topology_hash);
        assert_ne!(fp_a.pricing_key, fp_b.pricing_key);
        assert_ne!(fp_a.manufacturing_key, fp_b.manufacturing_key);
    }

    #[test]
    fn different_adjacency_with_identical_face_multisets_produces_different_wl_hash() {
        // Two parts with IDENTICAL individual face geometries/distances to COM,
        // differing ONLY in which face (a large vs small neighbor) shares an edge with face 7!
        let (solid_a, mut topo_a) = build_bracket_fixture("0.0", "Part_AdjA", IDENTITY, 20.0, true);
        let (solid_b, mut topo_b) = build_bracket_fixture("0.1", "Part_AdjB", IDENTITY, 20.0, true);

        // Give face 2 (area 500) and face 4 (area 1000) swapped adjacency to face 7,
        // while keeping face 7's exact position/distance/area unchanged.
        topo_a.faces[2].adjacent_face_ids = vec![0, 1, 4, 5, 7];
        topo_a.faces[4].adjacent_face_ids = vec![0, 1, 2, 3];
        topo_a.faces[7].adjacent_face_ids = vec![0, 2];

        topo_b.faces[2].adjacent_face_ids = vec![0, 1, 4, 5];
        topo_b.faces[4].adjacent_face_ids = vec![0, 1, 2, 3, 7];
        topo_b.faces[7].adjacent_face_ids = vec![0, 4];

        let fp_a = fingerprint_solid(&solid_a, Some(&topo_a));
        let fp_b = fingerprint_solid(&solid_b, Some(&topo_b));

        assert_eq!(fp_a.bucket_key, fp_b.bucket_key);
        assert_ne!(fp_a.wl_topology_hash, fp_b.wl_topology_hash);
        assert_ne!(fp_a.pricing_key, fp_b.pricing_key);
        assert_ne!(fp_a.manufacturing_key, fp_b.manufacturing_key);
    }

    #[test]
    fn deduplicate_solids_groups_rotations_and_separates_mirrors_for_manufacturing() {
        let (s0, t0) = build_bracket_fixture("0.0", "Bracket_1", IDENTITY, 20.0, true);
        let (s1, t1) = build_bracket_fixture(
            "0.1",
            "Bracket_2",
            rotation_z_and_translate(1.2, 100.0, 200.0, 50.0),
            20.0,
            true,
        );
        let (s2, t2) = build_bracket_fixture(
            "0.2",
            "Bracket_Mirror",
            mirror_x_and_translate(-100.0, 0.0, 0.0),
            20.0,
            true,
        );
        let (s3, t3) = build_bracket_fixture("0.3", "Bracket_ShiftedHole", IDENTITY, 32.0, true);

        let mut topos = HashMap::new();
        topos.insert("0.0".into(), t0);
        topos.insert("0.1".into(), t1);
        topos.insert("0.2".into(), t2);
        topos.insert("0.3".into(), t3);

        let dedup = deduplicate_solids(&[s0, s1, s2, s3], Some(&topos));

        assert_eq!(dedup.stats.total_instances, 4);
        // Pricing: {0.0, 0.1, 0.2} share 1 group, {0.3} is 2nd group => 2 unique pricing keys
        assert_eq!(dedup.stats.unique_pricing_keys, 2);
        assert!((dedup.stats.pricing_dedup_ratio - 0.5).abs() < 1e-9);
        assert_eq!(dedup.instance_to_pricing_rep["0.0"], "0.0");
        assert_eq!(dedup.instance_to_pricing_rep["0.1"], "0.0");
        assert_eq!(dedup.instance_to_pricing_rep["0.2"], "0.0");
        assert_eq!(dedup.instance_to_pricing_rep["0.3"], "0.3");

        // Manufacturing: {0.0, 0.1}, {0.2} (mirrored!), {0.3} => 3 unique manufacturing keys
        assert_eq!(dedup.stats.unique_manufacturing_keys, 3);
        assert!((dedup.stats.manufacturing_dedup_ratio - 0.25).abs() < 1e-9);
        assert_eq!(dedup.stats.mirrored_instances, 1);
        assert_eq!(dedup.instance_to_manufacturing_rep["0.0"], "0.0");
        assert_eq!(dedup.instance_to_manufacturing_rep["0.1"], "0.0");
        assert_eq!(dedup.instance_to_manufacturing_rep["0.2"], "0.2");
        assert_eq!(dedup.instance_to_manufacturing_rep["0.3"], "0.3");
    }

    #[test]
    fn fastener_candidate_detects_standard_hardware_and_skips_machined_plates() {
        let mut bolt = build_bracket_fixture("0.0", "ISO4762_M6x20_SHCS", IDENTITY, 0.0, true).0;
        bolt.bounding_box_mm = BoundingBox::new([-5.0, -5.0, 0.0], [5.0, 5.0, 26.0]);
        bolt.stock_frame = None;
        bolt.volume_mm3 = 750.0;
        assert!(is_fastener_candidate(&bolt, None));

        // Unnamed small washer detected purely by geometry
        let mut washer = bolt.clone();
        washer.name = "Solid1".into();
        washer.face_count = 4;
        washer.bounding_box_mm = BoundingBox::new([-6.0, -6.0, 0.0], [6.0, 6.0, 1.6]);
        washer.volume_mm3 = 120.0;
        let washer_hist = SurfaceTypeHistogram {
            plane: 2,
            cylinder: 2,
            ..SurfaceTypeHistogram::default()
        };
        assert!(is_fastener_candidate(&washer, Some(&washer_hist)));

        // Large machined fixture plate with "bolt" in its name is NOT a fastener
        let (mut plate, _) =
            build_bracket_fixture("0.2", "Bolt_Mounting_Plate_200mm", IDENTITY, 20.0, true);
        plate.bounding_box_mm = BoundingBox::new([0.0, 0.0, 0.0], [200.0, 120.0, 25.0]);
        plate.stock_frame = None;
        assert!(!is_fastener_candidate(&plate, None));
    }

    #[cfg(feature = "solidcore")]
    #[test]
    fn real_step_fixture_fingerprint_is_deterministic_and_non_fastener() {
        let step_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../../test_files/fixture_demos/fixture_demo_hard_jaw_pocket_plate.step");
        assert!(
            step_path.is_file(),
            "required STEP fixture missing at {}",
            step_path.display()
        );

        let doc = crate::OcctDocument::from_step_file(&step_path).expect("load STEP fixture");
        let summary = doc.read_summary().expect("read STEP summary");
        assert!(!summary.solids.is_empty(), "fixture must contain at least one solid");

        let mut topos = HashMap::new();
        for solid in &summary.solids {
            let topo = doc
                .extract_brep_topology(Some(&solid.node_id))
                .expect("extract B-rep topology");
            topos.insert(solid.node_id.clone(), topo);
        }

        let dedup1 = deduplicate_solids(&summary.solids, Some(&topos));
        let dedup2 = deduplicate_solids(&summary.solids, Some(&topos));

        assert_eq!(dedup1.stats.total_instances, summary.solids.len());
        assert_eq!(dedup1.fingerprints, dedup2.fingerprints);

        let first = &summary.solids[0];
        let fp = &dedup1.fingerprints[&first.node_id];
        assert_eq!(fp.bucket_key.len(), 64);
        assert_eq!(fp.pricing_key.len(), 64);
        assert_eq!(fp.manufacturing_key.len(), 64);
        assert!(fp.wl_topology_hash.as_ref().is_some_and(|h| h.len() == 64));
        assert!(!fp.is_mirrored);
        assert!(!fp.fastener_candidate);
        assert!(fp.complexity_score > 0);
        let hist = fp.surface_histogram.expect("surface histogram present");
        assert!(hist.plane > 0);
    }
}
