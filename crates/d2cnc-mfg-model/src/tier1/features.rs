//! Tier 1 `FeatureGraph`: canonical manufacturing feature recognition with **exactly 4 typed
//! relationship edges** (`Contains`, `Intersects`, `Proximity`, `DatumSymmetryPattern`),
//! many-to-many `face_to_features` reverse lookup, and explicit `unclassified_faces` coverage.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use d2cnc_cad::types::{BoundingBox, Vec3};
use serde::{Deserialize, Serialize};
use smallvec::SmallVec;

use crate::ids::{AxisFamilyId, EdgeId, FaceId, FeatureId};
use crate::math::{
    aabb_distance, canonical_axis, canonical_line_origin, dot, neg, point_to_line_distance,
    project_bbox, scale, sub, add,
};
use crate::tier0::coaxial::CoaxialAtlas;
use crate::tier0::mass::MassAndFrame;
use crate::tier0::symmetry::SymmetryMap;
use crate::tier0::topology::{
    ConvexityBand, FaceAdjacencyGraph, LoopRole, MaterialSide, SurfaceClass,
};
use crate::tier1::sheet::{DevelopableVerdict, SheetWallGraph};

/// Standard ISO metric coarse tap-drill table `(thread_name, tap_drill_diameter_mm)`.
const ISO_TAP_DRILLS: &[(&str, f64)] = &[
    ("M3", 2.5),
    ("M4", 3.3),
    ("M5", 4.2),
    ("M6", 5.0),
    ("M8", 6.8),
    ("M10", 8.5),
    ("M12", 10.2),
    ("M14", 12.0),
    ("M16", 14.0),
    ("M20", 17.5),
];

/// Detailed hole classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoleKind {
    SimpleThrough,
    SimpleBlind,
    Stepped,
    Countersunk,
    Counterbored,
}

/// Recognized cylindrical hole / bore feature.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HoleFeature {
    pub diameter_mm: f64,
    pub depth_mm: f64,
    pub axis_origin: Vec3,
    /// Unit vector pointing from hole entry INTO the hole material (or canonical axis for through).
    pub axis_dir: Vec3,
    /// Approach direction for drilling tool (opposite of `axis_dir`, pointing out of entry face).
    pub approach_dir: Vec3,
    pub entry_point: Vec3,
    pub exit_or_bottom_point: Vec3,
    pub hole_kind: HoleKind,
    pub is_through: bool,
    pub tap_drill_candidate: Option<String>,
    /// Optional planar entry face containing the hole opening loop (excluded during tool clearance).
    pub entry_face_id: Option<FaceId>,
}

/// Recognized closed milling pocket feature.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PocketFeature {
    pub floor_faces: Vec<FaceId>,
    pub wall_faces: Vec<FaceId>,
    pub corner_fillet_faces: Vec<FaceId>,
    pub island_faces: Vec<FaceId>,
    pub depth_mm: f64,
    pub floor_area_mm2: f64,
    pub min_corner_radius_mm: Option<f64>,
    pub opening_normal: Vec3,
    pub floor_level_mm: f64,
}

/// Recognized non-circular through cutout.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CutoutFeature {
    pub wall_faces: Vec<FaceId>,
    pub depth_mm: f64,
    pub axis_dir: Vec3,
    pub min_corner_radius_mm: Option<f64>,
}

/// Recognized open-sided milling slot.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SlotFeature {
    pub floor_faces: Vec<FaceId>,
    pub wall_faces: Vec<FaceId>,
    pub depth_mm: f64,
    pub opening_normal: Vec3,
}

/// Recognized protruding island / raised boss.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BossFeature {
    pub top_faces: Vec<FaceId>,
    pub wall_faces: Vec<FaceId>,
    pub height_mm: f64,
    pub axis_dir: Vec3,
}

/// Edge-break type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeBreakKind {
    Chamfer,
    Round,
}

/// Recognized outer chamfer or outer edge-break round.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EdgeBreakFeature {
    pub break_kind: EdgeBreakKind,
    pub size_mm: f64,
}

/// Recognized internal vertical/pocket corner fillet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InternalFilletFeature {
    pub radius_mm: f64,
    pub depth_mm: f64,
    pub axis_dir: Option<Vec3>,
}

/// Recognized 3D contoured/sculpted surface requiring ball-mill finishing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContouredSurfaceFeature {
    pub min_concave_radius_mm: Option<f64>,
    pub area_mm2: f64,
    pub needs_level_roughing: bool,
}

/// Turned profile segment kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TurnedSegmentKind {
    OdCylinder,
    IdBore,
    ConeTaper,
    RevolvedFillet,
}

/// Recognized lathe-turned coaxial feature segment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TurnedSegmentFeature {
    pub axis_family_id: AxisFamilyId,
    pub diameter_mm: f64,
    pub axial_length_mm: f64,
    pub is_internal: bool,
    pub is_interrupted: bool,
    pub segment_kind: TurnedSegmentKind,
}

/// Secondary milled/drilled feature on a turn-mill part.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SecondaryTurnMillKind {
    WrenchFlat,
    CrossHole,
    Keyway,
    EccentricBore,
}

/// Recognized secondary turn-mill feature requiring milling handover after turning.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SecondaryTurnMill {
    pub primary_axis_id: AxisFamilyId,
    pub secondary_kind: SecondaryTurnMillKind,
    pub approach_dir: Vec3,
    pub size_mm: f64,
}

/// Recognized flat or rolled sheet panel.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SheetPanelFeature {
    pub panel_id: u32,
    pub thickness_mm: f64,
    pub area_mm2: f64,
    pub normal: Vec3,
}

/// Recognized press-brake sheet bend.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SheetBendFeature {
    pub bend_id: u32,
    pub inner_radius_mm: f64,
    pub angle_deg: f64,
    pub thickness_mm: f64,
}

/// Discriminated union of all recognized manufacturing feature types.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum MfgFeatureKind {
    Hole(HoleFeature),
    Pocket(PocketFeature),
    ThroughCutout(CutoutFeature),
    OpenSlot(SlotFeature),
    RaisedBoss(BossFeature),
    EdgeBreak(EdgeBreakFeature),
    InternalFillet(InternalFilletFeature),
    ContouredSurface3D(ContouredSurfaceFeature),
    TurnedProfileSegment(TurnedSegmentFeature),
    SecondaryTurnMillFeature(SecondaryTurnMill),
    SheetPanel(SheetPanelFeature),
    SheetBend(SheetBendFeature),
}

impl MfgFeatureKind {
    pub fn kind_tag(&self) -> &'static str {
        match self {
            Self::Hole(_) => "hole",
            Self::Pocket(_) => "pocket",
            Self::ThroughCutout(_) => "through_cutout",
            Self::OpenSlot(_) => "open_slot",
            Self::RaisedBoss(_) => "raised_boss",
            Self::EdgeBreak(_) => "edge_break",
            Self::InternalFillet(_) => "internal_fillet",
            Self::ContouredSurface3D(_) => "contoured_surface_3d",
            Self::TurnedProfileSegment(_) => "turned_profile_segment",
            Self::SecondaryTurnMillFeature(_) => "secondary_turn_mill",
            Self::SheetPanel(_) => "sheet_panel",
            Self::SheetBend(_) => "sheet_bend",
        }
    }
}

/// One recognized manufacturing feature anchored to canonical Layer 1 faces & edges.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MfgFeature {
    pub id: FeatureId,
    pub label: String,
    pub kind: MfgFeatureKind,
    pub face_ids: Vec<FaceId>,
    pub edge_ids: Vec<EdgeId>,
    pub aabb_mm: BoundingBox,
    pub centroid_mm: Vec3,
    pub primary_axis: Option<Vec3>,
}

/// Kind of geometric/datum symmetry link in [`FeatureRelationKind::DatumSymmetryPattern`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SymmetryLinkKind {
    Coaxial,
    Mirrored { symmetry_plane_index: usize },
    LinearPattern,
    CircularPattern,
    RepeatedPrototype,
}

/// Exactly 4 typed manufacturing feature relationship kinds.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FeatureRelationKind {
    /// Parent -> Child containment (e.g. pocket contains floor holes, corner fillets, or island).
    Contains,
    /// Direct topological/geometric intersection (e.g. wrench flat or cross-hole interrupts turned journal).
    Intersects,
    /// Spatial proximity with exact minimum clearance in mm (thin walls, neighbor-wall clearance).
    Proximity { clearance_mm: f64 },
    /// Coaxial, mirrored, pattern, or GD&T datum symmetry relationship.
    DatumSymmetryPattern { pattern_kind: SymmetryLinkKind },
}

/// Directed/typed relationship edge in [`FeatureGraph`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FeatureRelation {
    pub from: FeatureId,
    pub to: FeatureId,
    pub kind: FeatureRelationKind,
}

/// Complete 4-relationship manufacturing feature graph for a solid.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FeatureGraph {
    pub features: Vec<MfgFeature>,
    pub relations: Vec<FeatureRelation>,
    /// Many-to-many reverse lookup indexed by canonical `FaceId.index()`.
    pub face_to_features: Vec<SmallVec<[FeatureId; 2]>>,
    /// Explicit set of faces not yet claimed by any recognized feature (coverage proof).
    pub unclassified_faces: Vec<FaceId>,
}

impl FeatureGraph {
    #[inline]
    pub fn feature(&self, id: FeatureId) -> &MfgFeature {
        &self.features[id.index()]
    }

    /// Return all features referencing canonical `face`.
    #[inline]
    pub fn features_of_face(&self, face: FaceId) -> &[FeatureId] {
        self.face_to_features
            .get(face.index())
            .map_or(&[], SmallVec::as_slice)
    }

    /// Return all direct `Contains` children of `parent`.
    pub fn children_of(&self, parent: FeatureId) -> Vec<FeatureId> {
        self.relations
            .iter()
            .filter(|r| r.from == parent && matches!(r.kind, FeatureRelationKind::Contains))
            .map(|r| r.to)
            .collect()
    }

    /// Return all features connected to `feat` by an `Intersects` edge.
    pub fn intersecting(&self, feat: FeatureId) -> Vec<FeatureId> {
        self.relations
            .iter()
            .filter(|r| matches!(r.kind, FeatureRelationKind::Intersects))
            .filter_map(|r| {
                if r.from == feat {
                    Some(r.to)
                } else if r.to == feat {
                    Some(r.from)
                } else {
                    None
                }
            })
            .collect()
    }

    /// Return all relations of `Contains` kind.
    pub fn contains_relations(&self) -> impl Iterator<Item = &FeatureRelation> {
        self.relations
            .iter()
            .filter(|r| matches!(r.kind, FeatureRelationKind::Contains))
    }

    /// Return all relations of `Intersects` kind.
    pub fn intersects_relations(&self) -> impl Iterator<Item = &FeatureRelation> {
        self.relations
            .iter()
            .filter(|r| matches!(r.kind, FeatureRelationKind::Intersects))
    }

    /// Return all relations of `Proximity` kind.
    pub fn proximity_relations(&self) -> impl Iterator<Item = &FeatureRelation> {
        self.relations
            .iter()
            .filter(|r| matches!(r.kind, FeatureRelationKind::Proximity { .. }))
    }

    /// Return all relations of `DatumSymmetryPattern` kind.
    pub fn symmetry_relations(&self) -> impl Iterator<Item = &FeatureRelation> {
        self.relations
            .iter()
            .filter(|r| matches!(r.kind, FeatureRelationKind::DatumSymmetryPattern { .. }))
    }

    /// Build the 4-relationship `FeatureGraph` from Tier 0 structures + optional `SheetWallGraph`.
    pub(crate) fn build(
        mass: &MassAndFrame,
        topo: &FaceAdjacencyGraph,
        symmetry: &SymmetryMap,
        coaxial: &CoaxialAtlas,
        sheet: Option<&SheetWallGraph>,
    ) -> Self {
        let mut features: Vec<MfgFeature> = Vec::new();
        let mut relations: Vec<FeatureRelation> = Vec::new();
        let mut label_counts: HashMap<&'static str, usize> = HashMap::new();

        let mut push_feature = |prefix: &'static str,
                                kind: MfgFeatureKind,
                                face_ids: Vec<FaceId>,
                                primary_axis: Option<Vec3>|
         -> FeatureId {
            let count = label_counts.entry(prefix).or_insert(0);
            *count += 1;
            let id = FeatureId(features.len() as u32);
            let label = format!("{prefix}-{}", *count);
            let (face_ids, edge_ids, aabb_mm, centroid_mm) = summarize_faces(&face_ids, topo);
            features.push(MfgFeature {
                id,
                label,
                kind,
                face_ids,
                edge_ids,
                aabb_mm,
                centroid_mm,
                primary_axis,
            });
            id
        };

        // 1. Sheet panels & bends (when thin-wall graph is active).
        let mut sheet_panel_faces: HashMap<FaceId, FeatureId> = HashMap::new();
        let is_sheet_part = sheet.is_some_and(|s| {
            matches!(
                s.verdict,
                DevelopableVerdict::FlatCut
                    | DevelopableVerdict::BentSheet
                    | DevelopableVerdict::RolledShell
            )
        });
        if let Some(s) = sheet.filter(|_| is_sheet_part) {
            for panel in &s.panels {
                let fid = push_feature(
                    "PANEL",
                    MfgFeatureKind::SheetPanel(SheetPanelFeature {
                        panel_id: panel.id,
                        thickness_mm: panel.thickness_mm,
                        area_mm2: panel.area_mm2,
                        normal: panel.normal,
                    }),
                    vec![panel.face_a, panel.face_b],
                    Some(panel.normal),
                );
                sheet_panel_faces.insert(panel.face_a, fid);
                sheet_panel_faces.insert(panel.face_b, fid);
            }
            for bend in &s.bends {
                push_feature(
                    "BEND",
                    MfgFeatureKind::SheetBend(SheetBendFeature {
                        bend_id: bend.id,
                        inner_radius_mm: bend.inner_radius_mm,
                        angle_deg: bend.angle_deg,
                        thickness_mm: bend.thickness_mm,
                    }),
                    vec![bend.inner_face, bend.outer_face],
                    Some(bend.axis_dir),
                );
            }
        }

        // 2. Turned profile segments & wrench flats (when a dominant turning axis exists).
        let mut primary_turned_faces: HashSet<FaceId> = HashSet::new();
        let mut turned_axis_info: Option<(AxisFamilyId, Vec3, Vec3)> = None;
        let mut wrench_flat_faces: HashSet<FaceId> = HashSet::new();

        if !is_sheet_part {
            if let Some(primary) = coaxial.primary_turning_axis() {
                turned_axis_info = Some((primary.id, primary.origin, primary.direction));
                let mut bucket_claimed: HashSet<FaceId> = HashSet::new();
                for bucket in &primary.radius_buckets {
                    let seg_kind = if bucket.material_side == MaterialSide::Internal {
                        TurnedSegmentKind::IdBore
                    } else {
                        TurnedSegmentKind::OdCylinder
                    };
                    let prefix = if bucket.material_side == MaterialSide::Internal {
                        "TURN-ID"
                    } else {
                        "TURN-OD"
                    };
                    push_feature(
                        prefix,
                        MfgFeatureKind::TurnedProfileSegment(TurnedSegmentFeature {
                            axis_family_id: primary.id,
                            diameter_mm: bucket.radius_mm * 2.0,
                            axial_length_mm: (bucket.axial_range_mm[1] - bucket.axial_range_mm[0])
                                .max(0.0),
                            is_internal: bucket.material_side == MaterialSide::Internal,
                            is_interrupted: bucket.is_interrupted,
                            segment_kind: seg_kind,
                        }),
                        bucket.face_ids.clone(),
                        Some(primary.direction),
                    );
                    for &f in &bucket.face_ids {
                        bucket_claimed.insert(f);
                        primary_turned_faces.insert(f);
                    }
                }
                for &fid in &primary.member_faces {
                    if bucket_claimed.contains(&fid) {
                        continue;
                    }
                    let f = topo.face(fid);
                    let seg_kind = match f.surface_class {
                        SurfaceClass::Cone => TurnedSegmentKind::ConeTaper,
                        SurfaceClass::Torus | SurfaceClass::Revolved => {
                            TurnedSegmentKind::RevolvedFillet
                        }
                        _ => continue,
                    };
                    let [lo, hi] = project_bbox(&f.aabb_mm, primary.direction);
                    push_feature(
                        "TURN-SEG",
                        MfgFeatureKind::TurnedProfileSegment(TurnedSegmentFeature {
                            axis_family_id: primary.id,
                            diameter_mm: f.analytic.radius_mm.unwrap_or(0.0) * 2.0,
                            axial_length_mm: (hi - lo).max(0.0),
                            is_internal: f.material_side == MaterialSide::Internal,
                            is_interrupted: false,
                            segment_kind: seg_kind,
                        }),
                        vec![fid],
                        Some(primary.direction),
                    );
                    primary_turned_faces.insert(fid);
                }

                // Detect milled wrench flats interrupting primary OD cylinders.
                let mut flat_candidates: Vec<FaceId> = Vec::new();
                for f in &topo.faces {
                    if f.surface_class != SurfaceClass::Plane {
                        continue;
                    }
                    // Wrench flat normal is perpendicular to the turning axis.
                    if dot(f.outward_normal, primary.direction).abs() > 0.05 {
                        continue;
                    }
                    // Must touch at least one external turned cylinder on the primary axis.
                    let touches_od = f.adjacent_faces.iter().any(|af| {
                        primary_turned_faces.contains(af)
                            && topo.face(*af).material_side == MaterialSide::External
                    });
                    if touches_od {
                        flat_candidates.push(f.id);
                    }
                }
                for fid in flat_candidates {
                    let f = topo.face(fid);
                    let dist_from_axis =
                        dot(sub(f.centroid_mm, primary.origin), f.outward_normal).abs();
                    push_feature(
                        "WRENCH-FLAT",
                        MfgFeatureKind::SecondaryTurnMillFeature(SecondaryTurnMill {
                            primary_axis_id: primary.id,
                            secondary_kind: SecondaryTurnMillKind::WrenchFlat,
                            approach_dir: f.outward_normal,
                            size_mm: dist_from_axis * 2.0,
                        }),
                        vec![fid],
                        Some(f.outward_normal),
                    );
                    wrench_flat_faces.insert(fid);
                }
            }
        }

        // 3. Pockets, Open Slots, Internal Corner Fillets, and Raised Bosses.
        // Run unconditionally (including milled plates <= 20mm and uniform-wall brackets where
        // SheetWallGraph reports FlatCut/BentSheet) because true flat sheet panels have no
        // concave rising planar pocket walls and naturally produce 0 pockets.
        let mut pocket_fillet_faces: HashSet<FaceId> = HashSet::new();
        let mut pocket_floor_recess_loops: Vec<(FeatureId, Vec<FaceId>)> = Vec::new();
        let mut pocket_floor_faces: HashSet<FaceId> = HashSet::new();
        let mut boss_faces: HashSet<FaceId> = HashSet::new();

        {
            let mut visited_coplanar: HashSet<FaceId> = HashSet::new();
            for f in &topo.faces {
                if f.surface_class != SurfaceClass::Plane
                    || wrench_flat_faces.contains(&f.id)
                    || visited_coplanar.contains(&f.id)
                {
                    continue;
                }
                if !f.loops.iter().any(|l| l.is_outer && !l.edge_ids.is_empty()) {
                    continue;
                }

                let floor_n = f.outward_normal;
                let floor_level = dot(f.centroid_mm, floor_n);

                // Group connected coplanar planar faces (e.g. STEP/boolean split pocket floors)
                // across shared boundary edges so multi-face floors are recognized as one feature.
                let mut group: Vec<FaceId> = vec![f.id];
                let mut group_set: HashSet<FaceId> = HashSet::from([f.id]);
                visited_coplanar.insert(f.id);
                let mut head = 0usize;
                while head < group.len() {
                    let cur_id = group[head];
                    head += 1;
                    let cur = topo.face(cur_id);
                    for &adj_id in &cur.adjacent_faces {
                        if group_set.contains(&adj_id)
                            || visited_coplanar.contains(&adj_id)
                            || wrench_flat_faces.contains(&adj_id)
                        {
                            continue;
                        }
                        let adj = topo.face(adj_id);
                        if adj.surface_class != SurfaceClass::Plane {
                            continue;
                        }
                        if dot(adj.outward_normal, floor_n) > 0.999
                            && (dot(adj.centroid_mm, floor_n) - floor_level).abs() < 0.05
                        {
                            visited_coplanar.insert(adj_id);
                            group_set.insert(adj_id);
                            group.push(adj_id);
                        }
                    }
                }
                group.sort_unstable();

                let mut rising_walls: BTreeSet<FaceId> = BTreeSet::new();
                let mut corner_fillets: BTreeSet<FaceId> = BTreeSet::new();
                let mut rising_len = 0.0;
                let mut total_len = 0.0;
                let mut floor_area_mm2 = 0.0;

                for &gfid in &group {
                    let gf = topo.face(gfid);
                    floor_area_mm2 += gf.area_mm2;
                    let Some(outer) = gf.loops.iter().find(|l| l.is_outer) else {
                        continue;
                    };
                    for &eid in &outer.edge_ids {
                        let e = topo.edge(eid);
                        if e.degenerated {
                            continue;
                        }
                        // Skip internal seam edges shared between two coplanar faces of the same floor.
                        if e.incident_faces.len() >= 2
                            && e.incident_faces.iter().all(|af| group_set.contains(af))
                        {
                            continue;
                        }
                        total_len += e.length_mm;
                        let Some(&adj_id) = e.incident_faces.iter().find(|&&af| !group_set.contains(&af))
                        else {
                            continue;
                        };
                        let adj = topo.face(adj_id);
                        let [lo, hi] = project_bbox(&adj.aabb_mm, floor_n);
                        let rises_above = (hi - floor_level) > 0.3 && (floor_level - lo) < 0.25;
                        if !rises_above {
                            continue;
                        }
                        let is_wall = match adj.surface_class {
                            SurfaceClass::Plane => {
                                dot(adj.outward_normal, floor_n).abs() < 0.08
                                    && e.convexity_band == ConvexityBand::Concave
                            }
                            SurfaceClass::Cylinder => {
                                adj.material_side == MaterialSide::Internal
                                    && adj
                                        .analytic
                                        .axis_or_normal
                                        .is_some_and(|ax| dot(ax, floor_n).abs() > 0.98)
                                    && adj.analytic.angular_span_deg.unwrap_or(360.0) <= 210.0
                                    && e.convexity_band == ConvexityBand::Concave
                            }
                            _ => false,
                        };
                        if is_wall {
                            rising_len += e.length_mm;
                            rising_walls.insert(adj_id);
                            if adj.surface_class == SurfaceClass::Cylinder {
                                corner_fillets.insert(adj_id);
                            }
                        }
                    }
                }

                if total_len <= 1e-6 || rising_walls.len() < 2 {
                    continue;
                }
                let wall_ratio = rising_len / total_len;
                if wall_ratio < 0.45 {
                    continue;
                }

                let depth_mm = rising_walls
                    .iter()
                    .map(|&wid| {
                        let [_, hi] = project_bbox(&topo.face(wid).aabb_mm, floor_n);
                        (hi - floor_level).max(0.0)
                    })
                    .fold(0.0f64, f64::max);
                if depth_mm < 0.4 {
                    continue;
                }

                // Distinguish a single-cylinder blind hole bottom from a pocket!
                // A blind hole bottom has ONLY internal cylindrical walls forming >= 270° total span.
                let planar_wall_count = rising_walls
                    .iter()
                    .filter(|&&wid| topo.face(wid).surface_class == SurfaceClass::Plane)
                    .count();
                if planar_wall_count == 0 {
                    continue;
                }

                for &gfid in &group {
                    pocket_floor_faces.insert(gfid);
                }

                // Collect islands from inner loops pre-tagged `ProtrudingIsland` across all coplanar floor faces.
                let mut island_faces: Vec<FaceId> = Vec::new();
                let mut island_groups: Vec<(Vec<FaceId>, Vec<FaceId>, f64)> = Vec::new();
                let mut recess_adj: Vec<FaceId> = Vec::new();

                for &gfid in &group {
                    let gf = topo.face(gfid);
                    for lp in &gf.loops {
                        if lp.is_outer {
                            continue;
                        }
                        match lp.role {
                            LoopRole::ProtrudingIsland => {
                                let (walls, tops, h) =
                                    collect_boss_faces(gf.id, floor_n, floor_level, &lp.adjacent_face_ids, topo);
                                for &wf in &walls {
                                    island_faces.push(wf);
                                }
                                for &tf in &tops {
                                    island_faces.push(tf);
                                }
                                island_groups.push((walls, tops, h));
                            }
                            LoopRole::HoleRecess => {
                                recess_adj.extend(lp.adjacent_face_ids.iter().copied());
                            }
                            _ => {}
                        }
                    }
                }

                let wall_vec: Vec<FaceId> = rising_walls.iter().copied().collect();
                let fillet_vec: Vec<FaceId> = corner_fillets.iter().copied().collect();
                let mut all_pocket_faces = group.clone();
                all_pocket_faces.extend(&wall_vec);
                all_pocket_faces.extend(&island_faces);

                let min_corner_radius_mm = fillet_vec
                    .iter()
                    .filter_map(|&fid| topo.face(fid).analytic.radius_mm)
                    .reduce(f64::min);

                let feat_id = if wall_ratio >= 0.85 && rising_walls.len() >= 3 {
                    push_feature(
                        "POCKET",
                        MfgFeatureKind::Pocket(PocketFeature {
                            floor_faces: group,
                            wall_faces: wall_vec,
                            corner_fillet_faces: fillet_vec.clone(),
                            island_faces: island_faces.clone(),
                            depth_mm,
                            floor_area_mm2,
                            min_corner_radius_mm,
                            opening_normal: floor_n,
                            floor_level_mm: floor_level,
                        }),
                        all_pocket_faces,
                        Some(floor_n),
                    )
                } else {
                    push_feature(
                        "SLOT",
                        MfgFeatureKind::OpenSlot(SlotFeature {
                            floor_faces: group,
                            wall_faces: wall_vec,
                            depth_mm,
                            opening_normal: floor_n,
                        }),
                        all_pocket_faces,
                        Some(floor_n),
                    )
                };

                if !recess_adj.is_empty() {
                    pocket_floor_recess_loops.push((feat_id, recess_adj));
                }

                // Emit InternalFillet child features + Contains(Pocket -> InternalFillet).
                for cf in fillet_vec {
                    pocket_fillet_faces.insert(cf);
                    let cface = topo.face(cf);
                    let r = cface.analytic.radius_mm.unwrap_or(0.0);
                    let [lo, hi] = project_bbox(&cface.aabb_mm, floor_n);
                    let f_id = push_feature(
                        "FILLET",
                        MfgFeatureKind::InternalFillet(InternalFilletFeature {
                            radius_mm: r,
                            depth_mm: (hi - lo).max(0.0),
                            axis_dir: Some(floor_n),
                        }),
                        vec![cf],
                        Some(floor_n),
                    );
                    relations.push(FeatureRelation {
                        from: feat_id,
                        to: f_id,
                        kind: FeatureRelationKind::Contains,
                    });
                }

                // Emit RaisedBoss child features + Contains(Pocket -> RaisedBoss).
                for (walls, tops, height_mm) in island_groups {
                    let mut bfaces = Vec::new();
                    bfaces.extend(&walls);
                    bfaces.extend(&tops);
                    for &bf in &bfaces {
                        boss_faces.insert(bf);
                    }
                    let b_id = push_feature(
                        "BOSS",
                        MfgFeatureKind::RaisedBoss(BossFeature {
                            top_faces: tops,
                            wall_faces: walls,
                            height_mm,
                            axis_dir: floor_n,
                        }),
                        bfaces,
                        Some(floor_n),
                    );
                    relations.push(FeatureRelation {
                        from: feat_id,
                        to: b_id,
                        kind: FeatureRelationKind::Contains,
                    });
                }
            }

            // Detect standalone raised bosses on non-pocket planar faces.
            for f in &topo.faces {
                if f.surface_class != SurfaceClass::Plane || pocket_floor_faces.contains(&f.id) {
                    continue;
                }
                let base_n = f.outward_normal;
                let base_level = dot(f.centroid_mm, base_n);
                for lp in &f.loops {
                    if lp.is_outer || lp.role != LoopRole::ProtrudingIsland {
                        continue;
                    }
                    if lp.adjacent_face_ids.iter().any(|af| boss_faces.contains(af)) {
                        continue;
                    }
                    let (walls, tops, height_mm) =
                        collect_boss_faces(f.id, base_n, base_level, &lp.adjacent_face_ids, topo);
                    if walls.is_empty() || height_mm < 0.3 {
                        continue;
                    }
                    let mut bfaces = Vec::new();
                    bfaces.extend(&walls);
                    bfaces.extend(&tops);
                    for &bf in &bfaces {
                        boss_faces.insert(bf);
                    }
                    push_feature(
                        "BOSS",
                        MfgFeatureKind::RaisedBoss(BossFeature {
                            top_faces: tops,
                            wall_faces: walls,
                            height_mm,
                            axis_dir: base_n,
                        }),
                        bfaces,
                        Some(base_n),
                    );
                }
            }
        }

        // 4. Holes & Cross-Holes (clustered from internal cylindrical/conical faces).
        struct HoleCluster {
            origin: Vec3,
            axis: Vec3,
            cyl_faces: Vec<FaceId>,
            cone_faces: Vec<FaceId>,
            radii: Vec<f64>,
            combined_span_deg: f64,
        }

        let mut hole_clusters: Vec<HoleCluster> = Vec::new();
        let mut hole_spatial: HashMap<([i64; 3], [i64; 3]), Vec<usize>> = HashMap::new();
        let hole_cell = 0.2_f64;
        for f in &topo.faces {
            if f.material_side != MaterialSide::Internal {
                continue;
            }
            if pocket_fillet_faces.contains(&f.id) || primary_turned_faces.contains(&f.id) {
                continue;
            }
            if !matches!(f.surface_class, SurfaceClass::Cylinder | SurfaceClass::Cone) {
                continue;
            }
            let (Some(raw_o), Some(raw_ax)) = (f.analytic.origin, f.analytic.axis_or_normal) else {
                continue;
            };
            let Some(ax) = canonical_axis(raw_ax) else {
                continue;
            };
            let canon_o = canonical_line_origin(raw_o, ax);

            // Exclude bend inner cylinders on sheet parts.
            if let Some(s) = sheet.filter(|_| is_sheet_part) {
                if s.bends.iter().any(|b| b.inner_face == f.id) {
                    continue;
                }
            }

            let dir_key = [
                (ax[0] * 20.0).round() as i64,
                (ax[1] * 20.0).round() as i64,
                (ax[2] * 20.0).round() as i64,
            ];
            let orig_cell = [
                (canon_o[0] / hole_cell).floor() as i64,
                (canon_o[1] / hole_cell).floor() as i64,
                (canon_o[2] / hole_cell).floor() as i64,
            ];
            let mut matched_cl = None;
            'hole_search: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let key = (
                            dir_key,
                            [orig_cell[0] + dx, orig_cell[1] + dy, orig_cell[2] + dz],
                        );
                        if let Some(indices) = hole_spatial.get(&key) {
                            for &idx in indices {
                                let cl = &hole_clusters[idx];
                                if dot(cl.axis, ax).abs() >= 0.999
                                    && point_to_line_distance(canon_o, cl.origin, cl.axis) <= 0.05
                                {
                                    matched_cl = Some(idx);
                                    break 'hole_search;
                                }
                            }
                        }
                    }
                }
            }

            if let Some(idx) = matched_cl {
                let cl = &mut hole_clusters[idx];
                if f.surface_class == SurfaceClass::Cylinder {
                    cl.cyl_faces.push(f.id);
                    if let Some(r) = f.analytic.radius_mm {
                        if cl.radii.iter().all(|&er| (er - r).abs() > 0.02) {
                            cl.radii.push(r);
                        }
                    }
                    cl.combined_span_deg =
                        (cl.combined_span_deg + f.analytic.angular_span_deg.unwrap_or(0.0)).min(360.0);
                } else {
                    cl.cone_faces.push(f.id);
                }
            } else {
                let mut cyl_faces = Vec::new();
                let mut cone_faces = Vec::new();
                let mut radii = Vec::new();
                let mut span = 0.0;
                if f.surface_class == SurfaceClass::Cylinder {
                    cyl_faces.push(f.id);
                    if let Some(r) = f.analytic.radius_mm {
                        radii.push(r);
                    }
                    span = f.analytic.angular_span_deg.unwrap_or(0.0).min(360.0);
                } else {
                    cone_faces.push(f.id);
                }
                let idx = hole_clusters.len();
                hole_clusters.push(HoleCluster {
                    origin: canon_o,
                    axis: ax,
                    cyl_faces,
                    cone_faces,
                    radii,
                    combined_span_deg: span,
                });
                hole_spatial
                    .entry((dir_key, orig_cell))
                    .or_default()
                    .push(idx);
            }
        }

        let mut hole_feature_ids: Vec<FeatureId> = Vec::new();
        for mut cl in hole_clusters {
            if cl.cyl_faces.is_empty() {
                continue;
            }
            // Must be a true bore (>= 250° combined span OR closed HoleRecess inner loop), not a stray corner fillet.
            // Only treat a partial-span (< 250°) cylinder as a hole via HoleRecess when the
            // recess loop is purely bounded by this cluster's cylindrical/conical faces — NOT
            // a stadium/obround through-slot or rounded-corner cutout that also has planar walls.
            let touches_recess_loop = cl.cyl_faces.iter().any(|&cid| {
                topo.face(cid).adjacent_faces.iter().any(|&af| {
                    topo.face(af).loops.iter().any(|lp| {
                        lp.role == LoopRole::HoleRecess
                            && lp.adjacent_face_ids.contains(&cid)
                            && lp.adjacent_face_ids.iter().all(|adj| {
                                *adj == af
                                    || cl.cyl_faces.contains(adj)
                                    || cl.cone_faces.contains(adj)
                            })
                    })
                })
            });
            if cl.combined_span_deg < 250.0 && !touches_recess_loop {
                continue;
            }

            cl.radii.sort_by(f64::total_cmp);
            let main_radius = cl.radii[0];
            let diameter_mm = main_radius * 2.0;

            let mut all_faces = cl.cyl_faces.clone();
            all_faces.extend(&cl.cone_faces);

            // Compute exact axial span along cl.axis.
            let mut ax_lo = f64::INFINITY;
            let mut ax_hi = f64::NEG_INFINITY;
            for &fid in &all_faces {
                let [lo, hi] = project_bbox(&topo.face(fid).aabb_mm, cl.axis);
                ax_lo = ax_lo.min(lo);
                ax_hi = ax_hi.max(hi);
            }
            let depth_mm = (ax_hi - ax_lo).max(0.0);

            // Check if this hole is a cross-hole interrupting a primary turning axis!
            let is_cross_hole = turned_axis_info.is_some_and(|(_, _, pdir)| {
                dot(cl.axis, pdir).abs() < 0.25
                    && all_faces.iter().any(|&hf| {
                        topo.face(hf)
                            .adjacent_faces
                            .iter()
                            .any(|af| primary_turned_faces.contains(af))
                    })
            });

            if let (true, Some((primary_id, _, _))) = (is_cross_hole, turned_axis_info) {
                push_feature(
                    "CROSS-HOLE",
                    MfgFeatureKind::SecondaryTurnMillFeature(SecondaryTurnMill {
                        primary_axis_id: primary_id,
                        secondary_kind: SecondaryTurnMillKind::CrossHole,
                        approach_dir: cl.axis,
                        size_mm: diameter_mm,
                    }),
                    all_faces,
                    Some(cl.axis),
                );
                continue;
            }

            // Detect closing bottom cap face (planar face perpendicular to axis whose OUTER loop
            // bounds the hole, OR a conical drill tip closing the bottom).
            let mut bottom_cap: Option<(FaceId, f64)> = None;
            let mut entry_faces: Vec<(FaceId, Vec3, f64)> = Vec::new();
            for &cid in &cl.cyl_faces {
                for &af in &topo.face(cid).adjacent_faces {
                    if all_faces.contains(&af) {
                        continue;
                    }
                    let af_face = topo.face(af);
                    if af_face.surface_class != SurfaceClass::Plane {
                        continue;
                    }
                    if dot(af_face.outward_normal, cl.axis).abs() < 0.95 {
                        continue;
                    }
                    let level = dot(af_face.centroid_mm, cl.axis);
                    let is_inner_recess = af_face.loops.iter().any(|lp| {
                        !lp.is_outer
                            && lp.adjacent_face_ids.contains(&cid)
                    });
                    if is_inner_recess {
                        if !entry_faces.iter().any(|(id, _, _)| *id == af) {
                            entry_faces.push((af, af_face.outward_normal, level));
                        }
                    } else if af_face.area_mm2 <= std::f64::consts::PI * main_radius * main_radius * 1.5 {
                        bottom_cap = Some((af, level));
                    }
                }
            }

            let is_through = bottom_cap.is_none() && cl.cone_faces.is_empty();
            let hole_kind = if !cl.cone_faces.is_empty() && cl.radii.len() == 1 {
                // Countersink if cone sits at an opening end; blind drill tip otherwise.
                if bottom_cap.is_none() && entry_faces.len() >= 1 {
                    HoleKind::SimpleBlind
                } else {
                    HoleKind::Countersunk
                }
            } else if cl.radii.len() > 1 {
                if cl.radii.len() == 2 {
                    HoleKind::Counterbored
                } else {
                    HoleKind::Stepped
                }
            } else if is_through {
                HoleKind::SimpleThrough
            } else {
                HoleKind::SimpleBlind
            };

            // Determine canonical entry face, approach direction, and entry/exit endpoints.
            let (entry_face_id, approach_dir, entry_level, bottom_level) =
                if let Some((_, cap_level)) = bottom_cap {
                    // Blind hole: entry is the end away from cap_level.
                    let entry_at_hi = (ax_hi - cap_level).abs() > (ax_lo - cap_level).abs();
                    let approach = if entry_at_hi { cl.axis } else { neg(cl.axis) };
                    let ef = entry_faces
                        .iter()
                        .find(|(_, n, _)| dot(*n, approach) > 0.9)
                        .map(|(id, _, _)| *id);
                    if entry_at_hi {
                        (ef, approach, ax_hi, ax_lo)
                    } else {
                        (ef, approach, ax_lo, ax_hi)
                    }
                } else {
                    // Through hole: pick canonical +Z-biased entry face (or +cl.axis).
                    entry_faces.sort_by(|a, b| {
                        let za = dot(a.1, [0.0, 0.0, 1.0]);
                        let zb = dot(b.1, [0.0, 0.0, 1.0]);
                        zb.total_cmp(&za)
                            .then_with(|| b.2.total_cmp(&a.2))
                    });
                    if let Some(&(ef, en, e_lvl)) = entry_faces.first() {
                        let other_lvl = if (e_lvl - ax_hi).abs() < (e_lvl - ax_lo).abs() {
                            ax_lo
                        } else {
                            ax_hi
                        };
                        (Some(ef), en, e_lvl, other_lvl)
                    } else {
                        (None, cl.axis, ax_hi, ax_lo)
                    }
                };

            let axis_dir = neg(approach_dir);
            let entry_point = add(cl.origin, scale(cl.axis, entry_level));
            let exit_or_bottom_point = add(cl.origin, scale(cl.axis, bottom_level));
            let tap_drill_candidate = match_iso_tap_drill(diameter_mm);

            let hid = push_feature(
                "HOLE",
                MfgFeatureKind::Hole(HoleFeature {
                    diameter_mm,
                    depth_mm,
                    axis_origin: cl.origin,
                    axis_dir,
                    approach_dir,
                    entry_point,
                    exit_or_bottom_point,
                    hole_kind,
                    is_through,
                    tap_drill_candidate,
                    entry_face_id,
                }),
                all_faces.clone(),
                Some(approach_dir),
            );
            hole_feature_ids.push(hid);

            // Emit Contains(Pocket -> FloorHole) when hole sits on a pocket floor's inner recess loop!
            for (pocket_id, recess_faces) in &pocket_floor_recess_loops {
                if all_faces.iter().any(|hf| recess_faces.contains(hf)) {
                    relations.push(FeatureRelation {
                        from: *pocket_id,
                        to: hid,
                        kind: FeatureRelationKind::Contains,
                    });
                }
            }
            // Emit Contains(SheetPanel -> Hole) when hole pierces a sheet panel!
            if let Some(ef) = entry_face_id {
                if let Some(&panel_feat_id) = sheet_panel_faces.get(&ef) {
                    relations.push(FeatureRelation {
                        from: panel_feat_id,
                        to: hid,
                        kind: FeatureRelationKind::Contains,
                    });
                }
            }
        }

        // 4b. Non-circular Through Cutouts (e.g. stadium/obround through-slots, rectangular
        //     windows) from unclaimed inner HoleRecess loops piercing between opposing planes.
        let mut claimed_non_panel: HashSet<FaceId> = HashSet::new();
        for feat in &features {
            if matches!(feat.kind, MfgFeatureKind::SheetPanel(_)) {
                continue;
            }
            for &fid in &feat.face_ids {
                claimed_non_panel.insert(fid);
            }
        }
        let mut seen_cutout_wall_sets: HashSet<Vec<FaceId>> = HashSet::new();
        let mut cutout_candidates: Vec<(MfgFeatureKind, Vec<FaceId>, Option<Vec3>, Option<FeatureId>)> =
            Vec::new();
        for f in &topo.faces {
            if f.surface_class != SurfaceClass::Plane {
                continue;
            }
            let fn_dir = f.outward_normal;
            for lp in &f.loops {
                if lp.is_outer || lp.role != LoopRole::HoleRecess {
                    continue;
                }
                let mut wall_set: BTreeSet<FaceId> = BTreeSet::new();
                let mut planar_walls = 0usize;
                let mut has_claimed = false;
                let mut min_r: Option<f64> = None;

                for &af in &lp.adjacent_face_ids {
                    if af == f.id {
                        continue;
                    }
                    if claimed_non_panel.contains(&af) {
                        has_claimed = true;
                        break;
                    }
                    let wf = topo.face(af);
                    match wf.surface_class {
                        SurfaceClass::Plane if dot(wf.outward_normal, fn_dir).abs() < 0.08 => {
                            wall_set.insert(af);
                            planar_walls += 1;
                        }
                        SurfaceClass::Cylinder
                            if wf.material_side == MaterialSide::Internal
                                && wf
                                    .analytic
                                    .axis_or_normal
                                    .is_some_and(|ax| dot(ax, fn_dir).abs() > 0.98) =>
                        {
                            wall_set.insert(af);
                            if let Some(r) = wf.analytic.radius_mm {
                                min_r = Some(min_r.map_or(r, |cur| cur.min(r)));
                            }
                        }
                        _ => {}
                    }
                }
                if has_claimed || planar_walls == 0 || wall_set.len() < 2 {
                    continue;
                }

                // Verify the cutout walls pierce through to an opposing planar face (not a blind recess).
                let pierces_through = wall_set.iter().any(|&wid| {
                    topo.face(wid).adjacent_faces.iter().any(|&adj_id| {
                        if adj_id == f.id || wall_set.contains(&adj_id) {
                            return false;
                        }
                        let opp = topo.face(adj_id);
                        opp.surface_class == SurfaceClass::Plane
                            && dot(opp.outward_normal, fn_dir) < -0.95
                            && opp.loops.iter().any(|olp| {
                                !olp.is_outer
                                    && olp.adjacent_face_ids.iter().any(|w| wall_set.contains(w))
                            })
                    })
                });
                if !pierces_through {
                    continue;
                }

                let wall_vec: Vec<FaceId> = wall_set.into_iter().collect();
                if !seen_cutout_wall_sets.insert(wall_vec.clone()) {
                    continue;
                }

                let mut ax_lo = f64::INFINITY;
                let mut ax_hi = f64::NEG_INFINITY;
                for &wid in &wall_vec {
                    let [lo, hi] = project_bbox(&topo.face(wid).aabb_mm, fn_dir);
                    ax_lo = ax_lo.min(lo);
                    ax_hi = ax_hi.max(hi);
                }
                let depth_mm = (ax_hi - ax_lo).max(0.0);
                if depth_mm < 0.4 {
                    continue;
                }

                // Canonicalize axis direction (+Z bias, then +Y, then +X).
                let axis_dir = if fn_dir[2].abs() > 0.5 {
                    if fn_dir[2] >= 0.0 { fn_dir } else { neg(fn_dir) }
                } else if fn_dir[1].abs() > 0.5 {
                    if fn_dir[1] >= 0.0 { fn_dir } else { neg(fn_dir) }
                } else if fn_dir[0] >= 0.0 {
                    fn_dir
                } else {
                    neg(fn_dir)
                };

                for &wid in &wall_vec {
                    claimed_non_panel.insert(wid);
                }
                cutout_candidates.push((
                    MfgFeatureKind::ThroughCutout(CutoutFeature {
                        wall_faces: wall_vec.clone(),
                        depth_mm,
                        axis_dir,
                        min_corner_radius_mm: min_r,
                    }),
                    wall_vec,
                    Some(axis_dir),
                    sheet_panel_faces.get(&f.id).copied(),
                ));
            }
        }
        for (kind, face_ids, primary_axis, panel_feat_id) in cutout_candidates {
            let count = label_counts.entry("CUTOUT").or_insert(0);
            *count += 1;
            let cid = FeatureId(features.len() as u32);
            let label = format!("CUTOUT-{}", *count);
            let (face_ids, edge_ids, aabb_mm, centroid_mm) = summarize_faces(&face_ids, topo);
            features.push(MfgFeature {
                id: cid,
                label,
                kind,
                face_ids,
                edge_ids,
                aabb_mm,
                centroid_mm,
                primary_axis,
            });
            if let Some(pid) = panel_feat_id {
                relations.push(FeatureRelation {
                    from: pid,
                    to: cid,
                    kind: FeatureRelationKind::Contains,
                });
            }
        }

        // 5. Remaining unclaimed curved/freeform faces -> ContouredSurface3D or EdgeBreak.
        let mut claimed_so_far: HashSet<FaceId> = HashSet::new();
        for feat in &features {
            for &fid in &feat.face_ids {
                claimed_so_far.insert(fid);
            }
        }
        let mut extra_features: Vec<(&'static str, MfgFeatureKind, Vec<FaceId>, Option<Vec3>)> =
            Vec::new();
        for f in &topo.faces {
            if claimed_so_far.contains(&f.id) {
                continue;
            }
            match f.surface_class {
                SurfaceClass::Cylinder
                    if f.material_side == MaterialSide::External
                        && f.analytic.radius_mm.is_some_and(|r| r <= 12.0)
                        && f.analytic.angular_span_deg.unwrap_or(360.0) <= 115.0 =>
                {
                    extra_features.push((
                        "EDGE-BREAK",
                        MfgFeatureKind::EdgeBreak(EdgeBreakFeature {
                            break_kind: EdgeBreakKind::Round,
                            size_mm: f.analytic.radius_mm.unwrap_or(0.0),
                        }),
                        vec![f.id],
                        f.analytic.axis_or_normal,
                    ));
                }
                SurfaceClass::Sphere | SurfaceClass::Torus | SurfaceClass::Revolved | SurfaceClass::Freeform => {
                    let ext = f.aabb_mm.extents();
                    let min_dim = ext[0].min(ext[1]).min(ext[2]);
                    extra_features.push((
                        "SURFACE-3D",
                        MfgFeatureKind::ContouredSurface3D(ContouredSurfaceFeature {
                            min_concave_radius_mm: f.curvature.min_concave_radius_mm,
                            area_mm2: f.area_mm2,
                            needs_level_roughing: f.material_side == MaterialSide::Internal && min_dim > 2.0,
                        }),
                        vec![f.id],
                        Some(f.outward_normal),
                    ));
                }
                _ => {}
            }
        }
        for (prefix, kind, face_ids, primary_axis) in extra_features {
            let count = label_counts.entry(prefix).or_insert(0);
            *count += 1;
            let id = FeatureId(features.len() as u32);
            let label = format!("{prefix}-{}", *count);
            let (face_ids, edge_ids, aabb_mm, centroid_mm) = summarize_faces(&face_ids, topo);
            features.push(MfgFeature {
                id,
                label,
                kind,
                face_ids,
                edge_ids,
                aabb_mm,
                centroid_mm,
                primary_axis,
            });
        }

        // 6. Build many-to-many `face_to_features` and explicit `unclassified_faces`.
        let mut face_to_features: Vec<SmallVec<[FeatureId; 2]>> =
            vec![SmallVec::new(); topo.faces.len()];
        for feat in &features {
            for &fid in &feat.face_ids {
                face_to_features[fid.index()].push(feat.id);
            }
        }
        let unclassified_faces: Vec<FaceId> = face_to_features
            .iter()
            .enumerate()
            .filter(|(_, fs)| fs.is_empty())
            .map(|(i, _)| FaceId(i as u32))
            .collect();

        // 7. Populate remaining 3 typed relationship edges (`Intersects`, `Proximity`, `DatumSymmetryPattern`).
        let contains_pairs: HashSet<(FeatureId, FeatureId)> = relations
            .iter()
            .filter(|r| matches!(r.kind, FeatureRelationKind::Contains))
            .flat_map(|r| [(r.from, r.to), (r.to, r.from)])
            .collect();

        // 7a. Intersects: inverted face & edge incidence finds all shared-face/shared-edge
        // feature pairs in O(F + E) instead of O(N^2) pairwise HashSet scans.
        let mut intersecting_pairs: BTreeSet<(FeatureId, FeatureId)> = BTreeSet::new();
        for fids in &face_to_features {
            if fids.len() < 2 {
                continue;
            }
            for a in 0..fids.len() {
                for b in (a + 1)..fids.len() {
                    let (lo, hi) = if fids[a] < fids[b] {
                        (fids[a], fids[b])
                    } else {
                        (fids[b], fids[a])
                    };
                    if !contains_pairs.contains(&(lo, hi)) {
                        intersecting_pairs.insert((lo, hi));
                    }
                }
            }
        }
        let mut edge_to_features: Vec<SmallVec<[FeatureId; 2]>> =
            vec![SmallVec::new(); topo.edges.len()];
        for feat in &features {
            for &eid in &feat.edge_ids {
                edge_to_features[eid.index()].push(feat.id);
            }
        }
        for fids in &edge_to_features {
            if fids.len() < 2 {
                continue;
            }
            for a in 0..fids.len() {
                for b in (a + 1)..fids.len() {
                    let (lo, hi) = if fids[a] < fids[b] {
                        (fids[a], fids[b])
                    } else {
                        (fids[b], fids[a])
                    };
                    if !contains_pairs.contains(&(lo, hi)) {
                        intersecting_pairs.insert((lo, hi));
                    }
                }
            }
        }
        for &(from, to) in &intersecting_pairs {
            relations.push(FeatureRelation {
                from,
                to,
                kind: FeatureRelationKind::Intersects,
            });
        }

        // 7b. Proximity: sweep-line along the widest part axis with bounded manufacturing clearance
        // cutoff so dense perforated panels don't emit 50,000+ quadratic vent-to-vent edges.
        let n_feat = features.len();
        let proximity_cutoff = if n_feat > 64 {
            // For high-feature-count parts (e.g. perforated panels with hundreds of cutouts),
            // capture meaningful local thin-wall / neighbor proximity without O(N^2) blow-up.
            15.0_f64.min((mass.local_aabb_mm.diagonal() * 0.25).max(5.0))
        } else {
            (mass.local_aabb_mm.diagonal() * 0.25).max(15.0)
        };
        let extents = mass.local_aabb_mm.extents();
        let sweep_axis = if extents[0] >= extents[1] && extents[0] >= extents[2] {
            0
        } else if extents[1] >= extents[2] {
            1
        } else {
            2
        };
        let mut prox_candidates: Vec<(f64, usize)> = features
            .iter()
            .enumerate()
            .filter(|(_, f)| {
                !matches!(
                    f.kind,
                    MfgFeatureKind::SheetPanel(_) | MfgFeatureKind::InternalFillet(_)
                )
            })
            .map(|(idx, f)| (f.aabb_mm.min[sweep_axis], idx))
            .collect();
        prox_candidates.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

        let max_prox_per_feature: usize = if n_feat > 64 { 8 } else { usize::MAX };
        let mut prox_counts: Vec<usize> = vec![0; n_feat];
        for pos in 0..prox_candidates.len() {
            let i = prox_candidates[pos].1;
            if prox_counts[i] >= max_prox_per_feature {
                continue;
            }
            let fi = &features[i];
            let max_bound = fi.aabb_mm.max[sweep_axis] + proximity_cutoff;
            for &(min_j, j) in &prox_candidates[pos + 1..] {
                if min_j > max_bound {
                    break;
                }
                if prox_counts[j] >= max_prox_per_feature {
                    continue;
                }
                let fj = &features[j];
                let (lo_id, hi_id) = if fi.id < fj.id {
                    (fi.id, fj.id)
                } else {
                    (fj.id, fi.id)
                };
                if contains_pairs.contains(&(lo_id, hi_id))
                    || intersecting_pairs.contains(&(lo_id, hi_id))
                {
                    continue;
                }
                let clearance_mm = aabb_distance(&fi.aabb_mm, &fj.aabb_mm);
                if clearance_mm > 1e-4 && clearance_mm <= proximity_cutoff {
                    relations.push(FeatureRelation {
                        from: lo_id,
                        to: hi_id,
                        kind: FeatureRelationKind::Proximity { clearance_mm },
                    });
                    prox_counts[i] += 1;
                    prox_counts[j] += 1;
                    if prox_counts[i] >= max_prox_per_feature {
                        break;
                    }
                }
            }
        }

        // 7c. DatumSymmetryPattern: Coaxial pairs + SymmetryMap mirrored feature pairs.
        // Coaxial turned segments on same AxisFamily:
        let mut by_axis: BTreeMap<AxisFamilyId, Vec<FeatureId>> = BTreeMap::new();
        for feat in &features {
            if let MfgFeatureKind::TurnedProfileSegment(seg) = &feat.kind {
                by_axis.entry(seg.axis_family_id).or_default().push(feat.id);
            }
        }
        for group in by_axis.values() {
            for w in group.windows(2) {
                relations.push(FeatureRelation {
                    from: w[0],
                    to: w[1],
                    kind: FeatureRelationKind::DatumSymmetryPattern {
                        pattern_kind: SymmetryLinkKind::Coaxial,
                    },
                });
            }
        }

        // Global mirror pairs across verified SymmetryPlanes in O(N * avg_faces) via O(1) partner table:
        if !symmetry.planes.is_empty() && n_feat > 1 {
            let mut face_set_to_feat: HashMap<(&'static str, &[FaceId]), FeatureId> =
                HashMap::with_capacity(n_feat);
            for feat in &features {
                if !feat.face_ids.is_empty() {
                    face_set_to_feat.insert((feat.kind.kind_tag(), feat.face_ids.as_slice()), feat.id);
                }
            }
            for (p_idx, plane) in symmetry.planes.iter().enumerate() {
                let mut partner_lut: Vec<Option<FaceId>> = vec![None; topo.faces.len()];
                for &(a, b) in &plane.mirrored_pairs {
                    partner_lut[a.index()] = Some(b);
                    partner_lut[b.index()] = Some(a);
                }
                for &s in &plane.self_symmetric_faces {
                    partner_lut[s.index()] = Some(s);
                }
                let mut mirrored_buf: Vec<FaceId> = Vec::new();
                for feat in &features {
                    if feat.face_ids.is_empty() {
                        continue;
                    }
                    mirrored_buf.clear();
                    let mut all_mapped = true;
                    for &fid in &feat.face_ids {
                        if let Some(p) = partner_lut[fid.index()] {
                            mirrored_buf.push(p);
                        } else {
                            all_mapped = false;
                            break;
                        }
                    }
                    if !all_mapped {
                        continue;
                    }
                    mirrored_buf.sort_unstable();
                    if let Some(&other_id) =
                        face_set_to_feat.get(&(feat.kind.kind_tag(), mirrored_buf.as_slice()))
                    {
                        if feat.id < other_id {
                            relations.push(FeatureRelation {
                                from: feat.id,
                                to: other_id,
                                kind: FeatureRelationKind::DatumSymmetryPattern {
                                    pattern_kind: SymmetryLinkKind::Mirrored {
                                        symmetry_plane_index: p_idx,
                                    },
                                },
                            });
                        }
                    }
                }
            }
        }

        let _ = hole_feature_ids;

        Self {
            features,
            relations,
            face_to_features,
            unclassified_faces,
        }
    }
}

fn summarize_faces(
    raw_faces: &[FaceId],
    topo: &FaceAdjacencyGraph,
) -> (Vec<FaceId>, Vec<EdgeId>, BoundingBox, Vec3) {
    let fset: BTreeSet<FaceId> = raw_faces.iter().copied().collect();
    if fset.is_empty() {
        return (Vec::new(), Vec::new(), BoundingBox::default(), [0.0; 3]);
    }
    let face_ids: Vec<FaceId> = fset.into_iter().collect();
    let mut eset: BTreeSet<EdgeId> = BTreeSet::new();
    let mut aabb: Option<BoundingBox> = None;
    let mut weighted_c = [0.0; 3];
    let mut total_area = 0.0;

    for &fid in &face_ids {
        let f = topo.face(fid);
        for &eid in &f.incident_edges {
            eset.insert(eid);
        }
        aabb = Some(match aabb {
            Some(b) => b.union(&f.aabb_mm),
            None => f.aabb_mm,
        });
        let w = f.area_mm2.max(1e-6);
        weighted_c[0] += f.centroid_mm[0] * w;
        weighted_c[1] += f.centroid_mm[1] * w;
        weighted_c[2] += f.centroid_mm[2] * w;
        total_area += w;
    }

    let aabb_mm = aabb.unwrap_or_default();
    let centroid_mm = if total_area > 0.0 {
        [
            weighted_c[0] / total_area,
            weighted_c[1] / total_area,
            weighted_c[2] / total_area,
        ]
    } else {
        aabb_mm.center()
    };
    (face_ids, eset.into_iter().collect(), aabb_mm, centroid_mm)
}

fn collect_boss_faces(
    base_face: FaceId,
    base_normal: Vec3,
    base_level: f64,
    loop_adj: &[FaceId],
    topo: &FaceAdjacencyGraph,
) -> (Vec<FaceId>, Vec<FaceId>, f64) {
    let mut walls: BTreeSet<FaceId> = BTreeSet::new();
    let mut tops: BTreeSet<FaceId> = BTreeSet::new();
    let mut max_h = 0.0f64;

    for &wf in loop_adj {
        if wf == base_face {
            continue;
        }
        let f = topo.face(wf);
        let [_, hi] = project_bbox(&f.aabb_mm, base_normal);
        let h = (hi - base_level).max(0.0);
        if h > 0.2 {
            walls.insert(wf);
            max_h = max_h.max(h);
            for &af in &f.adjacent_faces {
                if af == base_face || walls.contains(&af) {
                    continue;
                }
                let af_face = topo.face(af);
                if af_face.surface_class == SurfaceClass::Plane
                    && dot(af_face.outward_normal, base_normal) > 0.95
                {
                    let lvl = dot(af_face.centroid_mm, base_normal);
                    if lvl > base_level + 0.2 {
                        tops.insert(af);
                    }
                }
            }
        }
    }

    (walls.into_iter().collect(), tops.into_iter().collect(), max_h)
}

fn match_iso_tap_drill(diameter_mm: f64) -> Option<String> {
    for &(name, drill_mm) in ISO_TAP_DRILLS {
        if (diameter_mm - drill_mm).abs() <= 0.1 {
            return Some(name.to_owned());
        }
    }
    None
}
