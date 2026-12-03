//! Serializable intra-part feature pattern summaries for UI, tolerance batching,
//! and cross-upload revision persistence (`d2o_mfg_solid_cache`).
//!
//! Mirrors the Phase 4 frontend contract (`webapp/lib/types.ts` + `webapp/lib/feature-patterns.ts`)
//! 1:1 so customer pattern cards, 3D face highlighting, and "Apply to all N identical features"
//! tolerance batching work directly on canonical Layer 1 `FaceId`s and Layer 2 `FeatureDeduplication`.

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use crate::model::MfgPartModel;
use crate::tier1::{
    EdgeBreakKind, FeatureGraph, FeaturePrototype, LocalClearanceStatus, MfgFeature,
    MfgFeatureKind, PatternKind, SecondaryTurnMillKind, TurnedSegmentKind,
};

/// Independent per-placement local tool/holder clearance verdict formatted for JSON payloads.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeaturePatternClearanceSummary {
    pub is_clear: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_neighbor_clearance_mm: Option<f64>,
    #[serde(default)]
    pub obstructing_face_ids: Vec<u32>,
    #[serde(default)]
    pub notes: Vec<String>,
}

impl From<&LocalClearanceStatus> for FeaturePatternClearanceSummary {
    fn from(status: &LocalClearanceStatus) -> Self {
        Self {
            is_clear: status.is_clear,
            min_neighbor_clearance_mm: status.min_neighbor_clearance_mm.map(round3),
            obstructing_face_ids: status.obstructing_face_ids.iter().map(|f| f.0).collect(),
            notes: status.notes.clone(),
        }
    }
}

/// One placement instance of a deduplicated [`FeaturePatternGroupSummary`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeaturePatternPlacementSummary {
    pub feature_id: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tolerance_feature_id: Option<String>,
    pub member_feature_ids: Vec<u32>,
    pub face_ids: Vec<u32>,
    pub is_mirrored: bool,
    pub anchor_mm: [f64; 3],
    pub local_clearance: FeaturePatternClearanceSummary,
}

/// Optional geometric parameters for a pattern kind (`linear_grid`, `bolt_circle`, `mirror_pair`, `repeated`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FeaturePatternDetailsSummary {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rows: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cols: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_x_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_y_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub count: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub symmetry_plane_index: Option<usize>,
}

impl FeaturePatternDetailsSummary {
    /// Convert a Tier 1 [`PatternKind`] into `(pattern_kind_tag, optional_pattern_details)`.
    pub fn from_pattern_kind(pattern: &PatternKind) -> (&'static str, Option<Self>) {
        match *pattern {
            PatternKind::Single => ("single", None),
            PatternKind::LinearGrid {
                rows,
                cols,
                pitch_x_mm,
                pitch_y_mm,
            } => (
                "linear_grid",
                Some(Self {
                    rows: Some(rows),
                    cols: Some(cols),
                    pitch_x_mm: Some(round3(pitch_x_mm)),
                    pitch_y_mm: Some(round3(pitch_y_mm)),
                    ..Self::default()
                }),
            ),
            PatternKind::BoltCircle {
                count,
                radius_mm,
                center_mm,
            } => (
                "bolt_circle",
                Some(Self {
                    count: Some(count),
                    radius_mm: Some(round3(radius_mm)),
                    center_mm: Some(round_vec3(center_mm)),
                    ..Self::default()
                }),
            ),
            PatternKind::MirrorPair {
                symmetry_plane_index,
            } => (
                "mirror_pair",
                Some(Self {
                    symmetry_plane_index: Some(symmetry_plane_index),
                    ..Self::default()
                }),
            ),
            PatternKind::Repeated { count } => (
                "repeated",
                Some(Self {
                    count: Some(count),
                    ..Self::default()
                }),
            ),
        }
    }
}

/// Deduplicated intra-part feature pattern group matching the Phase 4 customer UI contract.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeaturePatternGroupSummary {
    pub prototype_id: u32,
    pub label: String,
    pub kind: String,
    pub is_compound: bool,
    pub pattern_kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pattern_details: Option<FeaturePatternDetailsSummary>,
    pub instance_count: usize,
    pub mirrored_count: usize,
    pub obstructed_count: usize,
    pub feature_ids: Vec<u32>,
    pub face_ids: Vec<u32>,
    pub placements: Vec<FeaturePatternPlacementSummary>,
}

impl MfgPartModel {
    /// Project the lazily evaluated Tier 1 [`FeatureDeduplication`](crate::FeatureDeduplication)
    /// into customer-facing [`FeaturePatternGroupSummary`] records for JSON API responses and
    /// persistent revision caching.
    pub fn feature_pattern_groups(&self) -> Vec<FeaturePatternGroupSummary> {
        let graph = self.feature_graph();
        let dedup = self.feature_dedup();
        dedup
            .prototypes
            .iter()
            .map(|proto| summarize_prototype(proto, graph))
            .collect()
    }
}

fn summarize_prototype(
    proto: &FeaturePrototype,
    graph: &FeatureGraph,
) -> FeaturePatternGroupSummary {
    let (pattern_kind, pattern_details) =
        FeaturePatternDetailsSummary::from_pattern_kind(&proto.pattern);

    let label = proto
        .placements
        .first()
        .map(|pl| human_feature_label(graph.feature(pl.feature_id), proto.is_compound))
        .unwrap_or_else(|| fallback_kind_label(&proto.kind_tag, proto.is_compound));

    let mut group_feature_ids = Vec::with_capacity(proto.placements.len());
    let mut group_face_set = BTreeSet::new();
    let mut placements = Vec::with_capacity(proto.placements.len());
    let mut mirrored_count = 0usize;
    let mut obstructed_count = 0usize;

    for pl in &proto.placements {
        if pl.is_mirrored {
            mirrored_count += 1;
        }
        if !pl.local_clearance.is_clear {
            obstructed_count += 1;
        }
        group_feature_ids.push(pl.feature_id.0);

        let mut pl_face_set = BTreeSet::new();
        for &mid in &pl.member_feature_ids {
            for &fid in &graph.feature(mid).face_ids {
                pl_face_set.insert(fid.0);
                group_face_set.insert(fid.0);
            }
        }
        let pl_face_ids: Vec<u32> = pl_face_set.into_iter().collect();
        let member_feature_ids: Vec<u32> = pl.member_feature_ids.iter().map(|id| id.0).collect();

        placements.push(FeaturePatternPlacementSummary {
            feature_id: pl.feature_id.0,
            tolerance_feature_id: None,
            member_feature_ids,
            face_ids: pl_face_ids,
            is_mirrored: pl.is_mirrored,
            anchor_mm: round_vec3(pl.anchor_mm),
            local_clearance: FeaturePatternClearanceSummary::from(&pl.local_clearance),
        });
    }

    FeaturePatternGroupSummary {
        prototype_id: proto.id.0,
        label,
        kind: proto.kind_tag.clone(),
        is_compound: proto.is_compound,
        pattern_kind: pattern_kind.to_string(),
        pattern_details,
        instance_count: placements.len(),
        mirrored_count,
        obstructed_count,
        feature_ids: group_feature_ids,
        face_ids: group_face_set.into_iter().collect(),
        placements,
    }
}

fn human_feature_label(feat: &MfgFeature, is_compound: bool) -> String {
    match &feat.kind {
        MfgFeatureKind::Hole(h) => {
            if h.diameter_mm > 0.0 && h.diameter_mm.is_finite() {
                format!("Ø{} mm Hole", fmt_dim(h.diameter_mm))
            } else {
                "Hole".to_string()
            }
        }
        MfgFeatureKind::Pocket(_) => {
            if is_compound {
                "Complex Pocket".to_string()
            } else {
                "Pocket".to_string()
            }
        }
        MfgFeatureKind::OpenSlot(_) => {
            if is_compound {
                "Complex Slot".to_string()
            } else {
                "Slot".to_string()
            }
        }
        MfgFeatureKind::ThroughCutout(_) => "Cutout".to_string(),
        MfgFeatureKind::RaisedBoss(b) => {
            if b.height_mm > 0.0 && b.height_mm.is_finite() {
                format!("Boss ({} mm)", fmt_dim(b.height_mm))
            } else {
                "Boss".to_string()
            }
        }
        MfgFeatureKind::EdgeBreak(eb) => match eb.break_kind {
            EdgeBreakKind::Chamfer if eb.size_mm > 0.0 && eb.size_mm.is_finite() => {
                format!("{} mm Chamfer", fmt_dim(eb.size_mm))
            }
            EdgeBreakKind::Chamfer => "Chamfer".to_string(),
            EdgeBreakKind::Round if eb.size_mm > 0.0 && eb.size_mm.is_finite() => {
                format!("R{} mm Edge Round", fmt_dim(eb.size_mm))
            }
            EdgeBreakKind::Round => "Edge Break".to_string(),
        },
        MfgFeatureKind::InternalFillet(f) => {
            if f.radius_mm > 0.0 && f.radius_mm.is_finite() {
                format!("R{} mm Fillet", fmt_dim(f.radius_mm))
            } else {
                "Fillet".to_string()
            }
        }
        MfgFeatureKind::ContouredSurface3D(_) => "3D Surface".to_string(),
        MfgFeatureKind::TurnedProfileSegment(t) => match t.segment_kind {
            TurnedSegmentKind::IdBore if t.diameter_mm > 0.0 && t.diameter_mm.is_finite() => {
                format!("Ø{} mm Bore", fmt_dim(t.diameter_mm))
            }
            TurnedSegmentKind::OdCylinder if t.diameter_mm > 0.0 && t.diameter_mm.is_finite() => {
                format!("Ø{} mm Turned OD", fmt_dim(t.diameter_mm))
            }
            TurnedSegmentKind::ConeTaper => "Turned Taper".to_string(),
            TurnedSegmentKind::RevolvedFillet => "Turned Fillet".to_string(),
            _ => "Turned Profile".to_string(),
        },
        MfgFeatureKind::SecondaryTurnMillFeature(s) => match s.secondary_kind {
            SecondaryTurnMillKind::WrenchFlat => "Wrench Flat".to_string(),
            SecondaryTurnMillKind::CrossHole if s.size_mm > 0.0 && s.size_mm.is_finite() => {
                format!("Ø{} mm Cross-Hole", fmt_dim(s.size_mm))
            }
            SecondaryTurnMillKind::CrossHole => "Cross-Hole".to_string(),
            SecondaryTurnMillKind::Keyway => "Keyway".to_string(),
            SecondaryTurnMillKind::EccentricBore => "Eccentric Bore".to_string(),
        },
        MfgFeatureKind::SheetPanel(p) => {
            if p.thickness_mm > 0.0 && p.thickness_mm.is_finite() {
                format!("{} mm Sheet Panel", fmt_dim(p.thickness_mm))
            } else {
                "Sheet Panel".to_string()
            }
        }
        MfgFeatureKind::SheetBend(b) => {
            if b.angle_deg > 0.0 && b.angle_deg.is_finite() {
                format!("{}° Bend", fmt_dim(b.angle_deg))
            } else {
                "Bend".to_string()
            }
        }
    }
}

fn fallback_kind_label(kind_tag: &str, is_compound: bool) -> String {
    let base = match kind_tag {
        "hole" => "Hole",
        "pocket" => "Pocket",
        "through_cutout" | "cutout" => "Cutout",
        "open_slot" | "slot" => "Slot",
        "raised_boss" | "boss" => "Boss",
        "edge_break" => "Edge Break",
        "internal_fillet" => "Fillet",
        "contoured_surface_3d" => "3D Surface",
        "turned_profile_segment" | "turned_segment" => "Turned Profile",
        "secondary_turn_mill" => "Turn-Mill Feature",
        "sheet_panel" => "Sheet Panel",
        "sheet_bend" => "Bend",
        _ => "Feature",
    };
    if is_compound {
        format!("Complex {base}")
    } else {
        base.to_string()
    }
}

fn fmt_dim(val: f64) -> String {
    let rounded = (val * 100.0).round() / 100.0;
    let clean = if rounded == 0.0 { 0.0 } else { rounded };
    let s = format!("{clean:.2}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

fn round_vec3(v: [f64; 3]) -> [f64; 3] {
    [round3(v[0]), round3(v[1]), round3(v[2])]
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::Value;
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
    fn six_hole_linear_grid_emits_exact_phase4_json_contract() {
        let base = make_box([0.0, 0.0, 0.0], [100.0, 60.0, 20.0]).unwrap();
        let raised_wall = make_box([0.0, 0.0, 18.0], [12.0, 26.0, 27.0]).unwrap();
        let mut part = union_solid(base, raised_wall);

        for &x in &[18.0, 50.0, 82.0] {
            for &y in &[15.0, 45.0] {
                let drill = make_cylinder([x, y, -2.0], 3.0, 24.0).unwrap();
                part = subtract_solid(part, drill);
            }
        }

        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let groups = model.feature_pattern_groups();
        let hole_group = groups
            .iter()
            .find(|g| g.kind == "hole")
            .expect("hole pattern group");

        assert_eq!(hole_group.label, "Ø6 mm Hole");
        assert_eq!(hole_group.kind, "hole");
        assert!(!hole_group.is_compound);
        assert_eq!(hole_group.pattern_kind, "linear_grid");
        assert_eq!(hole_group.instance_count, 6);
        assert_eq!(hole_group.mirrored_count, 0);
        assert_eq!(hole_group.obstructed_count, 1);
        assert_eq!(hole_group.feature_ids.len(), 6);
        assert!(hole_group.face_ids.len() >= 6);
        assert_eq!(hole_group.placements.len(), 6);

        // Verify exact Phase 4 JSON keys (#332).
        let json_val = serde_json::to_value(hole_group).expect("serialize");
        let obj = json_val.as_object().expect("group object");
        for required_key in [
            "prototype_id",
            "label",
            "kind",
            "is_compound",
            "pattern_kind",
            "pattern_details",
            "instance_count",
            "mirrored_count",
            "obstructed_count",
            "feature_ids",
            "face_ids",
            "placements",
        ] {
            assert!(
                obj.contains_key(required_key),
                "missing required contract key '{required_key}': {json_val}"
            );
        }

        let details = obj["pattern_details"]
            .as_object()
            .expect("linear_grid pattern_details");
        let rows = details["rows"].as_u64().expect("rows");
        let cols = details["cols"].as_u64().expect("cols");
        assert_eq!(rows * cols, 6);
        assert!(details["pitch_x_mm"].as_f64().is_some());
        assert!(details["pitch_y_mm"].as_f64().is_some());
        assert!(!details.contains_key("radius_mm"));
        assert!(!details.contains_key("symmetry_plane_index"));

        let placements = obj["placements"].as_array().expect("placements array");
        let obstructed: Vec<&Value> = placements
            .iter()
            .filter(|pl| pl["local_clearance"]["is_clear"] == Value::Bool(false))
            .collect();
        assert_eq!(obstructed.len(), 1);
        let lc = obstructed[0]["local_clearance"].as_object().unwrap();
        assert!(lc["min_neighbor_clearance_mm"].as_f64().is_some());
        assert!(!lc["obstructing_face_ids"].as_array().unwrap().is_empty());
        assert!(!lc["notes"].as_array().unwrap().is_empty());
    }

    #[test]
    fn mirrored_compound_pockets_emit_exact_phase4_json_contract() {
        let mut part = make_box([-70.0, -40.0, 0.0], [140.0, 80.0, 30.0]).unwrap();
        let left_pocket = make_rounded_pocket_cutter(-35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
        let right_pocket = make_rounded_pocket_cutter(35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
        part = subtract_solid(part, left_pocket);
        part = subtract_solid(part, right_pocket);

        for &(hx, hy) in &[(-43.0, 6.0), (-28.0, -8.0), (43.0, 6.0), (28.0, -8.0)] {
            let hole = make_cylinder([hx, hy, -2.0], 2.5, 22.0).unwrap();
            part = subtract_solid(part, hole);
        }

        let model = MfgPartModel::from_body(&part).expect("MfgPartModel");
        let groups = model.feature_pattern_groups();
        let pocket_group = groups
            .iter()
            .find(|g| g.kind == "pocket" && g.is_compound)
            .expect("compound mirrored pocket pattern group");

        assert_eq!(pocket_group.label, "Complex Pocket");
        assert_eq!(pocket_group.pattern_kind, "mirror_pair");
        assert_eq!(pocket_group.instance_count, 2);
        assert_eq!(pocket_group.mirrored_count, 1);
        assert_eq!(pocket_group.obstructed_count, 0);
        assert_eq!(pocket_group.feature_ids.len(), 2);
        assert!(!pocket_group.face_ids.is_empty());
        assert_eq!(pocket_group.placements.len(), 2);
        assert!(!pocket_group.placements[0].is_mirrored);
        assert!(pocket_group.placements[1].is_mirrored);
        assert_eq!(pocket_group.placements[0].member_feature_ids.len(), 7);
        assert_eq!(pocket_group.placements[1].member_feature_ids.len(), 7);

        let json_val = serde_json::to_value(pocket_group).expect("serialize");
        let details = json_val["pattern_details"]
            .as_object()
            .expect("mirror_pair pattern_details");
        assert!(details["symmetry_plane_index"].as_u64().is_some());
        assert!(!details.contains_key("rows"));
    }

    #[test]
    fn pattern_details_mapping_covers_all_variants() {
        assert_eq!(
            FeaturePatternDetailsSummary::from_pattern_kind(&PatternKind::Single),
            ("single", None)
        );

        let (kind, details) = FeaturePatternDetailsSummary::from_pattern_kind(
            &PatternKind::BoltCircle {
                count: 6,
                radius_mm: 25.0,
                center_mm: [0.0, 0.0, 10.0],
            },
        );
        assert_eq!(kind, "bolt_circle");
        let val = serde_json::to_value(details.unwrap()).unwrap();
        assert_eq!(val["count"], 6);
        assert_eq!(val["radius_mm"], 25.0);
        assert_eq!(val["center_mm"], serde_json::json!([0.0, 0.0, 10.0]));

        let (kind, details) =
            FeaturePatternDetailsSummary::from_pattern_kind(&PatternKind::Repeated { count: 4 });
        assert_eq!(kind, "repeated");
        let val = serde_json::to_value(details.unwrap()).unwrap();
        assert_eq!(val, serde_json::json!({ "count": 4 }));
    }
}
