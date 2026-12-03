//! Machining feature detection and coverage summary from TurningProfile.
//! Ported 1:1 from `lathe_cam/features.py`.

use sc_py::{IndexMap, JsonMap, Value};

use crate::models::{FeatureLifecycle, MachiningFeature, SegmentKind, Side, TurningProfile};

pub const SUPPORTED_KINDS: [&str; 9] = [
    "face",
    "od_cylinder",
    "id_cylinder",
    "bore",
    "groove",
    "undercut",
    "cone",
    "chamfer",
    "fillet",
];

// Recognized but not first-class strategy yet
pub const CONDITIONAL_KINDS: [&str; 1] = ["unknown"];

// py: lathe_cam/features.py::detect_machining_features @ 629703c52e9c
pub fn detect_machining_features(profile: &TurningProfile) -> Vec<MachiningFeature> {
    let mut features: Vec<MachiningFeature> = Vec::new();
    for (index, segment) in profile.segments.iter().enumerate() {
        let kind = segment.kind.as_str();
        let feature_kind = if kind == SegmentKind::CYLINDER.as_str() {
            if segment.side == Side::OD.as_str() {
                "od_cylinder"
            } else {
                "id_cylinder"
            }
        } else if kind == SegmentKind::CHAMFER.as_str() {
            "chamfer"
        } else if kind == SegmentKind::FILLET.as_str() {
            "fillet"
        } else if kind == SegmentKind::GROOVE.as_str() {
            "groove"
        } else if kind == SegmentKind::UNDERCUT.as_str() {
            "undercut"
        } else if kind == SegmentKind::FACE.as_str() {
            "face"
        } else if kind == SegmentKind::CONE.as_str() {
            "cone"
        } else if kind == SegmentKind::UNKNOWN.as_str() {
            "unknown"
        } else {
            kind
        };

        let diameter = segment.r0_mm + segment.r1_mm;
        let status = if SUPPORTED_KINDS.contains(&feature_kind) {
            FeatureLifecycle::SUPPORTED.as_str()
        } else if CONDITIONAL_KINDS.contains(&feature_kind) {
            FeatureLifecycle::UNRESOLVED.as_str()
        } else {
            FeatureLifecycle::UNSUPPORTED.as_str()
        };

        let mut metadata = JsonMap::new();
        metadata.insert(
            "notes".to_string(),
            Value::Array(segment.notes.iter().cloned().map(Value::String).collect()),
        );
        features.push(MachiningFeature {
            feature_id: format!("F{}", index + 1),
            kind: feature_kind.to_string(),
            side: segment.side.clone(),
            z0_mm: segment.z0_mm,
            z1_mm: segment.z1_mm,
            diameter_mm: Some(diameter),
            depth_mm: None,
            width_mm: if matches!(feature_kind, "groove" | "undercut") {
                Some(segment.length_mm())
            } else {
                None
            },
            segment_indices: vec![index as i64],
            source_face_ids: segment.face_ids.clone(),
            status: status.to_string(),
            metadata,
        });
    }

    let mut f0_meta = JsonMap::new();
    f0_meta.insert("synthetic".to_string(), Value::Bool(true));
    features.insert(
        0,
        MachiningFeature {
            feature_id: "F0".to_string(),
            kind: "face".to_string(),
            side: Side::OD.as_str().to_string(),
            z0_mm: profile.z_max_mm,
            z1_mm: profile.z_max_mm,
            diameter_mm: Some(profile.max_od_mm),
            depth_mm: None,
            width_mm: None,
            segment_indices: Vec::new(),
            source_face_ids: Vec::new(),
            status: FeatureLifecycle::SUPPORTED.as_str().to_string(),
            metadata: f0_meta,
        },
    );

    if profile.has_bore {
        let seg_indices: Vec<i64> = profile
            .segments
            .iter()
            .enumerate()
            .filter_map(|(i, seg)| {
                if seg.side == Side::ID.as_str() {
                    Some(i as i64)
                } else {
                    None
                }
            })
            .collect();
        let src_faces: Vec<i64> = profile
            .segments
            .iter()
            .filter(|seg| seg.side == Side::ID.as_str())
            .flat_map(|seg| seg.face_ids.iter().copied())
            .collect();
        features.push(MachiningFeature {
            feature_id: "FBORE".to_string(),
            kind: "bore".to_string(),
            side: Side::ID.as_str().to_string(),
            z0_mm: profile.z_min_mm,
            z1_mm: profile.z_max_mm,
            diameter_mm: Some(profile.max_id_mm),
            depth_mm: Some(profile.overall_length_mm),
            width_mm: None,
            segment_indices: seg_indices,
            source_face_ids: src_faces,
            status: FeatureLifecycle::SUPPORTED.as_str().to_string(),
            metadata: JsonMap::new(),
        });
    }

    // Explicit ledger entries for manufacturing-excluded faces (never silent omit)
    for row in &profile.excluded_geometry {
        if row.category != "manufacturing" {
            continue;
        }
        let mut metadata = JsonMap::new();
        metadata.insert(
            "surface_type".to_string(),
            Value::String(row.surface_type.clone()),
        );
        metadata.insert("reason".to_string(), Value::String(row.reason.clone()));
        metadata.insert("area_mm2".to_string(), Value::from(row.area_mm2));
        metadata.insert("category".to_string(), Value::String(row.category.clone()));
        features.push(MachiningFeature {
            feature_id: format!("EXCL-{}", row.face_id),
            kind: "excluded_geometry".to_string(),
            side: Side::OD.as_str().to_string(),
            z0_mm: profile.z_min_mm,
            z1_mm: profile.z_max_mm,
            diameter_mm: None,
            depth_mm: None,
            width_mm: None,
            segment_indices: Vec::new(),
            source_face_ids: vec![row.face_id],
            status: FeatureLifecycle::UNSUPPORTED.as_str().to_string(),
            metadata,
        });
    }

    for row in &profile.unresolved_geometry {
        let mut metadata = JsonMap::new();
        metadata.insert(
            "surface_type".to_string(),
            Value::String(row.surface_type.clone()),
        );
        metadata.insert("reason".to_string(), Value::String(row.reason.clone()));
        metadata.insert("area_mm2".to_string(), Value::from(row.area_mm2));
        metadata.insert("category".to_string(), Value::String(row.category.clone()));
        features.push(MachiningFeature {
            feature_id: format!("UNRES-{}", row.face_id),
            kind: "unresolved_geometry".to_string(),
            side: Side::OD.as_str().to_string(),
            z0_mm: profile.z_min_mm,
            z1_mm: profile.z_max_mm,
            diameter_mm: None,
            depth_mm: None,
            width_mm: None,
            segment_indices: Vec::new(),
            source_face_ids: vec![row.face_id],
            status: FeatureLifecycle::UNRESOLVED.as_str().to_string(),
            metadata,
        });
    }
    features
}

// py: lathe_cam/features.py::feature_coverage_report @ 56abfb8c8dc6
pub fn feature_coverage_report(features: &[MachiningFeature]) -> JsonMap<String, Value> {
    let mut counts: IndexMap<String, i64> = IndexMap::new();
    for feature in features {
        *counts.entry(feature.status.clone()).or_insert(0) += 1;
    }
    let mut by_status = JsonMap::new();
    for (k, v) in counts {
        by_status.insert(k, Value::from(v));
    }
    let unsupported_ids: Vec<Value> = features
        .iter()
        .filter(|f| f.status == FeatureLifecycle::UNSUPPORTED.as_str())
        .map(|f| Value::String(f.feature_id.clone()))
        .collect();
    let unresolved_ids: Vec<Value> = features
        .iter()
        .filter(|f| f.status == FeatureLifecycle::UNRESOLVED.as_str())
        .map(|f| Value::String(f.feature_id.clone()))
        .collect();

    let mut out = JsonMap::new();
    out.insert("total".to_string(), Value::from(features.len() as i64));
    out.insert("by_status".to_string(), Value::Object(by_status));
    out.insert("unsupported_ids".to_string(), Value::Array(unsupported_ids));
    out.insert("unresolved_ids".to_string(), Value::Array(unresolved_ids));
    out
}
