//! Pure-Rust SolidCore unit tests for `d2o-mfg-model` (zero external STEP fixtures required).

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use solidcore_ops::affine::{rotation, translation};
use solidcore_ops::boolean::{boolean, BooleanOp};
use solidcore_ops::{make_box, make_cylinder, Body};

use crate::math::det_3x3;
use crate::tier1::{
    DevelopableVerdict, FeatureRelationKind, MfgFeatureKind, PatternKind, SecondaryTurnMillKind,
    SymmetryLinkKind,
};
use crate::MfgPartModel;

fn union_solid(a: Body, b: Body) -> Body {
    boolean(a, b, BooleanOp::Union)
        .expect("boolean union failed")
        .expect("boolean union produced empty body")
}

fn subtract_solid(a: Body, b: Body) -> Body {
    boolean(a, b, BooleanOp::Subtract)
        .expect("boolean subtract failed")
        .expect("boolean subtract produced empty body")
}

/// Build a rounded-corner rectangular pocket cutter (`width x depth_y`, corner radius `r`, `z in [z0, z1]`)
/// from pure SolidCore primitives so corner fillets are exact analytic cylinders.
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

/// Test 1 (Rajesh's exact example!):
/// Solid block with 6 identical Ø6 mm through-holes in a 2x3 linear grid, with 1 hole
/// positioned tightly next to a 25 mm tall raised wall/step while the other 5 sit in the open.
///
/// Proves:
/// - 1 single `Hole` `FeaturePrototype` with 6 `FeaturePlacement`s
/// - `PatternKind::LinearGrid` (2x3) detected
/// - Independent per-placement local clearance against `SharedTessAndBvh`:
///   5 placements `is_clear == true`, 1 placement `is_clear == false` with obstructing wall FaceId!
#[test]
fn test1_six_identical_holes_linear_grid_with_independent_local_clearance() {
    let base = make_box([0.0, 0.0, 0.0], [100.0, 60.0, 20.0]).unwrap();
    // Localized raised wall/lug right beside hole (18, 15) only!
    let raised_wall = make_box([0.0, 0.0, 18.0], [12.0, 26.0, 27.0]).unwrap();
    let mut part = union_solid(base, raised_wall);

    let xs = [18.0, 50.0, 82.0];
    let ys = [15.0, 45.0];
    for &x in &xs {
        for &y in &ys {
            let drill = make_cylinder([x, y, -2.0], 3.0, 24.0).unwrap();
            part = subtract_solid(part, drill);
        }
    }

    let model = MfgPartModel::from_body(&part).expect("MfgPartModel::from_body failed");
    assert!(model.mass_and_frame().valid_solid);
    assert!(model.mass_and_frame().volume_mm3 > 0.0);

    // Lazy tiering check: nothing in Tier 1 or BVH computed until requested.
    assert!(!model.is_feature_graph_computed());
    assert!(!model.is_bvh_computed());

    let graph = model.feature_graph();
    let holes: Vec<_> = graph
        .features
        .iter()
        .filter(|f| matches!(f.kind, MfgFeatureKind::Hole(_)))
        .collect();
    assert_eq!(holes.len(), 6, "expected 6 recognized holes, got {}", holes.len());
    for h in &holes {
        if let MfgFeatureKind::Hole(info) = &h.kind {
            assert!((info.diameter_mm - 6.0).abs() < 0.05);
            assert!((info.depth_mm - 20.0).abs() < 0.1);
            assert!(info.is_through);
        }
    }

    let dedup = model.feature_dedup();
    assert!(model.is_bvh_computed(), "feature_dedup should lazily build SharedTessAndBvh");

    let hole_protos: Vec<_> = dedup.prototypes_of_kind("hole").collect();
    assert_eq!(
        hole_protos.len(),
        1,
        "all 6 identical holes must collapse into 1 prototype, got {:?}",
        hole_protos
    );
    let proto = hole_protos[0];
    assert!(!proto.is_compound);
    assert_eq!(proto.placements.len(), 6);

    match proto.pattern {
        PatternKind::LinearGrid {
            rows,
            cols,
            pitch_x_mm,
            pitch_y_mm,
        } => {
            assert_eq!(rows * cols, 6);
            assert!((rows == 2 && cols == 3) || (rows == 3 && cols == 2));
            let mut pitches = [pitch_x_mm, pitch_y_mm];
            pitches.sort_by(f64::total_cmp);
            assert!((pitches[0] - 30.0).abs() < 0.2, "expected 30 mm pitch, got {pitches:?}");
            assert!((pitches[1] - 32.0).abs() < 0.2, "expected 32 mm pitch, got {pitches:?}");
        }
        ref other => panic!("expected LinearGrid(2x3), got {other:?}"),
    }

    // Independent per-placement local clearance check:
    // Hole at (18, 15) has only 3.0 mm radial clearance to raised wall at x=12 -> NOT clear!
    // The other 5 holes sit far from the wall -> CLEAR!
    let clear_count = proto
        .placements
        .iter()
        .filter(|p| p.local_clearance.is_clear)
        .count();
    let blocked: Vec<_> = proto
        .placements
        .iter()
        .filter(|p| !p.local_clearance.is_clear)
        .collect();
    assert_eq!(clear_count, 5, "expected 5 open holes clear, got {clear_count}");
    assert_eq!(blocked.len(), 1, "expected exactly 1 obstructed hole next to wall");
    let near_wall = blocked[0];
    assert!(
        (near_wall.anchor_mm[0] - 18.0).abs() < 0.5 && (near_wall.anchor_mm[1] - 15.0).abs() < 0.5,
        "wrong hole flagged obstructed: {:?}",
        near_wall.anchor_mm
    );
    assert!(!near_wall.local_clearance.obstructing_face_ids.is_empty());
    let clearance = near_wall
        .local_clearance
        .min_neighbor_clearance_mm
        .expect("obstructed hole must report exact neighbor clearance");
    assert!(
        (clearance - 3.0).abs() < 0.5,
        "expected ~3.0 mm radial clearance to wall, got {clearance:.3} mm"
    );
}

/// Test 2 (Complex Compound + Mirror Deduplication):
/// Symmetric block with 2 mirrored complex pockets (each having floor + 4 planar walls +
/// 4 R5.0 corner fillets + 2 asymmetric Ø5.0 M6 tap-drill floor holes).
///
/// Proves:
/// - `SymmetryMap` detects the exact global `x = 0` mirror plane & mirrored face pairs
/// - `FeatureGraph` emits `Contains` edges (`Pocket -> FloorHoles` and `Pocket -> InternalFillets`)
///   and `DatumSymmetryPattern { Mirrored }` between the two pockets
/// - `FeatureDeduplication` collapses both complex compound clusters into **1 compound Prototype**
///   with **2 placements (`is_mirrored: false` and `is_mirrored: true`)** and `PatternKind::MirrorPair`!
#[test]
fn test2_mirrored_compound_pockets_with_fillets_and_floor_holes() {
    let mut part = make_box([-70.0, -40.0, 0.0], [140.0, 80.0, 30.0]).unwrap();

    // Cut 2 mirrored rounded-corner pockets (depth 15 mm, R5.0 internal corner fillets).
    let left_pocket = make_rounded_pocket_cutter(-35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
    let right_pocket = make_rounded_pocket_cutter(35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
    part = subtract_solid(part, left_pocket);
    part = subtract_solid(part, right_pocket);

    // Cut 2 chiral/asymmetric Ø5.0 mm (M6 tap drill) through-holes inside each pocket floor,
    // mirrored across x = 0 so Left and Right pockets have opposite handedness!
    for &(hx, hy) in &[(-43.0, 6.0), (-28.0, -8.0), (43.0, 6.0), (28.0, -8.0)] {
        let hole = make_cylinder([hx, hy, -2.0], 2.5, 22.0).unwrap();
        part = subtract_solid(part, hole);
    }

    let model = MfgPartModel::from_body(&part).expect("MfgPartModel::from_body failed");

    // 1. Verify Tier 0 SymmetryMap detects the exact global x = 0 mirror plane.
    let sym = model.symmetry();
    assert!(
        sym.has_global_mirror_symmetry(),
        "expected global x=0 symmetry plane"
    );
    let x_plane = sym
        .planes
        .iter()
        .find(|p| p.normal[0].abs() > 0.999)
        .expect("missing x=0 mirror plane in SymmetryMap");
    assert!(x_plane.origin[0].abs() < 0.05);
    assert!(x_plane.max_face_error_mm < 0.05);
    assert!(
        !x_plane.mirrored_pairs.is_empty(),
        "expected mirrored face pairs across x=0"
    );

    // 2. Verify Tier 1 FeatureGraph recognizes pockets, corner fillets, floor holes, and Contains edges.
    let graph = model.feature_graph();
    let pockets: Vec<_> = graph
        .features
        .iter()
        .filter(|f| matches!(f.kind, MfgFeatureKind::Pocket(_)))
        .collect();
    let holes: Vec<_> = graph
        .features
        .iter()
        .filter(|f| matches!(f.kind, MfgFeatureKind::Hole(_)))
        .collect();
    let fillets: Vec<_> = graph
        .features
        .iter()
        .filter(|f| matches!(f.kind, MfgFeatureKind::InternalFillet(_)))
        .collect();

    assert_eq!(pockets.len(), 2, "expected 2 pockets, got {}", pockets.len());
    assert_eq!(holes.len(), 4, "expected 4 floor holes, got {}", holes.len());
    assert_eq!(fillets.len(), 8, "expected 8 R5 corner fillets, got {}", fillets.len());

    for p in &pockets {
        let children = graph.children_of(p.id);
        let child_holes = children
            .iter()
            .filter(|&&cid| matches!(graph.feature(cid).kind, MfgFeatureKind::Hole(_)))
            .count();
        let child_fillets = children
            .iter()
            .filter(|&&cid| matches!(graph.feature(cid).kind, MfgFeatureKind::InternalFillet(_)))
            .count();
        assert_eq!(child_holes, 2, "each pocket must Contain 2 floor holes");
        assert_eq!(child_fillets, 4, "each pocket must Contain 4 corner fillets");
    }

    // Verify DatumSymmetryPattern { Mirrored } edge exists between the 2 pockets.
    let has_mirror_rel = graph.symmetry_relations().any(|r| {
        matches!(
            r.kind,
            FeatureRelationKind::DatumSymmetryPattern {
                pattern_kind: SymmetryLinkKind::Mirrored { .. }
            }
        ) && ((r.from == pockets[0].id && r.to == pockets[1].id)
            || (r.from == pockets[1].id && r.to == pockets[0].id))
    });
    assert!(has_mirror_rel, "expected Mirrored DatumSymmetryPattern edge between pockets");

    // 3. Verify compound + mirror deduplication collapses both clusters into 1 compound prototype!
    let dedup = model.feature_dedup();
    let compound_protos: Vec<_> = dedup.compound_prototypes().collect();
    assert_eq!(
        compound_protos.len(),
        1,
        "2 mirrored complex pockets must collapse into 1 compound prototype, got {:?}",
        compound_protos
    );
    let cproto = compound_protos[0];
    assert!(cproto.is_compound);
    assert_eq!(cproto.kind_tag, "pocket");
    assert_eq!(cproto.placements.len(), 2);
    assert!(matches!(cproto.pattern, PatternKind::MirrorPair { .. }));

    // Placement 0 is canonical (not mirrored); Placement 1 is mirrored (det < 0)!
    assert!(!cproto.placements[0].is_mirrored);
    assert!(cproto.placements[1].is_mirrored);
    assert!(
        det_3x3(&cproto.placements[1].transform) < -0.99,
        "mirrored placement transform must have det = -1"
    );
    assert_eq!(
        cproto.placements[0].member_feature_ids.len(),
        7,
        "compound placement should include 1 pocket + 4 fillets + 2 floor holes"
    );
    assert_eq!(cproto.placements[1].member_feature_ids.len(), 7);
}

/// Test 3 (Turn-then-Mill Shaft):
/// Stepped coaxial shaft (Ø32, Ø24, Ø16) with an axial Ø10 blind bore, interrupted on the Ø24
/// journal by 2 opposing milled wrench flats (20 mm A/F) and a Ø6 cross-drilled through-hole.
///
/// Proves:
/// - `CoaxialAtlas` clusters all concentric OD/ID surfaces onto 1 primary turning axis (`+Z`)
///   and merges the 2 interrupted Ø24 cylindrical arcs into 1 unified radius bucket (`is_interrupted == true`)
/// - `FeatureGraph` emits `TurnedProfileSegment`, `SecondaryTurnMillFeature` (`WrenchFlat` + `CrossHole`),
///   and `Intersects` edges linking the interrupted Ø24 journal to the wrench flats & cross-hole!
#[test]
fn test3_turn_then_mill_shaft_coaxial_atlas_and_intersects_edges() {
    let s1 = make_cylinder([0.0, 0.0, 0.0], 16.0, 40.0).unwrap();
    let s2 = make_cylinder([0.0, 0.0, 38.0], 12.0, 44.0).unwrap();
    let s3 = make_cylinder([0.0, 0.0, 80.0], 8.0, 30.0).unwrap();
    let mut shaft = union_solid(union_solid(s1, s2), s3);

    // Axial blind bore Ø10 mm (z = 65..110).
    let bore = make_cylinder([0.0, 0.0, 65.0], 5.0, 47.0).unwrap();
    shaft = subtract_solid(shaft, bore);

    // 2 opposing wrench flats (20 mm A/F, z = 40..83) slicing the Ø24 journal (z=40..82) cleanly into 2 split arcs.
    let flat_pos_x = make_box([10.0, -20.0, 40.0], [10.0, 40.0, 43.0]).unwrap();
    let flat_neg_x = make_box([-20.0, -20.0, 40.0], [10.0, 40.0, 43.0]).unwrap();
    shaft = subtract_solid(shaft, flat_pos_x);
    shaft = subtract_solid(shaft, flat_neg_x);

    // Cross-drilled through-hole Ø6 mm along Y at z = 60 through the Ø24 journal.
    let xhole = make_cylinder([0.0, 0.0, -20.0], 3.0, 40.0).unwrap();
    let rot_x = rotation([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], FRAC_PI_2).unwrap();
    let shift_z = translation([0.0, 0.0, 60.0]).unwrap();
    xhole.transform(&rot_x).unwrap();
    xhole.transform(&shift_z).unwrap();
    shaft = subtract_solid(shaft, xhole);

    let model = MfgPartModel::from_body(&shaft).expect("MfgPartModel::from_body failed");

    // 1. CoaxialAtlas proves 1 primary turning axis (+Z) merging interrupted Ø24 arcs!
    let atlas = model.coaxial_atlas();
    let primary = atlas
        .primary_turning_axis()
        .expect("shaft must have a primary turning axis");
    assert!(
        primary.direction[2].abs() > 0.999,
        "primary turning axis must align with Z, got {:?}",
        primary.direction
    );
    assert!(
        primary.coaxial_area_fraction > 0.50,
        "expected > 50% coaxial area fraction, got {:.3}",
        primary.coaxial_area_fraction
    );

    let journal_24 = primary
        .radius_buckets
        .iter()
        .find(|b| (b.radius_mm - 12.0).abs() < 0.05)
        .expect("missing Ø24 (R12) coaxial radius bucket");
    assert!(
        journal_24.face_ids.len() >= 2 && journal_24.is_interrupted,
        "interrupted Ø24 journal arcs must merge into 1 interrupted bucket: {journal_24:?}"
    );

    // 2. FeatureGraph emits TurnedProfileSegment, WrenchFlat, CrossHole, and Intersects edges!
    let graph = model.feature_graph();
    let turned_24 = graph
        .features
        .iter()
        .find(|f| {
            matches!(
                &f.kind,
                MfgFeatureKind::TurnedProfileSegment(s)
                    if !s.is_internal && (s.diameter_mm - 24.0).abs() < 0.1 && s.is_interrupted
            )
        })
        .expect("expected interrupted Ø24 TurnedProfileSegment");

    let flats: Vec<_> = graph
        .features
        .iter()
        .filter(|f| {
            matches!(
                &f.kind,
                MfgFeatureKind::SecondaryTurnMillFeature(s)
                    if s.secondary_kind == SecondaryTurnMillKind::WrenchFlat
            )
        })
        .collect();
    assert_eq!(flats.len(), 2, "expected 2 wrench flats, got {}", flats.len());

    let xholes: Vec<_> = graph
        .features
        .iter()
        .filter(|f| {
            matches!(
                &f.kind,
                MfgFeatureKind::SecondaryTurnMillFeature(s)
                    if s.secondary_kind == SecondaryTurnMillKind::CrossHole
            )
        })
        .collect();
    assert_eq!(xholes.len(), 1, "expected 1 cross-hole, got {}", xholes.len());

    let intersecting = graph.intersecting(turned_24.id);
    for flat in &flats {
        assert!(
            intersecting.contains(&flat.id),
            "expected Intersects edge between Ø24 journal and {}",
            flat.label
        );
    }
    assert!(
        intersecting.contains(&xholes[0].id),
        "expected Intersects edge between Ø24 journal and cross-hole"
    );
    assert!(
        graph.intersects_relations().count() >= 3,
        "expected at least 3 Intersects relations on turn-mill shaft"
    );
}

/// Test 4 (Thin Sheet Plate with Holes + Lazy Tier Verification):
/// 2.0 mm thick plate (`120 x 80 x 2.0 mm`) with 2 x Ø6.5 mm clearance holes and
/// 2 x Ø5.0 mm M6 tap-drill holes.
///
/// Proves:
/// - `SheetWallGraph` extracts exact `dominant_thickness_mm = 2.0`, `FlatCut`, `panels.len() == 1`
/// - `FeatureGraph` extracts `SheetPanel` + 4 `Hole` features (with M6 tap-drill tag) + `Contains`
/// - Lazy execution: `SharedTessAndBvh::bvh` is NEVER built (`!model.is_bvh_computed()`)!
#[test]
fn test4_thin_sheet_plate_extracts_thickness_and_holes_lazily_without_bvh() {
    let mut plate = make_box([0.0, 0.0, 0.0], [120.0, 80.0, 2.0]).unwrap();
    // 2 x Ø6.5 mm mounting holes
    for &(hx, hy) in &[(15.0, 15.0), (105.0, 15.0)] {
        let cyl = make_cylinder([hx, hy, -1.0], 3.25, 4.0).unwrap();
        plate = subtract_solid(plate, cyl);
    }
    // 2 x Ø5.0 mm M6 tap-drill holes
    for &(hx, hy) in &[(15.0, 65.0), (105.0, 65.0)] {
        let cyl = make_cylinder([hx, hy, -1.0], 2.5, 4.0).unwrap();
        plate = subtract_solid(plate, cyl);
    }

    // Also prove zero-copy `MfgPartModel::from_brep(Arc<Brep>)` keeps identical Arc pointer!
    let (record, _order) = plate.to_record().unwrap();
    let brep_arc = Arc::new(record);
    let model = MfgPartModel::from_brep(Arc::clone(&brep_arc)).expect("from_brep failed");
    assert!(Arc::ptr_eq(model.brep(), &brep_arc));

    assert!(!model.is_sheet_computed());
    assert!(!model.is_feature_graph_computed());
    assert!(!model.is_bvh_computed());

    let sheet = model
        .sheet_wall_graph()
        .expect("thin 2mm plate must produce SheetWallGraph");
    assert!((sheet.dominant_thickness_mm - 2.0).abs() < 0.02);
    assert!(sheet.thickness_coverage_ratio > 0.85);
    assert_eq!(sheet.verdict, DevelopableVerdict::FlatCut);
    assert_eq!(sheet.panels.len(), 1);
    assert!(sheet.bends.is_empty());

    let graph = model.feature_graph();
    let panels = graph
        .features
        .iter()
        .filter(|f| matches!(f.kind, MfgFeatureKind::SheetPanel(_)))
        .count();
    let holes: Vec<_> = graph
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            MfgFeatureKind::Hole(h) => Some(h),
            _ => None,
        })
        .collect();
    assert_eq!(panels, 1);
    assert_eq!(holes.len(), 4);
    let m6_count = holes
        .iter()
        .filter(|h| h.tap_drill_candidate.as_deref() == Some("M6"))
        .count();
    assert_eq!(m6_count, 2, "expected 2 M6 tap-drill candidates (Ø5.0 mm)");

    // Crucial lazy-tier check: BVH and milling clearance were NEVER built!
    assert!(
        !model.is_bvh_computed(),
        "SheetWallGraph + FeatureGraph must NOT build BVH lazily"
    );
    assert!(!model.is_feature_dedup_computed());
}

/// Test 5 (Bent Sheet-Metal L-Bracket using `solidcore_ops::face_pair::facing_cylinders`):
/// 2.0 mm thick 90° L-bracket (two flat panels joined by an exact R2.0 inner / R4.0 outer
/// quarter-cylinder bend).
///
/// Proves `SheetWallGraph` extracts `DevelopableVerdict::BentSheet`, `dominant_thickness_mm = 2.0`,
/// `panels.len() == 2`, and `bends.len() == 1` (`R_in = 2.0`, `R_out = 4.0`, `angle ≈ 90°`).
#[test]
fn test5_bent_sheet_bracket_concentric_bend_detection() {
    // Bend axis along Y at (x = 4.0, z = 4.0), quarter-arc in x in [0, 4], z in [0, 4]:
    // Outer radius = 4.0, inner radius = 2.0 -> thickness = 2.0 mm!
    let outer_cyl = make_cylinder([0.0, 0.0, 0.0], 4.0, 50.0).unwrap();
    let inner_cyl = make_cylinder([0.0, 0.0, -1.0], 2.0, 52.0).unwrap();
    let tube = subtract_solid(outer_cyl, inner_cyl);
    // Keep only the quadrant x <= 0, y >= 0 so after -90 deg X-rotation it lands in dx <= 0, dz <= 0!
    let quad_clip = make_box([-5.0, 0.0, -1.0], [5.0, 5.0, 52.0]).unwrap();
    let quarter = boolean(tube, quad_clip, BooleanOp::Intersect)
        .unwrap()
        .unwrap();
    // Rotate -90 deg about X so cylinder axis (+Z) becomes +Y, and translate axis to (x=4, z=4).
    let rot = rotation([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], -FRAC_PI_2).unwrap();
    let shift = translation([4.0, 0.0, 4.0]).unwrap();
    quarter.transform(&rot).unwrap();
    quarter.transform(&shift).unwrap();

    // Horizontal bottom flange: x in [4, 44], y in [0, 50], z in [0, 2]
    let bottom_flange = make_box([4.0, 0.0, 0.0], [40.0, 50.0, 2.0]).unwrap();
    // Vertical left flange: x in [0, 2], y in [0, 50], z in [4, 34]
    let vertical_flange = make_box([0.0, 0.0, 4.0], [2.0, 50.0, 30.0]).unwrap();

    let bracket = union_solid(union_solid(quarter, bottom_flange), vertical_flange);
    let model = MfgPartModel::from_body(&bracket).expect("MfgPartModel::from_body failed");

    let sheet = model
        .sheet_wall_graph()
        .expect("90 deg L-bracket must produce SheetWallGraph");
    assert_eq!(sheet.verdict, DevelopableVerdict::BentSheet);
    assert!((sheet.dominant_thickness_mm - 2.0).abs() < 0.02);
    assert_eq!(sheet.panels.len(), 2, "expected 2 flat panels");
    assert_eq!(sheet.bends.len(), 1, "expected 1 concentric 90 deg bend");
    assert!((sheet.bends[0].inner_radius_mm - 2.0).abs() < 0.05);
    assert!((sheet.bends[0].outer_radius_mm - 4.0).abs() < 0.05);
    assert!((sheet.bends[0].angle_deg - 90.0).abs() < 1.0);
    assert!(!model.is_bvh_computed());
}

#[test]
fn test6_milled_plate_extracts_pocket_through_cutout_and_outer_profile() {
    // 12 mm milled plate (SheetWallGraph reports FlatCut because thickness <= 20 mm)
    // with one blind rectangular pocket AND one non-circular rectangular through-cutout.
    let mut plate = make_box([0.0, 0.0, 0.0], [120.0, 100.0, 12.0]).unwrap();
    let pocket = make_box([15.0, 15.0, 8.0], [35.0, 30.0, 6.0]).unwrap();
    plate = subtract_solid(plate, pocket);
    let cutout = make_box([70.0, 25.0, -2.0], [30.0, 50.0, 16.0]).unwrap();
    plate = subtract_solid(plate, cutout);

    let model = MfgPartModel::from_body(&plate).expect("MfgPartModel::from_body failed");
    let graph = model.feature_graph();
    let pockets = graph
        .features
        .iter()
        .filter(|f| matches!(f.kind, MfgFeatureKind::Pocket(_)))
        .count();
    let cutouts = graph
        .features
        .iter()
        .filter(|f| matches!(f.kind, MfgFeatureKind::ThroughCutout(_)))
        .count();
    assert!(pockets >= 1, "expected blind pocket on 12mm milled plate");
    assert!(cutouts >= 1, "expected rectangular through cutout on 12mm milled plate");

    let bridge = model.clearnc_bridge();
    assert!(
        bridge.contours.iter().any(|c| c.kind == "pocket"),
        "clearnc_bridge should emit pocket contour"
    );
    assert!(
        bridge.contours.iter().any(|c| c.kind == "through_cutout"),
        "clearnc_bridge should emit through_cutout contour"
    );
    assert!(
        bridge.contours.iter().any(|c| c.kind == "outer_profile"),
        "clearnc_bridge should emit outer_profile contour"
    );
}
