//! Regression tests for circular flat sheet-metal blanks with non-circular through cutouts
//! (e.g. radial stadium vent slots, rectangular/keyway/obround cutouts) and protection against
//! false-positive `gear_teeth` on closed interior cutout rings while preserving real external
//! gears, internal gears/splines, sprockets, and 3D turned/turn-mill discs.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use sc_occ::solidcore_ops::boolean::{boolean, BooleanOp};
use sc_occ::solidcore_ops::sweep::{self, Curve as SweepCurve, DraftCorner};
use sc_occ::solidcore_ops::{make_box, make_cylinder, Body};
use sc_py::Value;

use crate::models::{ClassificationStatus, ProcessFamily};
use crate::process_routes::{build_process_routes, LASER_CUTTING, WIRE_EDM};

fn subtract(base: Body, tool: Body) -> Body {
    boolean(base, tool, BooleanOp::Subtract)
        .expect("boolean subtract ok")
        .expect("non-empty subtract result")
}

fn union(a: Body, b: Body) -> Body {
    boolean(a, b, BooleanOp::Union)
        .expect("boolean union ok")
        .expect("non-empty union result")
}

fn extrude_profile(curves: &[SweepCurve], height: f64) -> Body {
    sweep::extrude(
        curves,
        [0.0, 0.0, 1.0],
        height,
        0.0,
        DraftCorner::Curvature,
        true,
    )
    .expect("extrude profile")
}

fn body_to_brep(body: Body) -> Arc<solidcore_record::brep::Brep> {
    let (record, _order) = body.to_record().expect("to_record");
    Arc::new(record)
}

/// Build an extruded radial stadium (obround) slot tool solid spanning `z0 .. z0 + height`.
/// Total slot length = `(r_outer_center - r_inner_center) + 2 * half_width`, width = `2 * half_width`.
fn make_radial_stadium_slot_solid(
    r_inner_center: f64,
    r_outer_center: f64,
    half_width: f64,
    angle_rad: f64,
    z0: f64,
    height: f64,
) -> Body {
    let (s, c) = angle_rad.sin_cos();
    let er = [c, s];
    let et = [-s, c];

    let c_in = [r_inner_center * er[0], r_inner_center * er[1], z0];
    let c_out = [r_outer_center * er[0], r_outer_center * er[1], z0];

    let p1 = [c_in[0] - half_width * et[0], c_in[1] - half_width * et[1], z0];
    let p2 = [c_out[0] - half_width * et[0], c_out[1] - half_width * et[1], z0];
    let p3 = [c_out[0] + half_width * et[0], c_out[1] + half_width * et[1], z0];
    let p4 = [c_in[0] + half_width * et[0], c_in[1] + half_width * et[1], z0];

    let profile = vec![
        SweepCurve::Line { start: p1, end: p2 },
        SweepCurve::Arc {
            center: c_out,
            axis: [0.0, 0.0, 1.0],
            reference: [-et[0], -et[1], 0.0],
            radius: half_width,
            start: 0.0,
            end: PI,
        },
        SweepCurve::Line { start: p3, end: p4 },
        SweepCurve::Arc {
            center: c_in,
            axis: [0.0, 0.0, 1.0],
            reference: [et[0], et[1], 0.0],
            radius: half_width,
            start: 0.0,
            end: PI,
        },
    ];
    extrude_profile(&profile, height)
}

/// Build an extruded rectangular slot solid oriented radially at `angle_rad`.
fn make_radial_rect_slot_solid(
    r_inner: f64,
    r_outer: f64,
    half_width: f64,
    angle_rad: f64,
    z0: f64,
    height: f64,
) -> Body {
    let (s, c) = angle_rad.sin_cos();
    let er = [c, s];
    let et = [-s, c];
    let pt = |r: f64, t: f64| [r * er[0] + t * et[0], r * er[1] + t * et[1], z0];
    let p1 = pt(r_inner, -half_width);
    let p2 = pt(r_outer, -half_width);
    let p3 = pt(r_outer, half_width);
    let p4 = pt(r_inner, half_width);
    let profile = vec![
        SweepCurve::Line { start: p1, end: p2 },
        SweepCurve::Line { start: p2, end: p3 },
        SweepCurve::Line { start: p3, end: p4 },
        SweepCurve::Line { start: p4, end: p1 },
    ];
    extrude_profile(&profile, height)
}

/// Build a closed CCW gear/spline tooth profile with `teeth` trapezoidal teeth between
/// `r_root` and `r_tip` at `z = z0`, extruded along `+Z` by `height`.
fn make_toothed_cylinder_solid(
    teeth: usize,
    r_root: f64,
    r_tip: f64,
    z0: f64,
    height: f64,
) -> Body {
    let pitch = TAU / (teeth as f64);
    let mut profile: Vec<SweepCurve> = Vec::with_capacity(teeth * 4);
    for k in 0..teeth {
        let base = (k as f64) * pitch;
        let a0 = base;
        let a1 = base + 0.30 * pitch;
        let a2 = base + 0.42 * pitch;
        let a3 = base + 0.72 * pitch;
        let a4 = base + 0.84 * pitch;
        let a_next = base + pitch;

        let pt = |r: f64, a: f64| [r * a.cos(), r * a.sin(), z0];

        // Root arc: a0 -> a1
        profile.push(SweepCurve::Arc {
            center: [0.0, 0.0, z0],
            axis: [0.0, 0.0, 1.0],
            reference: [1.0, 0.0, 0.0],
            radius: r_root,
            start: a0,
            end: a1,
        });
        // Rising flank: (r_root, a1) -> (r_tip, a2)
        profile.push(SweepCurve::Line {
            start: pt(r_root, a1),
            end: pt(r_tip, a2),
        });
        // Tip arc: a2 -> a3
        profile.push(SweepCurve::Arc {
            center: [0.0, 0.0, z0],
            axis: [0.0, 0.0, 1.0],
            reference: [1.0, 0.0, 0.0],
            radius: r_tip,
            start: a2,
            end: a3,
        });
        // Falling flank: (r_tip, a3) -> (r_root, a4)
        profile.push(SweepCurve::Line {
            start: pt(r_tip, a3),
            end: pt(r_root, a4),
        });
        // Second root segment: a4 -> a_next
        profile.push(SweepCurve::Arc {
            center: [0.0, 0.0, z0],
            axis: [0.0, 0.0, 1.0],
            reference: [1.0, 0.0, 0.0],
            radius: r_root,
            start: a4,
            end: a_next,
        });
    }
    extrude_profile(&profile, height)
}

fn spin_gear_teeth(res: &crate::ClassificationResult) -> Vec<sc_py::JsonMap<String, Value>> {
    res.spin_test
        .as_ref()
        .and_then(Value::as_object)
        .and_then(|s| s.get("manufacturing_features"))
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_object().cloned())
                .filter(|f| f.get("kind").and_then(Value::as_str) == Some("gear_teeth"))
                .collect()
        })
        .unwrap_or_default()
}

fn edm_teeth(res: &crate::ClassificationResult) -> Vec<sc_py::JsonMap<String, Value>> {
    res.edm_geometry
        .as_ref()
        .and_then(Value::as_object)
        .and_then(|e| e.get("teeth"))
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default()
}

fn winning_evidence(res: &crate::ClassificationResult) -> Option<String> {
    let fam = res.family.map(|f| f.as_str());
    res.candidates
        .iter()
        .rev()
        .filter_map(Value::as_object)
        .find(|c| c.get("family").and_then(Value::as_str) == fam)
        .and_then(|c| c.get("evidence").and_then(Value::as_str))
        .map(str::to_string)
}

/// Synthetic flat circular cover blank matching the exact geometric topology of a 1.0 mm circular
/// vent disc: Ø129.65 mm × 1.0 mm, Ø6.6 mm center hole, 3 × Ø4.0 mm bolt holes on R12 mm, and
/// 16 × 3.0 × 8.0 mm radial stadium through-slots at R21–R29 mm (22.5° pitch).
#[test]
fn thin_circular_flat_blank_with_16_radial_stadium_slots_classifies_as_sheet_metal() {
    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    let t = 1.0;
    let mut part = make_cylinder([0.0, 0.0, 0.0], 129.65 / 2.0, t).expect("base disc");
    // Center through-hole Ø6.6 mm
    part = subtract(part, make_cylinder([0.0, 0.0, -1.0], 3.3, t + 2.0).expect("center hole"));
    // 3 × Ø4.0 mm bolt holes on R12.0 mm pitch circle
    for k in 0..3 {
        let a = (k as f64) * TAU / 3.0;
        let hole = make_cylinder([12.0 * a.cos(), 12.0 * a.sin(), -1.0], 2.0, t + 2.0)
            .expect("bolt hole");
        part = subtract(part, hole);
    }
    // 16 × 3.0 × 8.0 mm radial stadium vent slots spanning R21.0–R29.0 mm
    for k in 0..16 {
        let a = (k as f64) * TAU / 16.0;
        let slot = make_radial_stadium_slot_solid(22.5, 27.5, 1.5, a, -1.0, t + 2.0);
        part = subtract(part, slot);
    }

    let brep = body_to_brep(part);
    let res = crate::classify_solidcore_brep(brep, "synthetic_vent_cover_flat_blank.step", None);

    assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        res.family,
        Some(ProcessFamily::SHEET_METAL),
        "circular flat blank with 16 radial stadium vent slots must classify as sheet_metal, got {:?} (candidates={:?})",
        res.family,
        res.candidates
    );
    assert_eq!(
        winning_evidence(&res).as_deref(),
        Some("flat_cut_only_blank")
    );
    assert!(
        spin_gear_teeth(&res).is_empty(),
        "interior radial stadium vent slots must NOT trigger gear_teeth in spin_test: {:?}",
        spin_gear_teeth(&res)
    );
    assert!(
        edm_teeth(&res).is_empty(),
        "interior radial stadium vent slots must NOT trigger teeth in edm_geometry: {:?}",
        edm_teeth(&res)
    );

    // Fallback must NOT claim gear_teeth_require_secondary_cutting.
    let fb_evidence = res
        .flat_cut_fallback
        .as_ref()
        .and_then(Value::as_object)
        .and_then(|fb| fb.get("evidence"))
        .and_then(Value::as_str);
    assert_ne!(
        fb_evidence,
        Some("gear_teeth_require_secondary_cutting"),
        "flat_cut_fallback must not attribute vent slots to gear teeth"
    );

    // Primary process route must be pure laser_cutting (no wire_edm tacked on).
    let dict = res.to_dict();
    let routes = build_process_routes(&dict, None);
    let first_route = &routes["routes"].as_array().expect("routes")[0];
    let first_steps: Vec<&str> = first_route["steps"]
        .as_array()
        .expect("steps")
        .iter()
        .filter_map(|s| s["process"].as_str())
        .collect();
    assert_eq!(first_steps, vec![LASER_CUTTING]);
    assert!(!first_steps.contains(&WIRE_EDM));
}

#[test]
fn thin_circular_flat_blank_with_rectangular_keyway_and_obround_cutouts_classifies_as_sheet_metal()
{
    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    let t = 2.0;
    let mut part = make_cylinder([0.0, 0.0, 0.0], 50.0, t).expect("base disc");
    // Center hole Ø20 mm + rectangular keyway notch (6 × 3 mm)
    part = subtract(part, make_cylinder([0.0, 0.0, -1.0], 10.0, t + 2.0).expect("bore"));
    part = subtract(
        part,
        make_box([8.0, -3.0, -1.0], [5.0, 6.0, t + 2.0]).expect("keyway"),
    );
    // 6 rectangular through cutouts + 6 obround through cutouts in an interior ring
    for k in 0..6 {
        let a_rect = (k as f64) * TAU / 6.0;
        let rect = make_radial_rect_slot_solid(24.0, 34.0, 2.5, a_rect, -1.0, t + 2.0);
        part = subtract(part, rect);

        let a_obround = a_rect + PI / 6.0;
        let obround = make_radial_stadium_slot_solid(26.0, 32.0, 2.0, a_obround, -1.0, t + 2.0);
        part = subtract(part, obround);
    }

    let brep = body_to_brep(part);
    let res = crate::classify_solidcore_brep(brep, "synthetic_circular_cutouts_blank.step", None);

    assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        res.family,
        Some(ProcessFamily::SHEET_METAL),
        "circular flat blank with rectangular, keyway, and obround cutouts must classify as sheet_metal, got {:?}",
        res.family
    );
    assert_eq!(
        winning_evidence(&res).as_deref(),
        Some("flat_cut_only_blank")
    );
    assert!(
        spin_gear_teeth(&res).is_empty(),
        "interior rectangular/obround cutouts must not trigger gear_teeth: {:?}",
        spin_gear_teeth(&res)
    );
    assert!(edm_teeth(&res).is_empty());
}

#[test]
fn real_external_gears_thin_and_thick_still_detect_gear_teeth() {
    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    // 1. Thin flat external gear / sprocket (Ø60 × 3 mm, 16 external teeth, Ø16 bore).
    let thin_raw = make_toothed_cylinder_solid(16, 26.0, 30.0, 0.0, 3.0);
    let thin_gear = subtract(
        thin_raw,
        make_cylinder([0.0, 0.0, -1.0], 8.0, 5.0).expect("thin bore"),
    );
    let thin_res = crate::classify_solidcore_brep(
        body_to_brep(thin_gear),
        "synthetic_thin_external_gear.step",
        None,
    );
    assert_eq!(thin_res.status, ClassificationStatus::CLASSIFIED);
    let thin_teeth = spin_gear_teeth(&thin_res);
    assert_eq!(
        thin_teeth.len(),
        1,
        "thin external gear must still detect gear_teeth in spin_test"
    );
    assert_eq!(thin_teeth[0].get("N").and_then(Value::as_i64), Some(16));
    let thin_edm = edm_teeth(&thin_res);
    assert!(
        thin_edm
            .iter()
            .any(|t| t.get("side").and_then(Value::as_str) == Some("external")
                && t.get("count").and_then(Value::as_i64) == Some(16)),
        "thin external gear must still report external teeth in edm_geometry: {thin_edm:?}"
    );
    if thin_res.family == Some(ProcessFamily::SHEET_METAL) {
        let fb_ev = thin_res
            .flat_cut_fallback
            .as_ref()
            .and_then(Value::as_object)
            .and_then(|fb| fb.get("evidence"))
            .and_then(Value::as_str);
        assert_eq!(fb_ev, Some("gear_teeth_require_secondary_cutting"));
    }

    // 2. Thick hubbed external spur gear (Ø60 × 15 mm tooth band + Ø32 × 10 mm coaxial hub).
    let thick_teeth = make_toothed_cylinder_solid(16, 26.0, 30.0, 0.0, 15.0);
    let hub = make_cylinder([0.0, 0.0, 14.0], 16.0, 11.0).expect("hub");
    let thick_gear = union(thick_teeth, hub);
    let thick_gear = subtract(
        thick_gear,
        make_cylinder([0.0, 0.0, -1.0], 8.0, 27.0).expect("thick bore"),
    );
    let thick_res = crate::classify_solidcore_brep(
        body_to_brep(thick_gear),
        "synthetic_thick_hubbed_external_gear.step",
        None,
    );
    assert_eq!(thick_res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        thick_res.family,
        Some(ProcessFamily::TURN_MILL),
        "thick hubbed external gear must route to turn_mill, got {:?}",
        thick_res.family
    );
    assert_eq!(
        winning_evidence(&thick_res).as_deref(),
        Some("gear_teeth_require_secondary_cutting")
    );
    let thick_spin = spin_gear_teeth(&thick_res);
    assert_eq!(thick_spin.len(), 1);
    assert_eq!(thick_spin[0].get("N").and_then(Value::as_i64), Some(16));
    let thick_edm = edm_teeth(&thick_res);
    assert!(
        thick_edm
            .iter()
            .any(|t| t.get("side").and_then(Value::as_str) == Some("external")
                && t.get("count").and_then(Value::as_i64) == Some(16)),
        "thick external gear must report external teeth in edm_geometry: {thick_edm:?}"
    );
}

#[test]
fn external_gear_with_interior_lightening_slots_still_detects_outer_gear_teeth() {
    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    // 16-tooth hubbed external gear (R42..R48, 12 mm face width) with 8 interior stadium
    // lightening slots in its web (R22..R34). The 8 lightening slots must be ignored while the
    // 16 outer gear teeth are still detected.
    let teeth = make_toothed_cylinder_solid(16, 42.0, 48.0, 0.0, 12.0);
    let hub = make_cylinder([0.0, 0.0, 11.0], 18.0, 9.0).expect("hub");
    let mut gear = union(teeth, hub);
    gear = subtract(
        gear,
        make_cylinder([0.0, 0.0, -1.0], 8.0, 22.0).expect("bore"),
    );
    for k in 0..8 {
        let a = (k as f64) * TAU / 8.0;
        let slot = make_radial_stadium_slot_solid(24.5, 31.5, 2.5, a, -1.0, 14.0);
        gear = subtract(gear, slot);
    }

    let res = crate::classify_solidcore_brep(
        body_to_brep(gear),
        "synthetic_geared_wheel_with_lightening_slots.step",
        None,
    );
    assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(res.family, Some(ProcessFamily::TURN_MILL));
    assert_eq!(
        winning_evidence(&res).as_deref(),
        Some("gear_teeth_require_secondary_cutting")
    );
    let detected = spin_gear_teeth(&res);
    assert_eq!(detected.len(), 1);
    assert_eq!(
        detected[0].get("N").and_then(Value::as_i64),
        Some(16),
        "must detect the 16 external gear teeth, not the 8 interior lightening slots"
    );
}

#[test]
fn real_internal_gear_and_spline_still_detect_internal_gear_teeth() {
    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    // 1. Thin flat internal spline ring (Ø80 OD × 4 mm, 12-tooth internal splined bore).
    let thin_body = make_cylinder([0.0, 0.0, 0.0], 40.0, 4.0).expect("thin ring body");
    let thin_spline_tool = make_toothed_cylinder_solid(12, 17.0, 20.0, -1.0, 6.0);
    let thin_ring = subtract(thin_body, thin_spline_tool);
    let thin_res = crate::classify_solidcore_brep(
        body_to_brep(thin_ring),
        "synthetic_thin_internal_spline_ring.step",
        None,
    );
    assert_eq!(thin_res.status, ClassificationStatus::CLASSIFIED);
    let thin_detected = spin_gear_teeth(&thin_res);
    assert_eq!(
        thin_detected.len(),
        1,
        "thin internal spline ring must still detect gear_teeth in spin_test"
    );
    assert_eq!(thin_detected[0].get("N").and_then(Value::as_i64), Some(12));
    let thin_edm = edm_teeth(&thin_res);
    assert!(
        thin_edm
            .iter()
            .any(|t| t.get("side").and_then(Value::as_str) == Some("internal")
                && t.get("count").and_then(Value::as_i64) == Some(12)),
        "thin internal spline must report internal teeth in edm_geometry: {thin_edm:?}"
    );

    // 2. Thick stepped internal spline ring: Ø80 OD (z = 0..16) + Ø64 rear boss (z = 16..24),
    // with a 12-tooth internal splined central bore (R17 tip .. R20 root).
    let base = make_cylinder([0.0, 0.0, 0.0], 40.0, 16.0).expect("ring body");
    let boss = make_cylinder([0.0, 0.0, 15.0], 32.0, 9.0).expect("stepped boss");
    let body = union(base, boss);
    let spline_tool = make_toothed_cylinder_solid(12, 17.0, 20.0, -1.0, 26.0);
    let ring = subtract(body, spline_tool);

    let res = crate::classify_solidcore_brep(
        body_to_brep(ring),
        "synthetic_internal_spline_ring.step",
        None,
    );
    assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        res.family,
        Some(ProcessFamily::TURN_MILL),
        "stepped internal spline ring must classify as turn_mill, got {:?}",
        res.family
    );
    assert_eq!(
        winning_evidence(&res).as_deref(),
        Some("gear_teeth_require_secondary_cutting")
    );
    let detected = spin_gear_teeth(&res);
    assert_eq!(detected.len(), 1);
    assert_eq!(detected[0].get("N").and_then(Value::as_i64), Some(12));
    let edm = edm_teeth(&res);
    assert!(
        edm.iter()
            .any(|t| t.get("side").and_then(Value::as_str) == Some("internal")
                && t.get("count").and_then(Value::as_i64) == Some(12)),
        "internal spline must report internal teeth in edm_geometry: {edm:?}"
    );
}

#[test]
fn circular_turned_discs_with_blind_features_or_steps_never_route_to_sheet_metal() {
    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    // 1. Circular disc (Ø80 × 6 mm) with coaxial blind counterbore (Ø24 × 3 mm) + 4 blind bolt holes.
    let mut cbore_disc = make_cylinder([0.0, 0.0, 0.0], 40.0, 6.0).expect("disc");
    cbore_disc = subtract(
        cbore_disc,
        make_cylinder([0.0, 0.0, -1.0], 6.0, 8.0).expect("through bore"),
    );
    cbore_disc = subtract(
        cbore_disc,
        make_cylinder([0.0, 0.0, 3.0], 12.0, 4.0).expect("blind counterbore"),
    );
    for k in 0..4 {
        let a = (k as f64) * TAU / 4.0;
        cbore_disc = subtract(
            cbore_disc,
            make_cylinder([26.0 * a.cos(), 26.0 * a.sin(), 3.0], 3.0, 4.0)
                .expect("blind bolt hole"),
        );
    }
    let cbore_res = crate::classify_solidcore_brep(
        body_to_brep(cbore_disc),
        "synthetic_blind_counterbore_disc.step",
        None,
    );
    assert_eq!(cbore_res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        cbore_res.family,
        Some(ProcessFamily::TURN_MILL),
        "disc with blind counterbore and blind bolt holes must route to turn_mill, not sheet_metal"
    );

    // 2. Circular disc (Ø80 × 6 mm) with coaxial turned step/boss (Ø40 × 4 mm on top).
    let step_base = make_cylinder([0.0, 0.0, 0.0], 40.0, 6.0).expect("flange");
    let step_boss = make_cylinder([0.0, 0.0, 5.0], 20.0, 5.0).expect("boss");
    let stepped = subtract(
        union(step_base, step_boss),
        make_cylinder([0.0, 0.0, -1.0], 8.0, 12.0).expect("bore"),
    );
    let step_res = crate::classify_solidcore_brep(
        body_to_brep(stepped),
        "synthetic_stepped_turned_disc.step",
        None,
    );
    assert_eq!(step_res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        step_res.family,
        Some(ProcessFamily::TURNING),
        "stepped circular turned disc must route to turning, not sheet_metal"
    );

    // 3. Circular turned flange (Ø80 × 15 mm) with 8 BLIND radial stadium pockets (depth 6 mm < 15 mm).
    // Must route to turn_mill (NOT sheet_metal, and NOT gear_teeth!).
    let mut blind_slots_disc = make_cylinder([0.0, 0.0, 0.0], 40.0, 15.0).expect("flange");
    blind_slots_disc = subtract(
        blind_slots_disc,
        make_cylinder([0.0, 0.0, -1.0], 6.0, 17.0).expect("center hole"),
    );
    for k in 0..8 {
        let a = (k as f64) * TAU / 8.0;
        let pocket = make_radial_stadium_slot_solid(18.0, 26.0, 2.0, a, 9.0, 7.0);
        blind_slots_disc = subtract(blind_slots_disc, pocket);
    }
    let blind_slots_res = crate::classify_solidcore_brep(
        body_to_brep(blind_slots_disc),
        "synthetic_blind_radial_pockets_flange.step",
        None,
    );
    assert_eq!(blind_slots_res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        blind_slots_res.family,
        Some(ProcessFamily::TURN_MILL),
        "flange with blind radial pockets must route to turn_mill, not sheet_metal"
    );
    assert!(
        spin_gear_teeth(&blind_slots_res).is_empty(),
        "blind radial pockets inside outer rim must not trigger gear_teeth"
    );

    // 3b. Even a thin circular disc (Ø80 × 6 mm) with 8 blind radial stadium pockets (depth 3 mm)
    // must NEVER pass _through_sheet_profile_cuts / classify as sheet_metal, and must not trigger gear_teeth.
    let mut thin_blind_disc = make_cylinder([0.0, 0.0, 0.0], 40.0, 6.0).expect("thin disc");
    thin_blind_disc = subtract(
        thin_blind_disc,
        make_cylinder([0.0, 0.0, -1.0], 6.0, 8.0).expect("center hole"),
    );
    for k in 0..8 {
        let a = (k as f64) * TAU / 8.0;
        let pocket = make_radial_stadium_slot_solid(18.0, 26.0, 2.0, a, 3.0, 4.0);
        thin_blind_disc = subtract(thin_blind_disc, pocket);
    }
    let thin_blind_res = crate::classify_solidcore_brep(
        body_to_brep(thin_blind_disc),
        "synthetic_thin_blind_pockets_disc.step",
        None,
    );
    assert_ne!(
        thin_blind_res.family,
        Some(ProcessFamily::SHEET_METAL),
        "thin disc with blind pockets must never classify as sheet_metal"
    );
    assert!(
        spin_gear_teeth(&thin_blind_res).is_empty(),
        "blind radial pockets inside outer rim must not trigger gear_teeth"
    );

    // 4. Circular disc (Ø80 × 10 mm) with an external radial groove (Ø72 from z = 3..7 mm).
    let lower = make_cylinder([0.0, 0.0, 0.0], 40.0, 3.0).expect("lower rim");
    let groove_core = make_cylinder([0.0, 0.0, 2.5], 36.0, 5.0).expect("groove core");
    let upper = make_cylinder([0.0, 0.0, 7.0], 40.0, 3.0).expect("upper rim");
    let grooved = union(union(lower, groove_core), upper);
    let groove_res = crate::classify_solidcore_brep(
        body_to_brep(grooved),
        "synthetic_grooved_turned_disc.step",
        None,
    );
    assert_eq!(groove_res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(
        groove_res.family,
        Some(ProcessFamily::TURNING),
        "disc with external radial groove must route to turning, not sheet_metal"
    );
}

/// Build an extruded radial rounded-rectangle (4 × 90° corner fillets) slot solid.
fn make_radial_rounded_rect_slot_solid(
    r_inner: f64,
    r_outer: f64,
    half_width: f64,
    corner_r: f64,
    angle_rad: f64,
    z0: f64,
    height: f64,
) -> Body {
    let (s, c) = angle_rad.sin_cos();
    let er = [c, s];
    let et = [-s, c];
    let pt = |r: f64, t: f64| [r * er[0] + t * et[0], r * er[1] + t * et[1], z0];

    let r0 = r_inner + corner_r;
    let r1 = r_outer - corner_r;
    let w = half_width - corner_r;

    let c_br = pt(r1, -w); // outer, -et
    let c_tr = pt(r1, w); // outer, +et
    let c_tl = pt(r0, w); // inner, +et
    let c_bl = pt(r0, -w); // inner, -et

    let profile = vec![
        SweepCurve::Line {
            start: pt(r0, -half_width),
            end: pt(r1, -half_width),
        },
        SweepCurve::Arc {
            center: c_br,
            axis: [0.0, 0.0, 1.0],
            reference: [-et[0], -et[1], 0.0],
            radius: corner_r,
            start: 0.0,
            end: PI / 2.0,
        },
        SweepCurve::Line {
            start: pt(r_outer, -w),
            end: pt(r_outer, w),
        },
        SweepCurve::Arc {
            center: c_tr,
            axis: [0.0, 0.0, 1.0],
            reference: [er[0], er[1], 0.0],
            radius: corner_r,
            start: 0.0,
            end: PI / 2.0,
        },
        SweepCurve::Line {
            start: pt(r1, half_width),
            end: pt(r0, half_width),
        },
        SweepCurve::Arc {
            center: c_tl,
            axis: [0.0, 0.0, 1.0],
            reference: [et[0], et[1], 0.0],
            radius: corner_r,
            start: 0.0,
            end: PI / 2.0,
        },
        SweepCurve::Line {
            start: pt(r_inner, w),
            end: pt(r_inner, -w),
        },
        SweepCurve::Arc {
            center: c_bl,
            axis: [0.0, 0.0, 1.0],
            reference: [-er[0], -er[1], 0.0],
            radius: corner_r,
            start: 0.0,
            end: PI / 2.0,
        },
    ];
    extrude_profile(&profile, height)
}

#[test]
fn thin_circular_blank_with_filleted_rectangular_vent_slots_avoids_edm_ring_pattern_false_positive()
{
    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    // 8 radial rounded-rectangle vent slots (each has 4 × 90° corner fillets, angular_span = pi/2 < pi)
    // which specifically exercises edm_features::_ring_patterns as well as spin_test::_repeating_pattern.
    let t = 1.5;
    let mut part = make_cylinder([0.0, 0.0, 0.0], 60.0, t).expect("base disc");
    part = subtract(
        part,
        make_cylinder([0.0, 0.0, -1.0], 5.0, t + 2.0).expect("center hole"),
    );
    for k in 0..8 {
        let a = (k as f64) * TAU / 8.0;
        let slot = make_radial_rounded_rect_slot_solid(22.0, 34.0, 3.0, 1.0, a, -1.0, t + 2.0);
        part = subtract(part, slot);
    }

    let res = crate::classify_solidcore_brep(
        body_to_brep(part),
        "synthetic_filleted_vent_slots_disc.step",
        None,
    );
    assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(res.family, Some(ProcessFamily::SHEET_METAL));
    assert_eq!(
        winning_evidence(&res).as_deref(),
        Some("flat_cut_only_blank")
    );
    assert!(
        spin_gear_teeth(&res).is_empty(),
        "filleted vent slots must not trigger gear_teeth in spin_test"
    );
    assert!(
        edm_teeth(&res).is_empty(),
        "filleted vent slots with 90-deg corner arcs must not trigger teeth in edm_geometry: {:?}",
        edm_teeth(&res)
    );
}

#[test]
fn through_sheet_profile_cuts_handles_partial_cylinders_and_axial_flats_strictly() {
    use crate::classifier::_through_sheet_profile_cuts;
    use crate::models::{EdgeFeature, FaceFeature, StepGeometry};
    use sc_py::JsonMap;
    use std::path::PathBuf;

    let make_base_plate = || {
        let mut g = StepGeometry::new(PathBuf::from("plate.step"), "plate.step".to_string());
        g.bounds_min = Some((-65.0, -65.0, 0.0));
        g.bounds_max = Some((65.0, 65.0, 1.0));
        g
    };

    // 1. 180° semicircular slot-end internal cylinder (R1.5, thickness 1.0, area = 1.5 * PI * 1.0).
    let mut g_semi = make_base_plate();
    g_semi.face_features.push(FaceFeature {
        index: 10,
        surface_type: "cylinder".to_string(),
        area: 1.5 * PI * 1.0,
        center: (21.0, 0.0, 0.5),
        orientation: 1,
        normal: None,
        oriented_normal: None,
        axis_origin: Some((22.5, 0.0, 0.0)),
        axis_direction: Some((0.0, 0.0, 1.0)),
        radius: Some(1.5),
        angular_span: Some(PI),
        body_id: 0,
        concave: Some(true),
        extrusion_direction: None,
    });
    let mut feat_semi = JsonMap::new();
    feat_semi.insert("face".to_string(), Value::from(10));
    feat_semi.insert(
        "kind".to_string(),
        Value::String("non_coaxial_internal_cylinder".to_string()),
    );
    feat_semi.insert("diameter_mm".to_string(), Value::from(3.0));
    feat_semi.insert("area".to_string(), Value::from(1.5 * PI * 1.0));
    feat_semi.insert("axis_direction".to_string(), serde_json::json!([0.0, 0.0, 1.0]));
    assert!(
        _through_sheet_profile_cuts(&g_semi, &[feat_semi]),
        "180-deg through-thickness slot-end cylinder must pass _through_sheet_profile_cuts"
    );

    // 2. Through-thickness axial_side_flat (z = 0.0..1.0) must pass, while blind wall (z = 0.5..1.0)
    //    and missing-interval wall must fail.
    let mut g_flat = make_base_plate();
    g_flat.vertex_points.insert(0, (22.5, 1.5, 0.0));
    g_flat.vertex_points.insert(1, (27.5, 1.5, 0.0));
    g_flat.vertex_points.insert(2, (27.5, 1.5, 1.0));
    g_flat.vertex_points.insert(3, (22.5, 1.5, 1.0));
    g_flat.vertex_points.insert(4, (22.5, 1.5, 0.5));
    g_flat.vertex_points.insert(5, (27.5, 1.5, 0.5));
    g_flat.edge_features.push(EdgeFeature {
        index: 0,
        curve_type: "line".to_string(),
        length: 1.0,
        center: (22.5, 1.5, 0.5),
        orientation: 0,
        vertex_ids: vec![0, 3],
        face_ids: vec![0],
        radius: None,
        body_ids: vec![0],
        curve_origin: None,
        curve_x_direction: None,
        curve_y_direction: None,
        parameter_range: None,
        minor_radius: None,
        convexity: None,
        dihedral_deg: None,
    });
    g_flat.edge_features.push(EdgeFeature {
        index: 1,
        curve_type: "line".to_string(),
        length: 0.5,
        center: (22.5, 1.5, 0.75),
        orientation: 0,
        vertex_ids: vec![4, 3],
        face_ids: vec![1],
        radius: None,
        body_ids: vec![0],
        curve_origin: None,
        curve_x_direction: None,
        curve_y_direction: None,
        parameter_range: None,
        minor_radius: None,
        convexity: None,
        dihedral_deg: None,
    });
    g_flat.face_edges.insert(0, vec![0]);
    g_flat.face_edges.insert(1, vec![1]);
    g_flat.face_features.push(FaceFeature {
        index: 0,
        surface_type: "plane".to_string(),
        area: 5.0,
        center: (25.0, 1.5, 0.5),
        orientation: 0,
        normal: Some((0.0, 1.0, 0.0)),
        oriented_normal: Some((0.0, 1.0, 0.0)),
        axis_origin: None,
        axis_direction: None,
        radius: None,
        angular_span: None,
        body_id: 0,
        concave: None,
        extrusion_direction: None,
    });
    g_flat.face_features.push(FaceFeature {
        index: 1,
        surface_type: "plane".to_string(),
        area: 2.5,
        center: (25.0, 1.5, 0.75),
        orientation: 0,
        normal: Some((0.0, 1.0, 0.0)),
        oriented_normal: Some((0.0, 1.0, 0.0)),
        axis_origin: None,
        axis_direction: None,
        radius: None,
        angular_span: None,
        body_id: 0,
        concave: None,
        extrusion_direction: None,
    });

    let mut feat_through_flat = JsonMap::new();
    feat_through_flat.insert("face".to_string(), Value::from(0));
    feat_through_flat.insert("kind".to_string(), Value::String("axial_side_flat".to_string()));
    feat_through_flat.insert("area".to_string(), Value::from(5.0));
    assert!(
        _through_sheet_profile_cuts(&g_flat, &[feat_through_flat]),
        "through-thickness axial_side_flat must pass"
    );

    let mut feat_blind_flat = JsonMap::new();
    feat_blind_flat.insert("face".to_string(), Value::from(1));
    feat_blind_flat.insert("kind".to_string(), Value::String("axial_side_flat".to_string()));
    feat_blind_flat.insert("area".to_string(), Value::from(2.5));
    assert!(
        !_through_sheet_profile_cuts(&g_flat, &[feat_blind_flat]),
        "blind partial-depth axial_side_flat must fail"
    );

    let mut feat_missing = JsonMap::new();
    feat_missing.insert("face".to_string(), Value::from(999));
    feat_missing.insert("kind".to_string(), Value::String("axial_side_flat".to_string()));
    feat_missing.insert("area".to_string(), Value::from(5.0));
    assert!(
        !_through_sheet_profile_cuts(&g_flat, &[feat_missing]),
        "axial_side_flat without verifiable face geometry must fail closed"
    );
}
