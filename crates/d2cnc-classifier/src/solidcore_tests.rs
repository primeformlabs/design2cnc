use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use sc_py::{JsonMap, Value};

use crate::edm_features::detect_edm_geometry;
use crate::geometry_loader::load_step_geometry;
use crate::pmi::read_pmi;
use crate::sheet_metal::analyze_sheet_metal;
use crate::unfold_test::run_unfold_test;

fn fixtures_root() -> Option<PathBuf> {
    if let Ok(dir) = std::env::var("D2O_SC_FIXTURES_DIR") {
        let p = PathBuf::from(dir);
        if p.exists() {
            return Some(p);
        }
    }
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..");
    if repo.join("tests/fixtures/sheet_metal").exists() {
        return repo.canonicalize().ok();
    }
    None
}

fn maybe_dump(name: &str, payload: &Value) {
    if let Ok(dir) = std::env::var("SC_PARITY_DUMP_DIR") {
        let dir = Path::new(&dir);
        let _ = std::fs::create_dir_all(dir);
        let out = dir.join(format!("{name}.json"));
        let text = serde_json::to_string_pretty(payload).expect("serialize dump");
        std::fs::write(out, text).expect("write parity dump");
    }
}

#[test]
fn solidcore_zero_copy_brep_arc_ptr_eq() {
    use sc_occ::solidcore_ops::make_box;
    use std::sync::Arc;

    let body = make_box([0.0, 0.0, 0.0], [100.0, 50.0, 2.0]).expect("make_box");
    let (record, _order) = body.to_record().expect("to_record");
    let brep = Arc::new(record);

    let geom = crate::load_geometry_from_solidcore_brep(
        Arc::clone(&brep),
        "plate.step",
        Some("test-sha".into()),
        None,
    )
    .expect("load_geometry_from_solidcore_brep");
    assert_eq!(geom.body_count, 1);
    assert_eq!(geom.face_count, 6);
    let shape = geom.shape_ref().expect("shape_ref");
    let inner = shape.solidcore_brep().expect("solidcore_brep");
    assert!(Arc::ptr_eq(&brep, &inner), "must preserve exact Arc<Brep> without copy");

    let unfold = crate::unfold_solidcore_brep(Arc::clone(&brep), "plate.step", None)
        .expect("unfold_solidcore_brep");
    let thickness = unfold
        .details
        .get("dominant_thickness")
        .and_then(Value::as_f64)
        .expect("dominant_thickness for 2mm flat plate");
    assert!((thickness - 2.0).abs() < 1e-3, "got thickness {thickness}");

    let sm = analyze_sheet_metal(&geom, Some(&unfold.details), None, "mild_steel", None);
    assert!(sm.get("blanks").and_then(Value::as_array).is_some());
}

struct StubLatheCamBridge;

impl crate::LatheCamBridge for StubLatheCamBridge {
    fn thread_extraction_groups(
        &self,
        _threads: &[JsonMap<String, Value>],
    ) -> Vec<Vec<JsonMap<String, Value>>> {
        Vec::new()
    }
    fn extract_thread_configuration(
        &self,
        _geometry: &crate::models::StepGeometry,
        _threads: &[JsonMap<String, Value>],
    ) -> JsonMap<String, Value> {
        JsonMap::new()
    }
    fn intermediate_outline_evidence(
        &self,
        _geometry: &crate::models::StepGeometry,
        _origin: (f64, f64, f64),
        _direction: (f64, f64, f64),
    ) -> Vec<JsonMap<String, Value>> {
        Vec::new()
    }
    fn detect_modeled_threads(
        &self,
        _geometry: &crate::models::StepGeometry,
    ) -> Vec<JsonMap<String, Value>> {
        Vec::new()
    }
    fn thread_termination_faces(
        &self,
        _geometry: &crate::models::StepGeometry,
        _threads: &[JsonMap<String, Value>],
    ) -> Vec<i64> {
        Vec::new()
    }
    fn recognize_flats_slots_pockets(
        &self,
        _geometry: &crate::models::StepGeometry,
        _spindle_origin: (f64, f64, f64),
        _spindle_axis: (f64, f64, f64),
        _exclude_face_ids: &std::collections::BTreeSet<i64>,
    ) -> Vec<JsonMap<String, Value>> {
        Vec::new()
    }
    fn resolve_turning_axis(
        &self,
        _geometry: &crate::models::StepGeometry,
        _spin_test: Option<&JsonMap<String, Value>>,
    ) -> Option<((f64, f64, f64), (f64, f64, f64))> {
        None
    }
    fn extract_turning_section(
        &self,
        _geometry: &crate::models::StepGeometry,
        origin: (f64, f64, f64),
        direction: (f64, f64, f64),
    ) -> crate::TurnedSectionModel {
        crate::TurnedSectionModel {
            origin,
            axis: direction,
            radial: (1.0, 0.0, 0.0),
            has_loops: false,
            issues: Vec::new(),
            same_shape_as_geometry: false,
            classified_edges: Vec::new(),
            recognized_rows: Vec::new(),
        }
    }
    fn taper_standard(
        &self,
        _major_diameter_mm: f64,
        _minor_diameter_mm: f64,
        _length_mm: f64,
    ) -> Option<JsonMap<String, Value>> {
        None
    }
    fn link_section_edges(
        &self,
        _geometry: &crate::models::StepGeometry,
        _origin: (f64, f64, f64),
        _axis: (f64, f64, f64),
        _radial: (f64, f64, f64),
        _edges: &BTreeMap<String, JsonMap<String, Value>>,
    ) -> BTreeMap<String, Vec<i64>> {
        BTreeMap::new()
    }
}

static STUB_LATHE_BRIDGE: StubLatheCamBridge = StubLatheCamBridge;

pub(crate) fn register_stub_lathe_cam_bridge() {
    crate::register_lathe_cam_bridge(&STUB_LATHE_BRIDGE);
}

#[test]
fn classify_and_unfold_with_mfg_model_preserve_parity_and_populate_dedup_summary() {
    use sc_occ::solidcore_ops::boolean::{boolean, BooleanOp};
    use sc_occ::solidcore_ops::{make_box, make_cylinder};
    use std::sync::Arc;

    crate::register_lathe_cam_bridge(&STUB_LATHE_BRIDGE);

    // 1. Build a 6-hole block with a localized raised wall next to one hole.
    let base = make_box([0.0, 0.0, 0.0], [100.0, 60.0, 20.0]).expect("base box");
    let raised_wall = make_box([0.0, 0.0, 18.0], [12.0, 26.0, 27.0]).expect("raised wall");
    let mut part = boolean(base, raised_wall, BooleanOp::Union)
        .expect("union")
        .expect("non-empty union");
    for &x in &[18.0, 50.0, 82.0] {
        for &y in &[15.0, 45.0] {
            let drill = make_cylinder([x, y, -2.0], 3.0, 24.0).expect("drill");
            part = boolean(part, drill, BooleanOp::Subtract)
                .expect("subtract")
                .expect("non-empty subtract");
        }
    }
    let (record, _order) = part.to_record().expect("to_record");
    let brep = Arc::new(record);
    let model = d2cnc_mfg_model::MfgPartModel::from_brep(Arc::clone(&brep)).expect("MfgPartModel");
    assert!(
        Arc::ptr_eq(model.brep(), &brep),
        "MfgPartModel must retain exact zero-copy Arc<Brep>"
    );

    let legacy = crate::classify_solidcore_brep_with_step_bytes(
        Arc::clone(&brep),
        "six_hole_block.step",
        Some("sha-six-hole".into()),
        None,
    );
    let mfg = crate::classify_with_mfg_model(
        Arc::clone(&model),
        "six_hole_block.step",
        Some("sha-six-hole".into()),
        None,
    );

    // 100% legacy field parity.
    assert_eq!(legacy.status, mfg.status);
    assert_eq!(legacy.family, mfg.family);
    assert_eq!(legacy.confidence, mfg.confidence);
    assert_eq!(legacy.candidates, mfg.candidates);
    assert_eq!(legacy.spin_test, mfg.spin_test);
    assert_eq!(legacy.unfold_test, mfg.unfold_test);
    assert_eq!(legacy.milling_evidence, mfg.milling_evidence);
    assert_eq!(legacy.manufacturing_plan, mfg.manufacturing_plan);
    assert_eq!(legacy.sheet_metal_analysis, mfg.sheet_metal_analysis);
    assert_eq!(legacy.feature_register, mfg.feature_register);
    assert_eq!(legacy.pmi, mfg.pmi);
    assert_eq!(legacy.tolerances, mfg.tolerances);
    assert_eq!(legacy.flat_cut_fallback, mfg.flat_cut_fallback);
    assert_eq!(legacy.edm_geometry, mfg.edm_geometry);
    assert_eq!(legacy.through_profile, mfg.through_profile);
    assert_eq!(legacy.error_code, mfg.error_code);
    assert_eq!(legacy.error_message, mfg.error_message);

    // Legacy dict omits mfg_model and feature_patterns; mfg dict carries both additive payloads.
    let legacy_dict = legacy.to_dict();
    assert!(!legacy_dict.contains_key("mfg_model"));
    assert!(!legacy_dict.contains_key("feature_patterns"));

    let mfg_dict = mfg.to_dict();
    let summary = mfg_dict
        .get("mfg_model")
        .and_then(Value::as_object)
        .expect("mfg_model summary must be attached");
    let feature_patterns = mfg_dict
        .get("feature_patterns")
        .and_then(Value::as_array)
        .expect("feature_patterns array must be attached");
    let hole_pattern = feature_patterns
        .iter()
        .find(|p| p.get("kind").and_then(Value::as_str) == Some("hole"))
        .and_then(Value::as_object)
        .expect("hole pattern group must be present in feature_patterns");
    assert_eq!(
        hole_pattern.get("pattern_kind").and_then(Value::as_str),
        Some("linear_grid")
    );
    assert_eq!(
        hole_pattern.get("instance_count").and_then(Value::as_u64),
        Some(6)
    );
    assert_eq!(
        hole_pattern.get("obstructed_count").and_then(Value::as_u64),
        Some(1)
    );
    assert_eq!(
        hole_pattern
            .get("placements")
            .and_then(Value::as_array)
            .map(Vec::len),
        Some(6)
    );
    assert!(summary["face_count"].as_u64().unwrap_or(0) > 0);
    assert!(summary.contains_key("symmetry_plane_count"));
    assert!(summary["coaxial_family_count"].as_u64().unwrap_or(0) >= 6);
    assert!(summary.contains_key("primary_coaxial_area_fraction"));
    assert!(summary.contains_key("sheet_dominant_thickness_mm"));
    assert!(summary["total_features"].as_u64().unwrap_or(0) >= 6);
    let rels = summary["relation_counts"]
        .as_object()
        .expect("relation_counts object");
    assert!(rels.contains_key("contains"));
    assert!(rels.contains_key("intersects"));
    assert!(rels.contains_key("proximity"));
    assert!(rels.contains_key("datum_symmetry_pattern"));

    let unique_protos = summary["unique_feature_prototypes"].as_u64().unwrap_or(0);
    let total_placements = summary["total_feature_placements"].as_u64().unwrap_or(0);
    let obstructed = summary["obstructed_feature_placements"].as_u64().unwrap_or(0);
    let dedup_ratio = summary["feature_dedup_ratio"].as_f64().unwrap_or(0.0);
    assert!(
        unique_protos > 0 && unique_protos < total_placements,
        "6 identical holes must collapse: unique={unique_protos}, total={total_placements}"
    );
    assert!(
        total_placements >= 6,
        "expected >= 6 placements, got {total_placements}"
    );
    assert!(
        obstructed >= 1,
        "hole beside raised wall must be flagged obstructed, got {obstructed}"
    );
    assert!(
        dedup_ratio > 0.0,
        "expected positive feature_dedup_ratio, got {dedup_ratio}"
    );

    // 2. Verify unfold_with_mfg_model preserves 100% parity on a 2 mm plate.
    let plate = make_box([0.0, 0.0, 0.0], [100.0, 50.0, 2.0]).expect("plate");
    let (plate_rec, _) = plate.to_record().expect("plate to_record");
    let plate_brep = Arc::new(plate_rec);
    let plate_model =
        d2cnc_mfg_model::MfgPartModel::from_brep(Arc::clone(&plate_brep)).expect("plate model");

    let unfold_legacy =
        crate::unfold_solidcore_brep(Arc::clone(&plate_brep), "plate.step", None)
            .expect("unfold_solidcore_brep");
    let unfold_mfg = crate::unfold_with_mfg_model(plate_model, "plate.step", None)
        .expect("unfold_with_mfg_model");
    assert_eq!(unfold_legacy, unfold_mfg);
}

#[test]
fn solidcore_geometry_loader_and_sub_analyzers() {
    let Some(root) = fixtures_root() else {
        return;
    };
    let fixtures = [
        "tests/fixtures/sheet_metal/TP-0117-P02-front-retaining-bar.step",
        "tests/fixtures/sheet_flange_returns/TP-0011-P01-actuator-guard.step",
        "tests/fixtures/sheet_flange_returns/TP-0132-P02-mixer-support-plate.step",
        "tests/fixtures/d2o_validation/TP-0123-P01/part.step",
        "tests/fixtures/d2o_validation/TP-0125-P01/part.step",
        "tests/fixtures/d2o_validation/TP-0126-P01/part.step",
        "tests/fixtures/lathe_features/06_rigid_flange_coupling.step",
        "tests/fixtures/lathe_features/07_two_groove_v_belt_pulley.step",
        "tests/fixtures/lathe_test_parts/03_valve_spool_12.step",
        "tests/fixtures/lathe_test_parts/04_flanged_plain_bearing.step",
        "test_files/edm_features/edm_die_plate.step",
        "test_files/edm_features/edm_hex_through_hole.step",
        "test_files/edm_features/edm_square_through_hole.step",
        "tests/fixtures/pmi/box_hole_ap242.step",
        "tests/fixtures/pmi/shaft_ap242.step",
    ];

    let mut dump = serde_json::Map::new();
    for rel in fixtures {
        let path = root.join(rel);
        let geom = load_step_geometry(&path, None)
            .unwrap_or_else(|e| panic!("load_step_geometry failed on {rel}: {e}"));

        assert!(geom.body_count >= 1, "{rel}: expected >= 1 solid");
        assert!(geom.face_count >= 3, "{rel}: expected >= 3 faces");
        assert!(geom.edge_count >= 3, "{rel}: expected >= 3 edges");
        let vol = geom.volume.unwrap_or(0.0);
        let area = geom.surface_area.unwrap_or(0.0);
        assert!(vol > 0.0, "{rel}: expected positive volume, got {vol}");
        assert!(area > 0.0, "{rel}: expected positive area, got {area}");

        let mut surf_hist: BTreeMap<String, usize> = BTreeMap::new();
        let mut concave_cyls = 0usize;
        for f in &geom.face_features {
            *surf_hist.entry(f.surface_type.clone()).or_default() += 1;
            if f.surface_type == "cylinder" && f.concave == Some(true) {
                concave_cyls += 1;
            }
        }
        let mut conv_hist: BTreeMap<String, usize> = BTreeMap::new();
        for e in &geom.edge_features {
            if let Some(ref c) = e.convexity {
                *conv_hist.entry(c.clone()).or_default() += 1;
            }
        }
        let bbox_extents = match (geom.bounds_min, geom.bounds_max) {
            (Some(lo), Some(hi)) => vec![hi.0 - lo.0, hi.1 - lo.1, hi.2 - lo.2],
            _ => vec![],
        };

        let mut row = serde_json::json!({
            "backend_version": geom.backend_version,
            "body_count": geom.body_count,
            "face_count": geom.face_count,
            "edge_count": geom.edge_count,
            "volume": vol,
            "surface_area": area,
            "bbox_extents": bbox_extents,
            "surface_hist": surf_hist,
            "concave_cyls": concave_cyls,
            "convexity_hist": conv_hist,
            "adjacency_count": geom.face_adjacency.len(),
        });

        if rel.contains("sheet_") {
            let unfold = run_unfold_test(&geom, None);
            let unfold_details = unfold.details.clone();
            let sm = analyze_sheet_metal(&geom, Some(&unfold_details), None, "mild_steel", None);
            let blank = sm
                .get("blanks")
                .and_then(Value::as_array)
                .and_then(|a| a.first())
                .and_then(Value::as_object);
            row["unfold_passed"] = serde_json::json!(unfold.passed);
            row["sheet_bends"] = serde_json::json!(
                blank
                    .and_then(|b| b.get("bends"))
                    .and_then(Value::as_array)
                    .map(|a| a.len())
                    .unwrap_or(0)
            );
            row["sheet_thickness"] = blank
                .and_then(|b| b.get("thickness_mm"))
                .cloned()
                .unwrap_or(Value::Null);
            row["sheet_flat_ok"] = serde_json::json!(
                blank
                    .and_then(|b| b.get("flat_pattern"))
                    .and_then(Value::as_object)
                    .is_some()
            );
        }

        if rel.contains("edm_features") {
            let edm = detect_edm_geometry(&geom, None)
                .unwrap_or_else(|e| panic!("detect_edm_geometry failed on {rel}: {e}"));
            row["edm_profiles"] = serde_json::json!(
                edm.get("profiles").and_then(Value::as_array).map(|a| a.len()).unwrap_or(0)
            );
            row["edm_teeth"] = serde_json::json!(
                edm.get("teeth").and_then(Value::as_array).map(|a| a.len()).unwrap_or(0)
            );
        }

        if rel.contains("/pmi/") {
            let pmi = read_pmi(&path, None, true);
            row["pmi_has_data"] = serde_json::json!(
                pmi.get("has_pmi").and_then(Value::as_bool).unwrap_or(false)
            );
            row["pmi_dim_count"] = serde_json::json!(
                pmi.get("dimensions").and_then(Value::as_array).map(|a| a.len()).unwrap_or(0)
            );
            row["pmi_gtol_count"] = serde_json::json!(
                pmi.get("geometric_tolerances").and_then(Value::as_array).map(|a| a.len()).unwrap_or(0)
            );
        }

        dump.insert(rel.to_string(), row);
    }

    maybe_dump("classifier_geom", &Value::Object(dump));
}

#[test]
fn dense_perforated_bent_sheet_panel_classifies_linearly_and_accurately() {
    use sc_occ::solidcore_ops::affine::{rotation, translation};
    use sc_occ::solidcore_ops::boolean::{boolean, BooleanOp};
    use sc_occ::solidcore_ops::{make_box, make_cylinder, Body};
    use solidcore_record::brep::{
        Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region,
        Shell, Surface, Vertex, VERSION,
    };
    use std::f64::consts::{FRAC_PI_2, TAU};
    use std::sync::Arc;
    use std::time::Instant;

    static BRIDGE: StubLatheCamBridge = StubLatheCamBridge;
    crate::register_lathe_cam_bridge(&BRIDGE);

    // Build a 342 x 265 x 1.5 mm sheet panel with 300 hexagonal cutouts (1,806 faces) + 2 bends
    // (~1,814 faces total), mirroring dense perforated enclosures like PT-015177 / PT-015178.
    let (width, height, thickness, nx, ny, n_sides) = (342.0_f64, 265.0_f64, 1.5_f64, 20usize, 15usize, 6usize);
    let tol = 1e-6;
    let pcurve_line = |a: [f64; 2], b: [f64; 2]| Curve2::Spline {
        knots: vec![0.0, 0.0, 1.0, 1.0],
        points: vec![a, b],
    };

    let mut vertices: Vec<Vertex> = Vec::new();
    let mut edges: Vec<Edge> = Vec::new();
    let mut faces: Vec<Face> = vec![
        Face {
            surface: Surface::Plane {
                origin: [0.0, 0.0, thickness],
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, 1.0, 0.0],
            },
            nurbs: None,
            domain: [[-10.0, width + 10.0], [-10.0, height + 10.0]],
            loops: Vec::new(),
        },
        Face {
            surface: Surface::Plane {
                origin: [0.0, 0.0, 0.0],
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, -1.0, 0.0],
            },
            nurbs: None,
            domain: [[-10.0, width + 10.0], [-height - 10.0, 10.0]],
            loops: Vec::new(),
        },
    ];

    let mut add_polygon_prism = |pts: &[[f64; 2]]| {
        let k = pts.len();
        let mut vb = Vec::with_capacity(k);
        let mut vt = Vec::with_capacity(k);
        for &[x, y] in pts {
            vb.push(vertices.len() as u32);
            vertices.push(Vertex { point: [x, y, 0.0], tolerance: tol });
            vt.push(vertices.len() as u32);
            vertices.push(Vertex { point: [x, y, thickness], tolerance: tol });
        }
        let mut eb = Vec::with_capacity(k);
        let mut et = Vec::with_capacity(k);
        let mut ev = Vec::with_capacity(k);
        for i in 0..k {
            let j = (i + 1) % k;
            eb.push(edges.len() as u32);
            edges.push(Edge {
                curve: Curve::Line { start: vertices[vb[i] as usize].point, end: vertices[vb[j] as usize].point },
                nurbs: None,
                interval: [0.0, 1.0],
                vertices: [vb[i], vb[j]],
                tolerance: tol,
                uses: Vec::new(),
            });
            et.push(edges.len() as u32);
            edges.push(Edge {
                curve: Curve::Line { start: vertices[vt[i] as usize].point, end: vertices[vt[j] as usize].point },
                nurbs: None,
                interval: [0.0, 1.0],
                vertices: [vt[i], vt[j]],
                tolerance: tol,
                uses: Vec::new(),
            });
            ev.push(edges.len() as u32);
            edges.push(Edge {
                curve: Curve::Line { start: vertices[vb[i] as usize].point, end: vertices[vt[i] as usize].point },
                nurbs: None,
                interval: [0.0, 1.0],
                vertices: [vb[i], vt[i]],
                tolerance: tol,
                uses: Vec::new(),
            });
        }
        let top_oes = (0..k)
            .map(|i| OrientedEdge {
                edge: et[i],
                forward: true,
                pcurve: pcurve_line(pts[i], pts[(i + 1) % k]),
            })
            .collect();
        faces[0].loops.push(Loop::Edges { edges: top_oes });

        let bot_oes = (0..k)
            .map(|step| {
                let i = k - 1 - step;
                let j = (i + 1) % k;
                OrientedEdge {
                    edge: eb[i],
                    forward: false,
                    pcurve: pcurve_line([pts[i][0], -pts[i][1]], [pts[j][0], -pts[j][1]]),
                }
            })
            .collect();
        faces[1].loops.push(Loop::Edges { edges: bot_oes });

        for i in 0..k {
            let j = (i + 1) % k;
            let dx = pts[j][0] - pts[i][0];
            let dy = pts[j][1] - pts[i][1];
            let len = dx.hypot(dy);
            let oes = vec![
                OrientedEdge { edge: eb[i], forward: true, pcurve: pcurve_line([0.0, 0.0], [len, 0.0]) },
                OrientedEdge { edge: ev[j], forward: true, pcurve: pcurve_line([len, 0.0], [len, thickness]) },
                OrientedEdge { edge: et[i], forward: false, pcurve: pcurve_line([0.0, thickness], [len, thickness]) },
                OrientedEdge { edge: ev[i], forward: false, pcurve: pcurve_line([0.0, 0.0], [0.0, thickness]) },
            ];
            faces.push(Face {
                surface: Surface::Plane {
                    origin: [pts[i][0], pts[i][1], 0.0],
                    u_axis: [dx / len, dy / len, 0.0],
                    v_axis: [0.0, 0.0, 1.0],
                },
                nurbs: None,
                domain: [[-1.0, len + 1.0], [-1.0, thickness + 1.0]],
                loops: vec![Loop::Edges { edges: oes }],
            });
        }
    };

    add_polygon_prism(&[[0.0, 0.0], [width, 0.0], [width, height], [0.0, height]]);
    let (mx, my) = (18.0, 18.0);
    let px = (width - 2.0 * mx) / nx as f64;
    let py = (height - 2.0 * my) / ny as f64;
    let rad = (px.min(py) * 0.34).max(1.5);
    for ix in 0..nx {
        for iy in 0..ny {
            let cx = mx + (ix as f64 + 0.5) * px;
            let cy = my + (iy as f64 + 0.5) * py;
            let poly: Vec<[f64; 2]> = (0..n_sides)
                .map(|s| {
                    let ang = -(s as f64) * TAU / n_sides as f64;
                    [cx + rad * ang.cos(), cy + rad * ang.sin()]
                })
                .collect();
            add_polygon_prism(&poly);
        }
    }

    let mut edge_remap: Vec<Option<u32>> = vec![None; edges.len()];
    let mut new_edges: Vec<Edge> = Vec::with_capacity(edges.len());
    let mut vert_remap: Vec<Option<u32>> = vec![None; vertices.len()];
    let mut new_vertices: Vec<Vertex> = Vec::with_capacity(vertices.len());
    for (fi, f) in faces.iter_mut().enumerate() {
        for (li, l) in f.loops.iter_mut().enumerate() {
            if let Loop::Edges { edges: oes } = l {
                for (pos, oe) in oes.iter_mut().enumerate() {
                    let old_e = oe.edge as usize;
                    let ne = if let Some(ne) = edge_remap[old_e] {
                        ne
                    } else {
                        let mut e = edges[old_e].clone();
                        e.uses.clear();
                        for slot in &mut e.vertices {
                            let old_v = *slot as usize;
                            let nv = if let Some(nv) = vert_remap[old_v] {
                                nv
                            } else {
                                let nv = new_vertices.len() as u32;
                                new_vertices.push(vertices[old_v].clone());
                                vert_remap[old_v] = Some(nv);
                                nv
                            };
                            *slot = nv;
                        }
                        let ne = new_edges.len() as u32;
                        new_edges.push(e);
                        edge_remap[old_e] = Some(ne);
                        ne
                    };
                    oe.edge = ne;
                    new_edges[ne as usize].uses.push(EdgeUseRef {
                        face: fi as u32,
                        r#loop: li as u32,
                        position: pos as u32,
                        upper: !oe.forward,
                    });
                }
            }
        }
    }

    let plate_brep = Brep {
        version: VERSION,
        tolerance: tol,
        regions: vec![
            Region { shells: vec![0], void: false },
            Region { shells: vec![0], void: false },
        ],
        shells: vec![Shell::Faces {
            faces: (0..faces.len() as u32)
                .map(|face| OrientedFace { face, forward: true })
                .collect(),
            wires: Vec::new(),
        }],
        faces,
        edges: new_edges,
        vertices: new_vertices,
    };
    let (plate_body, _) = Body::from_record(&plate_brep, true).expect("plate Body::from_record");

    let r_in = 1.5;
    let r_out = r_in + thickness;
    let make_flange = |side_y: f64, flip_y: bool| -> Body {
        let outer = make_cylinder([0.0, 0.0, 0.0], r_out, width).unwrap();
        let inner = make_cylinder([0.0, 0.0, -1.0], r_in, width + 2.0).unwrap();
        let tube = boolean(outer, inner, BooleanOp::Subtract).unwrap().unwrap();
        let clip = make_box([-r_out - 1.0, -r_out - 1.0, -1.0], [r_out + 1.0, r_out + 1.0, width + 2.0]).unwrap();
        let quarter = boolean(tube, clip, BooleanOp::Intersect).unwrap().unwrap();
        quarter.transform(&rotation([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], -FRAC_PI_2).unwrap()).unwrap();
        if flip_y {
            quarter.transform(&rotation([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], std::f64::consts::PI).unwrap()).unwrap();
            quarter.transform(&translation([0.0, side_y, r_out]).unwrap()).unwrap();
            let wall = make_box([0.0, side_y + r_in, r_out], [width, thickness, 40.0]).unwrap();
            boolean(quarter, wall, BooleanOp::Union).unwrap().unwrap()
        } else {
            quarter.transform(&translation([width, side_y, r_out]).unwrap()).unwrap();
            let wall = make_box([0.0, side_y - r_out, r_out], [width, thickness, 40.0]).unwrap();
            boolean(quarter, wall, BooleanOp::Union).unwrap().unwrap()
        }
    };
    let b1 = boolean(plate_body, make_flange(0.0, false), BooleanOp::Union).unwrap().unwrap();
    let bent = boolean(b1, make_flange(height, true), BooleanOp::Union).unwrap().unwrap();
    let (bent_rec, _) = bent.to_record().expect("bent to_record");
    let brep = Arc::new(bent_rec);
    assert!(brep.faces.len() > 1800, "expected >1800 faces, got {}", brep.faces.len());

    let started = Instant::now();
    let model = d2cnc_mfg_model::MfgPartModel::from_brep(Arc::clone(&brep))
        .expect("MfgPartModel::from_brep");
    let res = crate::classify_with_mfg_model(
        Arc::clone(&model),
        "dense_perforated_2bend_panel.step",
        None,
        None,
    );
    let elapsed = started.elapsed().as_secs_f64();

    assert_eq!(res.family, Some(crate::models::ProcessFamily::SHEET_METAL));
    assert_eq!(res.status, crate::models::ClassificationStatus::CLASSIFIED);
    let mfg = res.mfg_model.as_ref().and_then(Value::as_object).expect("mfg_model summary");
    assert_eq!(mfg.get("sheet_bend_count").and_then(Value::as_u64), Some(2));
    let prox_count = mfg
        .get("relation_counts")
        .and_then(|r| r.get("proximity"))
        .and_then(Value::as_u64)
        .unwrap_or(u64::MAX);
    assert!(
        prox_count < 3000,
        "proximity relations must remain bounded on dense perforated panels, got {prox_count}"
    );
    assert!(
        elapsed < 15.0,
        "dense 1,814-face 2-bend panel must classify in seconds (took {elapsed:.2}s)"
    );
}
