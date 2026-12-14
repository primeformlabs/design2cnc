#![cfg(feature = "solidcore")]

use d2cnc_cad::{OcctDocument, PointClassification, SurfaceType, TessellationOptions};
use std::path::Path;

const POCKET: &str = "fixture_demos/fixture_demo_hard_jaw_pocket_plate.step";
const PIN: &str = "fixture_demos/cnc_turning/fixture_demo_collet_pin.step";
const CROSS_DRILLED: &str =
    "fixture_demos/cnc_turning/fixture_demo_turnmill_cross_drilled_sleeve.step";
const BRACKET: &str = "bracket1-part.stp";
const ASSEMBLY: &str = "4pinplug.stp";
const FIXTURES: &[&str] = &["block.stp", POCKET, PIN, CROSS_DRILLED, ASSEMBLY, BRACKET];

fn fixture(name: &str) -> Vec<u8> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../test_files");
    std::fs::read(root.join(name)).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} versus {expected}, tolerance {tolerance}"
    );
}

#[test]
fn real_step_fixtures_keep_mesh_and_topology_ids_aligned() {
    assert_eq!(d2cnc_cad::active_kernel_name(), "solidcore");
    for &name in FIXTURES {
        let doc =
            OcctDocument::from_step_bytes(&fixture(name)).unwrap_or_else(|e| panic!("{name}: {e}"));
        let read = doc.read_summary().expect("summary");
        assert_eq!(read.diagnostics.reader_mode, "solidcore_step");
        assert_eq!(
            read.diagnostics.occt_version.as_deref(),
            Some("solidcore-1.0.1")
        );
        assert_eq!(read.part_ids, read.tree.collect_part_ids());
        if name == ASSEMBLY {
            assert!(read.part_ids.len() >= 5);
            let (whole, _) = doc.solidcore_node_brep(None).expect("assembly record");
            whole.validate().expect("valid compound B-rep indices");
            assert_eq!(whole.faces.len(), read.total_face_count);
        }
        let part = &read.solids[0];
        assert!(
            part.volume_mm3 > 0.0,
            "{name}: {:?}",
            read.diagnostics.warnings
        );
        assert_eq!(
            doc.bounding_box(Some("0")).unwrap(),
            part.assembly_bounds_mm
        );
        let node_id = Some(part.node_id.as_str());
        let (brep, placement) = doc.solidcore_node_brep(node_id).expect("phase 2 B-rep");
        assert_eq!(placement, part.transform);
        let top = doc
            .extract_brep_topology(node_id)
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(top.faces.len(), brep.faces.len());
        assert_eq!(top.edges.len(), brep.edges.len());
        assert!(top.faces.iter().all(|f| !f.uv_samples.is_empty()), "{name}");
        if name == POCKET {
            assert!(!top.hole_candidates.is_empty());
            assert!(top
                .faces
                .iter()
                .any(|f| f.surface_type == SurfaceType::Cylinder
                    && f.min_concave_radius_mm.is_some()));
        }
        for cylinder in top
            .faces
            .iter()
            .filter(|face| face.surface_type == SurfaceType::Cylinder)
        {
            let origin = cylinder.origin.unwrap();
            let (x, y, z) = (
                cylinder.x_dir.unwrap(),
                cylinder.y_dir.unwrap(),
                cylinder.axis.unwrap(),
            );
            let radius = cylinder.radius_mm.unwrap();
            let tolerance = if name == BRACKET { 0.001 } else { 1e-7 };
            for sample in &cylinder.uv_samples {
                for i in 0..3 {
                    near(
                        sample.point[i],
                        origin[i]
                            + radius * (x[i] * sample.u.cos() + y[i] * sample.u.sin())
                            + z[i] * sample.v,
                        tolerance,
                    );
                }
            }
        }
        let opts = TessellationOptions {
            node_id: node_id.map(str::to_owned),
            max_edge_points: 5,
            ..Default::default()
        };
        let display = doc
            .tessellate_display_mesh(&opts)
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(display.meshes.len(), 1);
        let mesh = &display.meshes[0];
        assert_eq!(mesh.face_count, top.faces.len());
        assert_eq!(mesh.edge_count, top.edges.len());
        assert!(mesh
            .edge_offsets
            .windows(2)
            .all(|pair| pair[1] - pair[0] <= 5));
        for (id, &[start, count]) in mesh.face_ranges.iter().enumerate() {
            assert_eq!(top.faces[id].id as usize, id);
            assert!(count > 0);
            assert!(
                mesh.triangle_face_ids[start as usize..(start + count) as usize]
                    .iter()
                    .all(|&f| f as usize == id)
            );
        }
        let step = doc
            .export_node_step(&part.node_id)
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        let exported = OcctDocument::from_step_bytes_solidcore(&step)
            .unwrap_or_else(|e| panic!("{name} roundtrip: {e}"));
        let roundtrip = exported.read_summary().unwrap();
        assert_eq!(roundtrip.part_ids.len(), 1);
        near(
            roundtrip.total_volume_mm3,
            part.volume_mm3,
            1e-4 * part.volume_mm3.max(1.0),
        );
        for (actual, expected) in exported
            .bounding_box(None)
            .unwrap()
            .min
            .into_iter()
            .chain(exported.bounding_box(None).unwrap().max)
            .zip(
                part.assembly_bounds_mm
                    .min
                    .into_iter()
                    .chain(part.assembly_bounds_mm.max),
            )
        {
            near(actual, expected, 0.01);
        }
    }
}

#[test]
fn placed_step_geometry_and_queries_use_world_millimetres() {
    use solidcore_ops::{affine, make_box};
    use solidcore_step::write::product::{products, ExportBody, ExportProduct, Header};

    let (record, _) = make_box([0.0; 3], [1.0; 3]).unwrap().to_record().unwrap();
    let root = ExportProduct {
        name: "Assembly".into(),
        bodies: vec![],
        children: vec![
            (
                1,
                affine::translation([3.0, 0.0, 0.0]).unwrap(),
                "First".into(),
            ),
            (
                1,
                affine::translation([3.5, 0.0, 0.0]).unwrap(),
                "Overlap".into(),
            ),
            (
                1,
                affine::then(
                    &affine::rotation([0.0; 3], [0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2)
                        .unwrap(),
                    &affine::translation([7.0, 0.0, 0.0]).unwrap(),
                )
                .unwrap(),
                "Separate".into(),
            ),
        ],
    };
    let part = ExportProduct {
        name: "Block".into(),
        bodies: vec![ExportBody {
            name: "Block".into(),
            record: &record,
            color: None,
            faces: vec![],
            layer: String::new(),
            material: None,
        }],
        children: vec![],
    };
    let step = products(&[root, part], 0, &Header::default())
        .unwrap()
        .replace(".MILLI.,.METRE.", ".CENTI.,.METRE.");
    let doc = OcctDocument::from_step_bytes_solidcore(step.as_bytes()).unwrap();
    let summary = doc.read_summary().unwrap();
    assert_eq!(summary.part_ids, ["0.0.0", "0.0.1", "0.0.2"]);
    near(summary.unit_scale_to_mm, 10.0, 1e-12);
    let a = &summary.solids[0];
    near(a.volume_mm3, 1000.0, 1e-6);
    near(a.transform[0][3], 30.0, 1e-8);
    near(summary.solids[2].transform[0][1], -1.0, 1e-8);
    near(a.center_of_mass_mm[0], 35.0, 1e-8);
    near(doc.bounding_box(Some("0")).unwrap().min[0], 30.0, 1e-8);
    near(doc.min_distance("0", "2").unwrap().distance_mm, 20.0, 1e-6);
    near(doc.min_distance("0", "1").unwrap().distance_mm, 0.0, 1e-6);
    near(
        doc.interference("0", "1").unwrap().common_volume_mm3,
        500.0,
        1e-5,
    );
    assert!(!doc.interference("0", "2").unwrap().intersects);
    near(
        doc.min_distance_to_point(Some("0"), [25.0, 5.0, 5.0])
            .unwrap()
            .distance_mm,
        5.0,
        1e-6,
    );
    assert_eq!(
        doc.classify_point(Some("0"), [35.0, 5.0, 5.0], 1e-6)
            .unwrap(),
        PointClassification::Inside
    );
    assert_eq!(
        doc.classify_point(Some("0"), [29.99, 5.0, 5.0], 0.02)
            .unwrap(),
        PointClassification::OnBoundary
    );
    let hit = doc
        .ray_intersect(None, [50.0, 5.0, 5.0], [3.0, 0.0, 0.0])
        .unwrap();
    assert!(hit.hit);
    near(hit.distance_mm, 10.0, 1e-6);
    assert!(hit.face_id.unwrap() >= (2 * a.face_count) as u32);
}
