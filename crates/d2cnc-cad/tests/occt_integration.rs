//! Integration tests exercising `d2o-occt` against real `.step` / `.stp` fixtures in `test_files/`.

use std::path::{Path, PathBuf};

use d2cnc_cad::parse_step_header;

#[cfg(feature = "solidcore")]
use d2cnc_cad::{
    extract_brep_topology, is_occt_enabled, occt_version, read_step_file, tessellate_display_mesh,
    OcctDocument, OcctError, PointClassification, SurfaceType, TessellationOptions,
};

fn repo_root() -> PathBuf {
    // CARGO_MANIFEST_DIR = <repo>/rust/crates/d2o-occt
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(3)
        .expect("repo root")
        .to_path_buf()
}

fn fixture(rel: &str) -> PathBuf {
    repo_root().join("test_files").join(rel)
}

#[test]
fn pure_rust_header_parser_reads_real_step_fixtures() {
    for rel in [
        "fixture_demos/fixture_demo_hard_jaw_pocket_plate.step",
        "fixture_demos/fixture_demo_welded_t_bracket.step",
        "bracket1-part.stp",
    ] {
        let path = fixture(rel);
        let bytes = std::fs::read(&path).expect("read fixture");
        let meta = parse_step_header(&bytes);
        assert!(meta.entity_count > 10, "{rel} should contain STEP entities");
        assert!(
            meta.cartesian_point_bbox_mm.is_some(),
            "{rel} should yield a CARTESIAN_POINT fallback bbox"
        );
        assert!(meta.unit_scale_to_mm > 0.0);
    }
}

#[cfg(feature = "solidcore")]
mod kernel_tests {
    use super::*;

    #[test]
    fn occt_version_and_enabled_flag() {
        assert!(is_occt_enabled());
        let ver = occt_version().expect("geometry backend version");
        assert_eq!(ver, "solidcore-1.0.1");
    }

    #[test]
    fn read_single_part_step_and_check_metrics() {
        let path = fixture("fixture_demos/fixture_demo_hard_jaw_pocket_plate.step");
        let res = read_step_file(&path).expect("read STEP");
        assert_eq!(res.units, "mm");
        assert!(res.diagnostics.has_solids);
        assert_eq!(res.part_ids.len(), 1);
        assert!(!res.solids.is_empty());

        let solid = &res.solids[0];
        assert!(solid.exact, "expected exact valid closed solid");
        assert!(solid.valid_solid);
        assert!(solid.closed_shells);
        assert!(solid.volume_mm3 > 100.0, "volume={}", solid.volume_mm3);
        assert!(solid.surface_area_mm2 > 100.0, "area={}", solid.surface_area_mm2);
        assert!(solid.face_count >= 6);
        assert!(solid.edge_count >= 12);
        assert!(solid.bounding_box_mm.volume() > solid.volume_mm3);
        assert!(solid.principal_moments.is_some());
        assert!(solid.stock_frame.is_some());
    }

    #[test]
    fn export_node_step_roundtrip_and_sc_occ_interop() {
        let path = fixture("fixture_demos/fixture_demo_hard_jaw_pocket_plate.step");
        let bytes = std::fs::read(path).expect("read fixture");
        let doc = OcctDocument::from_step_bytes(&bytes).expect("load doc");
        let summary = doc.read_summary().expect("summary");
        let node_id = &summary.part_ids[0];

        // Export node to STEP bytes and re-read
        let exported = doc.export_node_step(node_id).expect("export STEP");
        assert!(
            std::str::from_utf8(&exported)
                .unwrap_or("")
                .contains("ISO-10303-21"),
            "exported bytes should be valid ISO-10303-21 STEP"
        );
        let roundtrip = OcctDocument::from_step_bytes(&exported)
            .expect("re-read exported STEP")
            .read_summary()
            .expect("roundtrip summary");
        assert_eq!(roundtrip.part_ids.len(), 1);
        let vol_diff = (roundtrip.solids[0].volume_mm3 - summary.solids[0].volume_mm3).abs();
        assert!(
            vol_diff < 1e-2 * summary.solids[0].volume_mm3.max(1.0),
            "roundtrip volume mismatch: orig={} rt={}",
            summary.solids[0].volume_mm3,
            roundtrip.solids[0].volume_mm3
        );

        // Verify direct sc-occ TopoDS_Shape interop via node_shape()
        let shape = doc.node_shape(Some(node_id)).expect("node_shape");
        assert!(!shape.IsNull());
        let mut props = d2cnc_cad::sc_occ::GProp::GProp_GProps::new();
        d2cnc_cad::sc_occ::BRepGProp::brepgprop::VolumeProperties(&shape, &mut props)
            .expect("sc_occ VolumeProperties");
        assert!((props.Mass().abs() - summary.solids[0].volume_mm3).abs() < 1e-2);
    }

    #[test]
    fn tessellate_display_mesh_produces_faces_normals_and_edges() {
        let bytes = std::fs::read(fixture("fixture_demos/fixture_demo_hard_jaw_pocket_plate.step"))
            .expect("read file");
        let res = tessellate_display_mesh(&bytes, &TessellationOptions::default())
            .expect("tessellate");
        assert_eq!(res.units, "mm");
        assert_eq!(res.meshes.len(), 1);

        let mesh = &res.meshes[0];
        assert!(mesh.vertex_count > 20);
        assert!(mesh.triangle_count > 10);
        assert_eq!(mesh.positions.len(), mesh.vertex_count * 3);
        assert_eq!(mesh.normals.len(), mesh.vertex_count * 3);
        assert_eq!(mesh.indices.len(), mesh.triangle_count * 3);
        assert_eq!(mesh.triangle_face_ids.len(), mesh.triangle_count);
        assert!(mesh.face_count >= 6);
        assert_eq!(mesh.face_ranges.len(), mesh.face_count);
        assert!(mesh.edge_count >= 12);
        assert_eq!(mesh.edge_offsets.len(), mesh.edge_count + 1);
        assert!(!mesh.edge_points.is_empty());

        // Every triangle index must be in bounds
        for &idx in &mesh.indices {
            assert!((idx as usize) < mesh.vertex_count);
        }
        // Sum of face_ranges counts equals triangle_count
        let total_from_ranges: u32 = mesh.face_ranges.iter().map(|r| r[1]).sum();
        assert_eq!(total_from_ranges as usize, mesh.triangle_count);
    }

    #[test]
    fn extract_brep_topology_faces_edges_and_holes() {
        let bytes = std::fs::read(fixture("fixture_demos/fixture_demo_hard_jaw_pocket_plate.step"))
            .expect("read file");
        let topo = extract_brep_topology(&bytes, None).expect("extract brep");
        assert!(topo.volume_mm3 > 100.0);
        assert!(topo.surface_area_mm2 > 100.0);
        assert!(topo.faces.len() >= 6);
        assert!(topo.edges.len() >= 12);

        let has_plane = topo.faces.iter().any(|f| f.surface_type == SurfaceType::Plane);
        let has_cyl = topo
            .faces
            .iter()
            .any(|f| f.surface_type == SurfaceType::Cylinder);
        assert!(has_plane, "pocket plate should contain planar faces");
        assert!(has_cyl, "pocket plate should contain cylindrical faces");
        assert!(
            topo.faces.iter().all(|f| !f.uv_samples.is_empty()),
            "every face should have UV samples"
        );
        assert!(
            topo.faces.iter().any(|f| !f.adjacent_face_ids.is_empty()),
            "face adjacency graph should be populated"
        );
    }

    #[test]
    fn solid_queries_point_ray_drop_cutter_obb_and_estimate() {
        let doc = OcctDocument::from_step_file(fixture(
            "fixture_demos/cnc_turning/fixture_demo_collet_pin.step",
        ))
        .expect("load collet pin");
        let bbox = doc.bounding_box(None).expect("bbox");
        let obb = doc.oriented_bounding_box(None).expect("obb");
        assert!(obb.volume_mm3 > 0.0);
        assert!(obb.extents[0] > 0.0 && obb.extents[1] > 0.0 && obb.extents[2] > 0.0);

        let est = doc
            .estimate_fine_mesh_triangles(None, 0.002)
            .expect("mesh estimate");
        assert!(est.face_count > 0);
        assert!(est.coarse_triangles > 0);
        assert!(est.estimated_triangles >= est.coarse_triangles);

        let center = bbox.center();
        // Far outside point must classify Outside
        let far = [bbox.max[0] + 100.0, bbox.max[1] + 100.0, bbox.max[2] + 100.0];
        assert_eq!(
            doc.classify_point(None, far, 1e-4).expect("classify far"),
            PointClassification::Outside
        );
        let d_far = doc.min_distance_to_point(None, far).expect("dist far");
        assert!(d_far.distance_mm > 100.0);

        // Ray from above center straight down (-Z) should hit the part
        let ray_origin = [center[0], center[1], bbox.max[2] + 50.0];
        let hit = doc
            .ray_intersect(None, ray_origin, [0.0, 0.0, -1.0])
            .expect("ray hit");
        assert!(hit.hit, "vertical ray above center should intersect solid");
        assert!(hit.face_id.is_some());
        assert!(hit.distance_mm >= 49.0);

        // Vertical ball drop-cutter at center should hit near top surface
        let drop = doc
            .drop_cutter_ball(None, center[0], center[1], 3.0, 0.05)
            .expect("drop cutter");
        assert!(drop.hit);
        assert!(drop.tip_z_mm <= bbox.max[2] + 0.1 && drop.tip_z_mm >= bbox.min[2] - 0.1);
    }

    #[test]
    fn assembly_multi_part_distance_and_interference() {
        let doc = OcctDocument::from_step_file(fixture("as1_pe.stp")).expect("load as1_pe.stp");
        let summary = doc.read_summary().expect("summary");
        assert!(
            summary.part_ids.len() >= 5,
            "as1_pe.stp should have >= 5 assembly parts, got {:?}",
            summary.part_ids
        );
        let a = &summary.part_ids[0];
        let b = &summary.part_ids[1];

        let dist = doc.min_distance(a, b).expect("min_distance");
        assert!(dist.distance_mm.is_finite() && dist.distance_mm >= 0.0);
        assert!(dist.solution_count >= 1);

        let face_dist = doc
            .min_distance_faces(a, 0, b, 0)
            .expect("min_distance_faces");
        assert!(face_dist.distance_mm.is_finite() && face_dist.distance_mm >= 0.0);

        let inter = doc.interference(a, b).expect("interference");
        assert!(inter.common_volume_mm3.is_finite() && inter.common_volume_mm3 >= 0.0);

        // Multi-part display mesh should tessellate every mesh in tree order
        let mesh_res = doc
            .tessellate_display_mesh(&TessellationOptions::default())
            .expect("tessellate assembly");
        assert_eq!(mesh_res.meshes.len(), summary.solids.len());
        assert!(mesh_res.meshes.iter().all(|m| m.triangle_count > 0));

        // Single-node export from multi-part assembly should produce a single-part STEP
        let part_step = doc.export_node_step(a).expect("export assembly child");
        let rt = d2cnc_cad::read_step_bytes(&part_step).expect("read exported child");
        assert_eq!(rt.part_ids.len(), 1);

        // Missing node should return NodeNotFound
        let missing = doc.export_node_step("9.9.9").unwrap_err();
        assert!(matches!(missing, OcctError::NodeNotFound(_)));
    }

    #[test]
    fn multi_part_4pinplug_assembly_reads_all_solids() {
        let summary = read_step_file(fixture("4pinplug.stp")).expect("read 4pinplug.stp");
        assert!(
            summary.part_ids.len() >= 5,
            "4pinplug.stp should contain multiple parts, got {:?}",
            summary.part_ids
        );
        assert!(summary.total_volume_mm3 > 0.0);
        assert!(summary.total_surface_area_mm2 > 0.0);
        assert!(summary.overall_bounding_box_mm.is_some());
    }

    #[test]
    fn invalid_step_returns_error() {
        let err = OcctDocument::from_step_bytes(b"NOT A VALID STEP FILE").unwrap_err();
        assert!(matches!(err, OcctError::InvalidStep(_)));
    }
}
