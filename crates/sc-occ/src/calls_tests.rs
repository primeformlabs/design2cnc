//! A box check of the mesh, projection, normal and curvature calls (BRepTools::Clean, Poly_Triangulation,
//! Poly_PolygonOnTriangulation, GeomAPI_ProjectPointOnSurf, BRepGProp_Face, BRepLProp_SLProps curvature).

use crate::gp::{gp_Pnt, gp_Trsf, gp_Vec};
use crate::BRep::BRep_Tool;
use crate::BRepAdaptor::BRepAdaptor_Surface;
use crate::BRepGProp::BRepGProp_Face;
use crate::BRepLProp::BRepLProp_SLProps;
use crate::BRepMesh::BRepMesh_IncrementalMesh;
use crate::BRepPrimAPI::BRepPrimAPI_MakeBox;
use crate::BRepTools::breptools;
use crate::GeomAPI::GeomAPI_ProjectPointOnSurf;
use crate::TopAbs::TopAbs_ShapeEnum;
use crate::TopExp::TopExp_Explorer;
use crate::TopLoc::TopLoc_Location;
use crate::TopoDS::topods;

#[test]
fn box_mesh_projection_normal_calls() {
    let shape = BRepPrimAPI_MakeBox::new(10.0, 20.0, 30.0).unwrap().Shape().unwrap();
    let mesher = BRepMesh_IncrementalMesh::new(&shape, 0.5, false, 0.5, false).unwrap();
    assert!(mesher.IsDone());
    let centre = (5.0, 10.0, 15.0);
    let mut faces = 0;
    let mut explorer = TopExp_Explorer::new(&shape, TopAbs_ShapeEnum::TopAbs_FACE).unwrap();
    while explorer.More() {
        let face = topods::Face(&explorer.Current().unwrap()).unwrap();
        explorer.Next();
        faces += 1;
        let mut loc = TopLoc_Location::new();
        let tri = BRep_Tool::Triangulation(&face, &mut loc).unwrap().expect("a meshed face");
        assert!(tri.NbTriangles() > 0);
        let deflection = tri.Deflection();
        assert!(deflection.is_finite() && (0.0..=0.5).contains(&deflection), "{deflection}");
        assert!(tri.HasUVNodes());
        let uv = tri.UVNode(1).unwrap();
        assert!(tri.UVNode(0).is_err() && tri.UVNode(tri.NbNodes() + 1).is_err());

        let mut edges = TopExp_Explorer::new(&face, TopAbs_ShapeEnum::TopAbs_EDGE).unwrap();
        let mut polygons = 0;
        while edges.More() {
            let edge = topods::Edge(&edges.Current().unwrap()).unwrap();
            edges.Next();
            if let Some(poly) = BRep_Tool::PolygonOnTriangulation(&edge, &tri, &loc).unwrap() {
                polygons += 1;
                assert!(poly.NbNodes() >= 2);
                for index in 1..=poly.NbNodes() {
                    let node = poly.Node(index).unwrap();
                    assert!(node >= 1 && node <= tri.NbNodes());
                }
                assert!(poly.Node(poly.NbNodes() + 1).is_err());
            }
        }
        assert_eq!(polygons, 4);

        // cadquery Face.normalAt(point): project a mesh node on the surface, then BRepGProp_Face.Normal.
        let node = tri.Node(1).unwrap().Transformed(&loc.Transformation());
        let surface = BRep_Tool::Surface(&face).unwrap();
        let projector = GeomAPI_ProjectPointOnSurf::new(&node, &surface).unwrap();
        assert!(projector.IsDone());
        assert!(projector.NbPoints().unwrap() >= 1);
        assert!(projector.LowerDistance().unwrap() < 1e-9);
        let (u, v) = projector.LowerDistanceParameters().unwrap();
        assert!(projector.NearestPoint().unwrap().Distance(&node) < 1e-9);
        let mut point = gp_Pnt::new(0.0, 0.0, 0.0);
        let mut vector = gp_Vec::new(0.0, 0.0, 0.0);
        BRepGProp_Face::new(&face).unwrap().Normal(u, v, &mut point, &mut vector).unwrap();
        assert!(point.Distance(&node) < 1e-9);
        let size = vector.Magnitude();
        assert!(size > 1e-12);
        let outward = (point.X() - centre.0) * vector.X()
            + (point.Y() - centre.1) * vector.Y()
            + (point.Z() - centre.2) * vector.Z();
        assert!(outward > 0.0, "the normal of a box face points out");
        let moved = vector.Transformed(&gp_Trsf::default());
        assert!((moved.Magnitude() - size).abs() < 1e-9);
        // The UV node gives a point on the face too.
        let mut uv_point = gp_Pnt::new(0.0, 0.0, 0.0);
        BRepGProp_Face::new(&face).unwrap().Normal(uv.X(), uv.Y(), &mut uv_point, &mut vector).unwrap();
        assert!(uv_point.Distance(&tri.Node(1).unwrap()) < 1e-9);

        let adaptor = BRepAdaptor_Surface::new(&face).unwrap();
        let mut props = BRepLProp_SLProps::new(&adaptor, u, v, 2, 1e-7).unwrap();
        assert!(props.IsCurvatureDefined());
        assert!(props.MinCurvature().unwrap().abs() < 1e-12);
        assert!(props.MaxCurvature().unwrap().abs() < 1e-12);
        let normal = props.Normal().unwrap().Transformed(&gp_Trsf::default());
        assert!((normal.X().abs() + normal.Y().abs() + normal.Z().abs() - 1.0).abs() < 1e-9);
    }
    assert_eq!(faces, 6);

    breptools::Clean(&shape).unwrap();
    breptools::Clean_with_force(&shape, true).unwrap();
    let mut explorer = TopExp_Explorer::new(&shape, TopAbs_ShapeEnum::TopAbs_FACE).unwrap();
    let face = topods::Face(&explorer.Current().unwrap()).unwrap();
    explorer.Next();
    let mut loc = TopLoc_Location::new();
    assert!(BRep_Tool::Triangulation(&face, &mut loc).unwrap().is_none(), "Clean removes the mesh");
}

#[test]
fn rigid_proper_detection_accepts_rigid_and_rejects_non_rigid() {
    use crate::gp::{gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir};

    assert!(gp_Trsf::new().is_rigid_proper());

    let mut t = gp_Trsf::new();
    t.SetTranslation(&gp_Vec::new(12.5, -34.0, 56.25)).unwrap();
    assert!(t.is_rigid_proper());

    let mut r = gp_Trsf::new();
    let ax1 = gp_Ax1::new(&gp_Pnt::new(3.0, -4.0, 5.0), &gp_Dir::new(1.0, 2.0, -3.0).unwrap());
    r.SetRotation(&ax1, 1.234567).unwrap();
    assert!(r.is_rigid_proper());
    assert!(r.Multiplied(&t).is_rigid_proper());

    let from_sys = gp_Ax3::new_pn(
        &gp_Pnt::new(1.0, 2.0, 3.0),
        &gp_Dir::new(0.3, -0.4, 0.866).unwrap(),
    )
    .unwrap();
    let to_sys = gp_Ax3::new_pn(&gp_Pnt::new(-5.0, 7.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap())
        .unwrap();
    let mut xf = gp_Trsf::new();
    xf.SetTransformation(&from_sys, &to_sys).unwrap();
    assert!(xf.is_rigid_proper());

    // Mirror (det = -1) must be rejected.
    let mut mirror = gp_Trsf::new();
    let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(1.0, 0.0, 0.0).unwrap()).unwrap();
    mirror.SetMirror(&ax2).unwrap();
    assert!(!mirror.is_rigid_proper());

    // Uniform scale != 1 must be rejected.
    let mut scale = gp_Trsf::new();
    scale
        .SetValues(2.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0)
        .unwrap();
    assert!(!scale.is_rigid_proper());

    // Non-uniform scale must be rejected.
    let mut non_unif = gp_Trsf::new();
    non_unif
        .SetValues(1.0, 0.0, 0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0)
        .unwrap();
    assert!(!non_unif.is_rigid_proper());

    // Shear with det = 1 must be rejected.
    let mut shear = gp_Trsf::new();
    shear
        .SetValues(1.0, 0.25, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0)
        .unwrap();
    assert!(!shear.is_rigid_proper());
}

fn assert_shapes_geometrically_equivalent(
    label: &str,
    fast: &crate::TopoDS::TopoDS_Shape,
    reference: &crate::TopoDS::TopoDS_Shape,
) {
    use crate::Bnd::Bnd_Box;
    use crate::BRepBndLib::brepbndlib;
    use crate::BRepGProp::brepgprop;
    use crate::GProp::GProp_GProps;

    // 1. Validate portable B-Rep structure, lazy kernel Body::from_record, and BRepCheck_Analyzer.
    let fast_body = fast.materialized_body().unwrap().expect("fast shape body");
    fast_body
        .brep
        .validate()
        .unwrap_or_else(|e| panic!("{label}: fast brep failed validate(): {e}"));
    fast_body
        .body_and_order()
        .unwrap_or_else(|e| panic!("{label}: fast brep failed Body::from_record: {e}"));
    assert!(
        crate::BRepCheck::BRepCheck_Analyzer::new(fast)
            .unwrap()
            .IsValid(),
        "{label}: fast shape failed BRepCheck_Analyzer!"
    );

    // 2. Compare exact bounding boxes.
    let mut bb_fast = Bnd_Box::new();
    let mut bb_ref = Bnd_Box::new();
    brepbndlib::AddOptimal(fast, &mut bb_fast).unwrap();
    brepbndlib::AddOptimal(reference, &mut bb_ref).unwrap();
    let bf = bb_fast.Get().unwrap();
    let br = bb_ref.Get().unwrap();
    let tol_bb = 1e-5;
    assert!(
        (bf.0 - br.0).abs() <= tol_bb
            && (bf.1 - br.1).abs() <= tol_bb
            && (bf.2 - br.2).abs() <= tol_bb
            && (bf.3 - br.3).abs() <= tol_bb
            && (bf.4 - br.4).abs() <= tol_bb
            && (bf.5 - br.5).abs() <= tol_bb,
        "{label}: bbox mismatch fast={bf:?} ref={br:?}"
    );

    // 3. Compare solid volume and surface area.
    let mut vol_fast = GProp_GProps::new();
    let mut vol_ref = GProp_GProps::new();
    brepgprop::VolumeProperties(fast, &mut vol_fast).unwrap();
    brepgprop::VolumeProperties(reference, &mut vol_ref).unwrap();
    let v_tol = 1e-4 * vol_ref.Mass().abs().max(1.0);
    assert!(
        (vol_fast.Mass() - vol_ref.Mass()).abs() <= v_tol,
        "{label}: volume mismatch fast={} ref={}",
        vol_fast.Mass(),
        vol_ref.Mass()
    );

    let mut area_fast = GProp_GProps::new();
    let mut area_ref = GProp_GProps::new();
    brepgprop::SurfaceProperties(fast, &mut area_fast).unwrap();
    brepgprop::SurfaceProperties(reference, &mut area_ref).unwrap();
    let a_tol = 1e-4 * area_ref.Mass().abs().max(1.0);
    assert!(
        (area_fast.Mass() - area_ref.Mass()).abs() <= a_tol,
        "{label}: area mismatch fast={} ref={}",
        area_fast.Mass(),
        area_ref.Mass()
    );

    // 4. Compare every vertex coordinate (in canonical order).
    let ref_body = reference
        .materialized_body()
        .unwrap()
        .expect("ref shape body");
    assert_eq!(
        fast_body.brep.vertices.len(),
        ref_body.brep.vertices.len(),
        "{label}: vertex count mismatch"
    );
    for (vi, (vf, vr)) in fast_body
        .brep
        .vertices
        .iter()
        .zip(ref_body.brep.vertices.iter())
        .enumerate()
    {
        for axis in 0..3 {
            assert!(
                (vf.point[axis] - vr.point[axis]).abs() <= 1e-7,
                "{label}: vertex {vi} axis {axis} mismatch fast={:?} ref={:?}",
                vf.point,
                vr.point
            );
        }
    }

    // 5. Compare surface points and outward normals at mid-UV on every face.
    assert_eq!(
        fast_body.brep.faces.len(),
        ref_body.brep.faces.len(),
        "{label}: face count mismatch"
    );
    let mut exp_f = TopExp_Explorer::new(fast, TopAbs_ShapeEnum::TopAbs_FACE).unwrap();
    let mut exp_r = TopExp_Explorer::new(reference, TopAbs_ShapeEnum::TopAbs_FACE).unwrap();
    let mut fi = 0usize;
    while exp_f.More() && exp_r.More() {
        let ff = topods::Face(&exp_f.Current().unwrap()).unwrap();
        let fr = topods::Face(&exp_r.Current().unwrap()).unwrap();
        exp_f.Next();
        exp_r.Next();
        let af = BRepAdaptor_Surface::new(&ff).unwrap();
        let ar = BRepAdaptor_Surface::new(&fr).unwrap();
        let u = 0.5 * (af.FirstUParameter() + af.LastUParameter());
        let v = 0.5 * (af.FirstVParameter() + af.LastVParameter());
        let mut pf = gp_Pnt::new(0.0, 0.0, 0.0);
        let mut nf = gp_Vec::new(0.0, 0.0, 0.0);
        let mut pr = gp_Pnt::new(0.0, 0.0, 0.0);
        let mut nr = gp_Vec::new(0.0, 0.0, 0.0);
        BRepGProp_Face::new(&ff)
            .unwrap()
            .Normal(u, v, &mut pf, &mut nf)
            .unwrap();
        let ur = 0.5 * (ar.FirstUParameter() + ar.LastUParameter());
        let vr = 0.5 * (ar.FirstVParameter() + ar.LastVParameter());
        BRepGProp_Face::new(&fr)
            .unwrap()
            .Normal(ur, vr, &mut pr, &mut nr)
            .unwrap();
        assert!(
            pf.Distance(&pr) <= 1e-5,
            "{label}: face {fi} mid-UV point mismatch fast=({},{},{}) ref=({},{},{})",
            pf.X(),
            pf.Y(),
            pf.Z(),
            pr.X(),
            pr.Y(),
            pr.Z()
        );
        let nf_mag = nf.Magnitude();
        let nr_mag = nr.Magnitude();
        if nf_mag > 1e-9 && nr_mag > 1e-9 {
            let cos_ang = (nf.X() * nr.X() + nf.Y() * nr.Y() + nf.Z() * nr.Z()) / (nf_mag * nr_mag);
            assert!(
                cos_ang >= 1.0 - 1e-7,
                "{label}: face {fi} normal angle mismatch cos={cos_ang}"
            );
        }
        fi += 1;
    }
}

#[test]
fn rigid_transform_fast_path_matches_solidcore_and_supports_booleans() {
    use crate::gp::{gp_Ax1, gp_Ax2, gp_Dir};
    use crate::BRepAlgoAPI::BRepAlgoAPI_Cut;
    use crate::BRepBuilderAPI::BRepBuilderAPI_Transform;
    use crate::BRepGProp::brepgprop;
    use crate::BRepPrimAPI::{BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder};
    use crate::GProp::GProp_GProps;
    use crate::TopoDS::TopoDS_Shape;

    // Arbitrary 3D rigid motion (rotation around skewed axis + translation).
    let mut rot = gp_Trsf::new();
    let ax1 = gp_Ax1::new(
        &gp_Pnt::new(7.5, -12.0, 4.25),
        &gp_Dir::new(0.3, -0.7, 0.65).unwrap(),
    );
    rot.SetRotation(&ax1, 1.17).unwrap();
    let mut trans = gp_Trsf::new();
    trans.SetTranslation(&gp_Vec::new(-25.0, 18.5, 42.0)).unwrap();
    let rigid = trans.Multiplied(&rot);
    assert!(rigid.is_rigid_proper());

    let origin_ax2 =
        gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()).unwrap();
    let shapes: Vec<(&str, TopoDS_Shape)> = vec![
        (
            "box",
            BRepPrimAPI_MakeBox::new(12.0, 18.0, 24.0)
                .unwrap()
                .Shape()
                .unwrap(),
        ),
        (
            "cylinder",
            BRepPrimAPI_MakeCylinder::new(&origin_ax2, 10.0, 35.0)
                .unwrap()
                .Shape()
                .unwrap(),
        ),
        (
            "cone",
            BRepPrimAPI_MakeCone::new(&origin_ax2, 12.0, 5.0, 22.0)
                .unwrap()
                .Shape()
                .unwrap(),
        ),
    ];

    for (name, shape) in &shapes {
        let fast = BRepBuilderAPI_Transform::new(shape, &rigid, true)
            .unwrap()
            .Shape()
            .unwrap();
        let ref_body = shape
            .materialized_body()
            .unwrap()
            .unwrap()
            .transformed_via_solidcore(&rigid)
            .unwrap();
        let reference = TopoDS_Shape::from_body(ref_body);
        assert_shapes_geometrically_equivalent(name, &fast, &reference);
    }

    // Verify downstream SolidCore boolean on a rigid-transformed solid matches reference!
    let cyl_fast = BRepBuilderAPI_Transform::new(&shapes[1].1, &rigid, true)
        .unwrap()
        .Shape()
        .unwrap();
    let cyl_ref_body = shapes[1]
        .1
        .materialized_body()
        .unwrap()
        .unwrap()
        .transformed_via_solidcore(&rigid)
        .unwrap();
    let cyl_ref = TopoDS_Shape::from_body(cyl_ref_body);

    let cutter_local = BRepPrimAPI_MakeBox::new(20.0, 20.0, 15.0)
        .unwrap()
        .Shape()
        .unwrap();
    let cutter = BRepBuilderAPI_Transform::new(&cutter_local, &rigid, true)
        .unwrap()
        .Shape()
        .unwrap();

    let cut_fast = BRepAlgoAPI_Cut::new(&cyl_fast, &cutter)
        .unwrap()
        .Shape()
        .unwrap();
    let cut_ref = BRepAlgoAPI_Cut::new(&cyl_ref, &cutter)
        .unwrap()
        .Shape()
        .unwrap();
    let mut vf = GProp_GProps::new();
    let mut vr = GProp_GProps::new();
    brepgprop::VolumeProperties(&cut_fast, &mut vf).unwrap();
    brepgprop::VolumeProperties(&cut_ref, &mut vr).unwrap();
    assert!(
        (vf.Mass() - vr.Mass()).abs() <= 1e-3,
        "boolean cut after rigid transform mismatch: fast={} ref={}",
        vf.Mass(),
        vr.Mass()
    );

    // Verify non-rigid transforms (mirror + uniform scale) cleanly fall back to SolidCore.
    let mut mirror = gp_Trsf::new();
    let plane = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(1.0, 0.0, 0.0).unwrap()).unwrap();
    mirror.SetMirror(&plane).unwrap();
    let mirrored = BRepBuilderAPI_Transform::new(&shapes[0].1, &mirror, true)
        .unwrap()
        .Shape()
        .unwrap();
    let mut vm = GProp_GProps::new();
    brepgprop::VolumeProperties(&mirrored, &mut vm).unwrap();
    assert!((vm.Mass().abs() - 12.0 * 18.0 * 24.0).abs() <= 1e-3);

    let mut scale2 = gp_Trsf::new();
    scale2
        .SetValues(2.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0)
        .unwrap();
    let scaled = BRepBuilderAPI_Transform::new(&shapes[0].1, &scale2, true)
        .unwrap()
        .Shape()
        .unwrap();
    let mut vs = GProp_GProps::new();
    brepgprop::VolumeProperties(&scaled, &mut vs).unwrap();
    assert!((vs.Mass() - 8.0 * 12.0 * 18.0 * 24.0).abs() <= 1e-2);
}

#[test]
fn rigid_transform_fast_path_matches_solidcore_on_step_shaft() {
    use crate::gp::{gp_Ax1, gp_Dir};
    use crate::BRepBuilderAPI::BRepBuilderAPI_Transform;
    use crate::IFSelect::IFSelect_ReturnStatus;
    use crate::STEPControl::STEPControl_Reader;
    use crate::TopoDS::TopoDS_Shape;

    let step_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../test_files/local-bench/stepped_shaft_20_14.step");
    if !step_path.exists() {
        return;
    }
    let bytes = std::fs::read(&step_path).expect("read stepped_shaft_20_14.step");
    let mut reader = STEPControl_Reader::new();
    assert_eq!(
        reader.ReadBytes(&bytes).unwrap(),
        IFSelect_ReturnStatus::IFSelect_RetDone
    );
    assert!(reader.TransferRoots().unwrap() >= 1);
    let shape = reader.OneShape().unwrap();

    // Rotate 90 deg about X + translate (matches lathe canonical Z-alignment).
    let mut rigid = gp_Trsf::new();
    let ax1 = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(1.0, 0.0, 0.0).unwrap());
    rigid.SetRotation(&ax1, std::f64::consts::FRAC_PI_2).unwrap();
    let mut t = gp_Trsf::new();
    t.SetTranslation(&gp_Vec::new(0.0, 0.0, -50.0)).unwrap();
    let rigid = t.Multiplied(&rigid);

    let fast = BRepBuilderAPI_Transform::new(&shape, &rigid, true)
        .unwrap()
        .Shape()
        .unwrap();
    let ref_body = shape
        .materialized_body()
        .unwrap()
        .unwrap()
        .transformed_via_solidcore(&rigid)
        .unwrap();
    let reference = TopoDS_Shape::from_body(ref_body);
    assert_shapes_geometrically_equivalent("stepped_shaft_20_14", &fast, &reference);
}
