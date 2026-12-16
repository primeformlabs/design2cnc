//! Anonymized SolidCore B-Rep regression tests for GitHub Issue #2333:
//!
//! 1. Horizontal open step fillet (`R1.2 mm` along a 30 mm × 14 mm deep open step):
//!    must be planned laterally from the open face (`>Z`) via multi-pass bull-nose or ball-nose
//!    profiling (`op57_bull_nose_fillet`), with 100% `made` faces, balanced stock volume, and
//!    zero `cannot_make` failures (instead of failing axial reach along the 30 mm fillet axis).
//! 2. Narrow (`5 mm`) and wide (`20 mm`) longitudinal channels with `R1.2 mm` horizontal floor
//!    fillets on both sides (`locator_w05_guide` / `locator_w20_guide` equivalents):
//!    `_level_prisms` must clear the full channel width above `floor + r` (`[floor + r, entry]`)
//!    and `op57_bull_nose_fillet` must clear the bottom floor fillets with clamped `sample_wall`,
//!    yielding 100% `made` faces and balanced `volume_balance` (`unexplained_mm3 <= 500` or
//!    `unexplained_share <= 2%`).
//! 3. Negative safety tests:
//!    - Overhung / ceiling-blocked horizontal `R1.2 mm` fillet MUST still fail (`not_made`).
//!    - Ultra-narrow deep filleted channel (2.5 mm wide × 25 mm deep, beyond all tool reach)
//!      MUST still fail (`not_made`).
//!    - Deep vertical corner fillet (`R1.2 mm × 40 mm` deep) inside a closed blind pocket with
//!      no perpendicular open floor MUST still fail (`not_made`).

#![cfg(feature = "solidcore")]

use d2cnc_cad::sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use d2cnc_cad::sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use d2cnc_cad::sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use d2cnc_cad::sc_occ::BRepGProp::brepgprop;
use d2cnc_cad::sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism};
use d2cnc_cad::sc_occ::GC::GC_MakeArcOfCircle;
use d2cnc_cad::sc_occ::GProp::GProp_GProps;
use d2cnc_cad::sc_occ::GeomAbs::GeomAbs_SurfaceType;
use d2cnc_cad::sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer};
use d2cnc_cad::sc_occ::TopAbs::TopAbs_ShapeEnum;
use d2cnc_cad::sc_occ::TopExp::TopExp_Explorer;
use d2cnc_cad::sc_occ::TopoDS::{topods, TopoDS_Shape};
use d2cnc_cad::sc_occ::gp::{gp_Pnt, gp_Vec};
use d2cnc_milling_cam::face_check::face_check;
use d2cnc_milling_cam::machining_feature_recognition::MachiningFeatureRecognizer;
use d2cnc_milling_cam::machining_plan::{MachiningGeometryPlanBuilder, PLAN_VERSION};
use d2cnc_milling_cam::machining_route_plan::{axial_handoff_operations, lathe_handoffs};
use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
use d2cnc_milling_cam::milling_catalogue::catalogue_options;
use d2cnc_milling_cam::milling_hole_methods::OwnedCutters;
use d2cnc_milling_cam::milling_step_document::{
    build_step_document, fast_review_check, UNEXPLAINED_MM3_LIMIT, UNEXPLAINED_SHARE_LIMIT,
};
use d2cnc_milling_cam::milling_surface_extraction::{with_step_reads, CqShape, StepReads};
use sc_py::IndexMap;
use serde_json::{json, Value};
use std::rc::Rc;
use std::sync::{Arc, Once};

fn init_stock_engine() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        d2cnc_milling_cam::cnc_stock::set_planning_engine(Some(Arc::new(|_, _, _| Ok(None))));
    });
}

fn catalogue_cutters_bt40(material_key: &str, family: &str) -> Vec<Value> {
    let raw_rows = d2cnc_toolcat::data::all_rows().expect("all_rows");
    let rows: Vec<Value> = raw_rows
        .into_iter()
        .map(|mut r| {
            let fam = r.get("family").and_then(Value::as_str).unwrap_or("").to_string();
            let sp = d2cnc_toolcat::d2o::specs(&r);
            if let Some(obj) = r.as_object_mut() {
                obj.insert(
                    "category".into(),
                    Value::String(d2cnc_toolcat::d2o::category(&fam).into()),
                );
                obj.insert("specs".into(), Value::Object(sp));
                obj.insert("active".into(), Value::Bool(true));
                obj.insert("version".into(), json!("test"));
            }
            r
        })
        .collect();

    let store = json!({
        "cutters": [],
        "holders": [
            {"id": "H-ER32", "name": "BT40 ER32 collet chuck", "holder_type": "ER collet chuck", "taper": "BT40", "size": "ER32", "range_min_mm": 2.0, "range_max_mm": 20.0, "gauge_length_mm": 70.0, "diameter_mm": 50.0, "quantity": 10},
            {"id": "H-ER20", "name": "BT40 ER20 collet chuck", "holder_type": "ER collet chuck", "taper": "BT40", "size": "ER20", "range_min_mm": 1.0, "range_max_mm": 13.0, "gauge_length_mm": 70.0, "diameter_mm": 34.0, "quantity": 10}
        ],
        "couplings": [
            {"id": "C-ER20-2", "category": "collet", "system": "ER20", "size_mm": 2.0, "quantity": 10},
            {"id": "C-ER20-3", "category": "collet", "system": "ER20", "size_mm": 3.0, "quantity": 10},
            {"id": "C-ER20-4", "category": "collet", "system": "ER20", "size_mm": 4.0, "quantity": 10},
            {"id": "C-ER20-6", "category": "collet", "system": "ER20", "size_mm": 6.0, "quantity": 10},
            {"id": "C-ER32-4", "category": "collet", "system": "ER32", "size_mm": 4.0, "quantity": 10},
            {"id": "C-ER32-6", "category": "collet", "system": "ER32", "size_mm": 6.0, "quantity": 10},
            {"id": "C-ER32-8", "category": "collet", "system": "ER32", "size_mm": 8.0, "quantity": 10},
            {"id": "C-ER32-10", "category": "collet", "system": "ER32", "size_mm": 10.0, "quantity": 10},
            {"id": "C-ER32-12", "category": "collet", "system": "ER32", "size_mm": 12.0, "quantity": 10},
            {"id": "C-ER32-16", "category": "collet", "system": "ER32", "size_mm": 16.0, "quantity": 10},
            {"id": "C-ER32-20", "category": "collet", "system": "ER32", "size_mm": 20.0, "quantity": 10}
        ],
        "studs": [{"id": "PS-BT40", "taper": "BT40", "standard": "MAS403-BT40-45", "quantity": 20}],
        "assemblies": []
    });
    let machines = json!({
        "profiles": [{
            "machine_id": "VMC-1",
            "machine_code": "VMC-1",
            "machine_name": "VMC-1",
            "status": "ready",
            "factory_id": null,
            "signature": "vmc1",
            "values": {
                "spindle_interface": "BT40",
                "pull_stud_standard": "MAS403-BT40-45",
                "max_tool_length_mm": 280.0,
                "max_tool_diameter_mm": 80.0,
                "maximum_spindle_speed_rpm": 10000.0,
                "through_spindle_coolant": false
            }
        }]
    });
    let materials = json!({
        "grades": [
            {"engine_material_key": material_key, "family": family, "properties": {"hardness_hrc": 30}}
        ]
    });
    catalogue_options(&rows, &store, &machines, &materials).expect("catalogue_options")
}

fn roundtrip_step_bytes(shape: &TopoDS_Shape, label: &str) -> (Vec<u8>, TopoDS_Shape) {
    let mut writer = STEPControl_Writer::new();
    writer.Transfer(shape, STEPControl_AsIs).unwrap();
    let step_bytes = writer.write_to_bytes(label).unwrap();
    let mut reader = STEPControl_Reader::new();
    reader.ReadBytes(&step_bytes).unwrap();
    reader.TransferRoots().unwrap();
    let imported = reader.OneShape().unwrap();
    let cq = CqShape {
        wrapped: Some(imported.clone()),
        ..Default::default()
    };
    cq.mesh(0.05, 0.25).expect("mesh");
    (step_bytes, imported)
}

fn extract_raw_holes(shape: &TopoDS_Shape) -> Vec<Value> {
    let mut raw_holes = Vec::new();
    if let Ok(mut faces) = TopExp_Explorer::new(shape, TopAbs_ShapeEnum::TopAbs_FACE) {
        let mut idx = 0i64;
        while faces.More() {
            if let Ok(cur) = faces.Current() {
                if let Ok(face) = topods::Face(&cur) {
                    if let Ok(surf) = BRepAdaptor_Surface::new(&face) {
                        if surf.GetType() == GeomAbs_SurfaceType::GeomAbs_Cylinder {
                            if let Ok(cyl) = surf.Cylinder() {
                                let radius = cyl.Radius();
                                let center = cyl.Location();
                                let dir = cyl.Axis().Direction();
                                let mut fp = GProp_GProps::new();
                                let _ = brepgprop::SurfaceProperties(&face, &mut fp);
                                let depth = if radius > 0.0 {
                                    fp.Mass() / (2.0 * std::f64::consts::PI * radius)
                                } else {
                                    0.0
                                };
                                raw_holes.push(json!({
                                    "face_id": format!("F{}", idx + 1),
                                    "diameter": ((radius * 2.0) * 100.0).round() / 100.0,
                                    "depth": if depth > 0.0 { json!((depth * 100.0).round() / 100.0) } else { Value::Null },
                                    "center": { "x": center.X(), "y": center.Y(), "z": center.Z() },
                                    "axis": { "x": dir.X(), "y": dir.Y(), "z": dir.Z() },
                                    "source": "cylindrical_surface",
                                }));
                            }
                        }
                    }
                }
            }
            faces.Next();
            idx += 1;
        }
    }
    raw_holes
}

struct FullPlanResult {
    plan: Value,
    face_check: Value,
    volume_balance: Value,
}

fn run_full_milling_plan(
    label: &str,
    step_bytes: Vec<u8>,
    shape: &TopoDS_Shape,
    material_key: &str,
    family: &str,
) -> FullPlanResult {
    init_stock_engine();
    let mut bnd = d2cnc_cad::sc_occ::Bnd::Bnd_Box::new();
    d2cnc_cad::sc_occ::BRepBndLib::brepbndlib::Add(shape, &mut bnd).unwrap();
    let (x0, y0, z0, x1, y1, z1) = bnd.Get().unwrap();
    let bbox = json!({
        "x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1, "z_min": z0, "z_max": z1,
        "length": x1 - x0, "width": y1 - y0, "height": z1 - z0
    });
    let mut vprops = GProp_GProps::new();
    let _ = brepgprop::VolumeProperties(shape, &mut vprops);
    let volume_mm3 = vprops.Mass();

    let raw_holes = extract_raw_holes(shape);
    let mf = MachiningFeatureRecognizer
        .recognize_from_shape(shape, &bbox, &raw_holes, Some(&[]))
        .expect("recognize_from_shape");

    let analysis = json!({
        "bounding_box": bbox,
        "holes": mf["holes"],
        "countersinks": mf["countersinks"],
        "machining_features": mf,
    });
    let sha = json!(format!("sha-{label}"));
    let rec = part_record(&Value::Null, &sha, "__body__", &sha, None, Some(&analysis)).unwrap();
    let base = json!({
        "step_sha256": sha,
        "bounding_box": bbox,
        "file_key": format!("{label}.step"),
        "volume": volume_mm3,
    });
    let geometry_data = with_part_record(&base, &rec, Some(true)).unwrap();
    let body = json!({
        "id": label,
        "material": material_key,
        "material_family": family,
        "material_grade": material_key,
        "process_type": "cnc_milling",
        "selected_configuration": {
            "material_family": family,
            "material_grade": material_key,
            "process": "cnc_milling"
        },
        "geometry_data": geometry_data,
    });

    let cutters = catalogue_cutters_bt40(material_key, family);
    let owned = OwnedCutters::__init__(cutters.clone(), None, None);
    let bytes_a = Arc::<[u8]>::from(step_bytes);
    let bytes_b = Arc::clone(&bytes_a);
    let reads = StepReads {
        private_artifact: Rc::new(move |_k: &str, _r: &str| Ok(bytes_a.to_vec())),
        part_step_contents: Rc::new(move |_f: &Value, _n: &str| Ok(bytes_b.to_vec())),
    };

    let plan = with_step_reads(Some(reads), || {
        MachiningGeometryPlanBuilder.build(&body, None, Some(&owned), "")
    })
    .expect("build milling plan");
    let plan_val = plan.to_dict();

    let mut part_for_check = mf.clone();
    part_for_check["bounding_box"] = bbox;
    part_for_check["volume"] = json!(volume_mm3);
    let fc = face_check(&part_for_check, &plan_val, Some(cutters.as_slice()), None)
        .expect("face_check");

    let fast = fast_review_check(&plan_val, &part_for_check, None).expect("fast_review_check");
    let doc = build_step_document(&plan_val, &part_for_check, None).expect("build_step_document");
    assert_eq!(
        doc["unexplained_mm3"], fast.volume_balance["unexplained_mm3"],
        "fast_review_check and build_step_document must agree on unexplained_mm3"
    );

    FullPlanResult {
        plan: plan_val,
        face_check: fc,
        volume_balance: fast.volume_balance,
    }
}

/// Build an extruded solid in the XZ plane extruded along +Y by `y_len`.
/// `segments`: sequence of edges forming a closed CCW loop in XZ (at y = 0).
fn extrude_xz_edges(
    edges: &[d2cnc_cad::sc_occ::TopoDS::TopoDS_Edge],
    y_len: f64,
) -> TopoDS_Shape {
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for edge in edges {
        wire_mk.Add(edge).unwrap();
    }
    let wire = wire_mk.Wire().unwrap();
    let face = BRepBuilderAPI_MakeFace::from_wire(&wire, true)
        .unwrap()
        .Face()
        .unwrap();
    BRepPrimAPI_MakePrism::new(&face, &gp_Vec::new(0.0, y_len, 0.0), false)
        .unwrap()
        .Shape()
        .unwrap()
}

fn line_xz(x0: f64, z0: f64, x1: f64, z1: f64) -> d2cnc_cad::sc_occ::TopoDS::TopoDS_Edge {
    BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(x0, 0.0, z0), &gp_Pnt::new(x1, 0.0, z1))
        .unwrap()
        .Edge()
        .unwrap()
}

fn arc_xz(
    x0: f64,
    z0: f64,
    xm: f64,
    zm: f64,
    x1: f64,
    z1: f64,
) -> d2cnc_cad::sc_occ::TopoDS::TopoDS_Edge {
    let curve = GC_MakeArcOfCircle::from_3pnts(
        &gp_Pnt::new(x0, 0.0, z0),
        &gp_Pnt::new(xm, 0.0, zm),
        &gp_Pnt::new(x1, 0.0, z1),
    )
    .unwrap()
    .Value()
    .unwrap();
    BRepBuilderAPI_MakeEdge::from_curve(&curve)
        .unwrap()
        .Edge()
        .unwrap()
}

/// Mode 1: Block 60 x 30 x 24 mm with an open half-lap step (X in [30, 60], Z in [10, 24], 14 mm deep,
/// 30 mm long along Y) and a horizontal concave R1.2 mm floor-to-wall fillet at (X=30, Z=10).
fn make_open_step_fillet_solid(r: f64, step_depth: f64, y_len: f64) -> TopoDS_Shape {
    let h = 24.0;
    let floor_z = h - step_depth;
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    // Concave quarter-circle center at (30 + r, floor_z + r), curving from (30, floor_z + r) to (30 + r, floor_z).
    let xm = 30.0 + r * (1.0 - s2);
    let zm = floor_z + r * (1.0 - s2);
    let edges = vec![
        line_xz(0.0, 0.0, 60.0, 0.0),
        line_xz(60.0, 0.0, 60.0, floor_z),
        line_xz(60.0, floor_z, 30.0 + r, floor_z),
        arc_xz(30.0 + r, floor_z, xm, zm, 30.0, floor_z + r),
        line_xz(30.0, floor_z + r, 30.0, h),
        line_xz(30.0, h, 0.0, h),
        line_xz(0.0, h, 0.0, 0.0),
    ];
    extrude_xz_edges(&edges, y_len)
}

/// Mode 2: Longitudinal through-channel along Y of width `chan_w` and depth `chan_d` in a block
/// of width `block_w`, height `block_h`, length `y_len`, with horizontal concave `r` floor fillets
/// along BOTH channel bottom corners.
fn make_filleted_channel_solid(
    block_w: f64,
    block_h: f64,
    y_len: f64,
    chan_w: f64,
    chan_d: f64,
    r: f64,
) -> TopoDS_Shape {
    let x_l = (block_w - chan_w) / 2.0;
    let x_r = x_l + chan_w;
    let floor_z = block_h - chan_d;
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    let l_xm = x_l + r * (1.0 - s2);
    let r_xm = x_r - r * (1.0 - s2);
    let zm = floor_z + r * (1.0 - s2);
    let edges = vec![
        line_xz(0.0, 0.0, block_w, 0.0),
        line_xz(block_w, 0.0, block_w, block_h),
        line_xz(block_w, block_h, x_r, block_h),
        line_xz(x_r, block_h, x_r, floor_z + r),
        arc_xz(x_r, floor_z + r, r_xm, zm, x_r - r, floor_z),
        line_xz(x_r - r, floor_z, x_l + r, floor_z),
        arc_xz(x_l + r, floor_z, l_xm, zm, x_l, floor_z + r),
        line_xz(x_l, floor_z + r, x_l, block_h),
        line_xz(x_l, block_h, 0.0, block_h),
        line_xz(0.0, block_h, 0.0, 0.0),
    ];
    extrude_xz_edges(&edges, y_len)
}

/// Negative 1: True T-slot undercut block (60 x 30 x 24 mm) with an internal cavity X in [20, 40],
/// Z in [8, 18] beneath a narrow neck X in [25, 35], Z in [18, 24] and R1.2 mm horizontal floor
/// fillets at (X=20, Z=8) and (X=40, Z=8). Blocked from +Z by the roof overhangs, blocked from
/// +/-X by the side walls, and 30 mm deep axially along Y -> genuinely unmachinable in 3-axis.
fn make_overhung_blocked_fillet_solid() -> TopoDS_Shape {
    let r = 1.2;
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    let d = r * (1.0 - s2);
    let edges = vec![
        line_xz(0.0, 0.0, 60.0, 0.0),
        line_xz(60.0, 0.0, 60.0, 24.0),
        line_xz(60.0, 24.0, 35.0, 24.0),
        line_xz(35.0, 24.0, 35.0, 18.0),
        line_xz(35.0, 18.0, 40.0, 18.0),
        line_xz(40.0, 18.0, 40.0, 8.0 + r),
        arc_xz(40.0, 8.0 + r, 40.0 - d, 8.0 + d, 40.0 - r, 8.0),
        line_xz(40.0 - r, 8.0, 20.0 + r, 8.0),
        arc_xz(20.0 + r, 8.0, 20.0 + d, 8.0 + d, 20.0, 8.0 + r),
        line_xz(20.0, 8.0 + r, 20.0, 18.0),
        line_xz(20.0, 18.0, 25.0, 18.0),
        line_xz(25.0, 18.0, 25.0, 24.0),
        line_xz(25.0, 24.0, 0.0, 24.0),
        line_xz(0.0, 24.0, 0.0, 0.0),
    ];
    extrude_xz_edges(&edges, 30.0)
}

/// Negative 3: Block 50 x 50 x 50 mm with a closed blind pocket 26 x 26 x 40 mm deep whose
/// vertical corners have R1.2 mm fillets (40 mm deep axially, no perpendicular open floor).
fn make_deep_closed_pocket_vertical_r12_solid() -> TopoDS_Shape {
    let outer = BRepPrimAPI_MakeBox::new(50.0, 50.0, 50.0)
        .unwrap()
        .Shape()
        .unwrap();
    // Rounded-rectangle pocket prism X in [12, 38], Y in [12, 38], Z in [10, 52] with R1.2 vertical corners.
    let r = 1.2;
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    let (x0, x1, y0, y1, z0) = (12.0, 38.0, 12.0, 38.0, 10.0);
    let line_xy = |ax: f64, ay: f64, bx: f64, by: f64| {
        BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(ax, ay, z0), &gp_Pnt::new(bx, by, z0))
            .unwrap()
            .Edge()
            .unwrap()
    };
    let arc_xy = |ax: f64, ay: f64, mx: f64, my: f64, bx: f64, by: f64| {
        let curve = GC_MakeArcOfCircle::from_3pnts(
            &gp_Pnt::new(ax, ay, z0),
            &gp_Pnt::new(mx, my, z0),
            &gp_Pnt::new(bx, by, z0),
        )
        .unwrap()
        .Value()
        .unwrap();
        BRepBuilderAPI_MakeEdge::from_curve(&curve)
            .unwrap()
            .Edge()
            .unwrap()
    };
    let d = r * (1.0 - s2);
    let edges = vec![
        line_xy(x0 + r, y0, x1 - r, y0),
        arc_xy(x1 - r, y0, x1 - d, y0 + d, x1, y0 + r),
        line_xy(x1, y0 + r, x1, y1 - r),
        arc_xy(x1, y1 - r, x1 - d, y1 - d, x1 - r, y1),
        line_xy(x1 - r, y1, x0 + r, y1),
        arc_xy(x0 + r, y1, x0 + d, y1 - d, x0, y1 - r),
        line_xy(x0, y1 - r, x0, y0 + r),
        arc_xy(x0, y0 + r, x0 + d, y0 + d, x0 + r, y0),
    ];
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for edge in &edges {
        wire_mk.Add(edge).unwrap();
    }
    let wire = wire_mk.Wire().unwrap();
    let face = BRepBuilderAPI_MakeFace::from_wire(&wire, true)
        .unwrap()
        .Face()
        .unwrap();
    let pocket_prism = BRepPrimAPI_MakePrism::new(&face, &gp_Vec::new(0.0, 0.0, 42.0), false)
        .unwrap()
        .Shape()
        .unwrap();
    BRepAlgoAPI_Cut::new(&outer, &pocket_prism)
        .unwrap()
        .Shape()
        .unwrap()
}

fn not_made_rows(fc: &Value) -> Vec<Value> {
    fc["rows"]
        .as_array()
        .expect("face_check rows")
        .iter()
        .filter(|r| r["status"] != json!("made"))
        .cloned()
        .collect()
}

fn assert_volume_balanced(label: &str, vb: &Value) {
    let unexp = vb["unexplained_mm3"].as_f64().unwrap_or(0.0);
    let share = vb["unexplained_share"].as_f64().unwrap_or(0.0);
    assert!(
        !(unexp > UNEXPLAINED_MM3_LIMIT && share > UNEXPLAINED_SHARE_LIMIT),
        "{label}: unexplained stock exceeds limit! unexp={unexp:.1} mm^3, share={:.2}%, vb={vb}",
        share * 100.0
    );
}

#[test]
fn issue_2333_mode1_open_step_r12_fillet_machined_laterally_on_steel_and_aluminum() {
    assert_eq!(PLAN_VERSION, "machining-geometry-plan-v35");

    // 1. Steel 4140 (14 mm deep x 30 mm long): multi-pass R1.0 bull-nose cuts the R1.2 open step fillet from >Z.
    let solid_14 = make_open_step_fillet_solid(1.2, 14.0, 30.0);
    let (step_14, imp_14) = roundtrip_step_bytes(&solid_14, "open_step_r12_14mm.step");
    let res_steel = run_full_milling_plan(
        "open_step_r12_steel",
        step_14,
        &imp_14,
        "steel_4140",
        "steel",
    );
    let unmade_steel = not_made_rows(&res_steel.face_check);
    assert!(
        unmade_steel.is_empty(),
        "steel open step R1.2 fillet must have 0 not_made faces, got: {unmade_steel:?}"
    );
    assert_volume_balanced("open_step_r12_steel", &res_steel.volume_balance);

    let bull_ops: Vec<&Value> = res_steel.plan["operations"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|op| op["params"]["bull_nose_fillet"] == json!(true))
        .collect();
    assert_eq!(bull_ops.len(), 1, "expected 1 op57_bull_nose_fillet op: {bull_ops:?}");
    assert_eq!(bull_ops[0]["status"], json!("ready"));
    assert_eq!(bull_ops[0]["params"]["face_selector"], json!(">Z"));
    let passes = bull_ops[0]["params"]["fillet_passes"].as_i64().unwrap_or(1);
    assert!(passes >= 2, "non-exact R1.0 on R1.2 must use multi-pass cusp sweep, got {passes}");

    // 2. Aluminum 6061 (10 mm deep x 30 mm long, material group N): ball-nose fallback (Ø2 6D,
    //    reach 12 mm >= 10 mm) cuts the R1.2 open step fillet cleanly with multi-pass cusp sweep.
    let solid_10 = make_open_step_fillet_solid(1.2, 10.0, 30.0);
    let (step_10, imp_10) = roundtrip_step_bytes(&solid_10, "open_step_r12_10mm_al.step");
    let res_al = run_full_milling_plan(
        "open_step_r12_al",
        step_10,
        &imp_10,
        "aluminum_6061",
        "aluminum",
    );
    let unmade_al = not_made_rows(&res_al.face_check);
    assert!(
        unmade_al.is_empty(),
        "aluminum 10 mm open step R1.2 fillet must have 0 not_made faces, got: {unmade_al:?}"
    );
    assert_volume_balanced("open_step_r12_al", &res_al.volume_balance);
    let al_bull_ops: Vec<&Value> = res_al.plan["operations"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|op| op["params"]["bull_nose_fillet"] == json!(true))
        .collect();
    assert_eq!(al_bull_ops.len(), 1, "expected 1 ball-nose fillet op on aluminum: {al_bull_ops:?}");
    assert_eq!(
        al_bull_ops[0]["params"]["tool"]["category"],
        json!("ball_end_mill"),
        "aluminum R1.2 fillet should pick ball_end_mill: {:?}",
        al_bull_ops[0]
    );
}

#[test]
fn issue_2333_mode2_narrow_5mm_and_wide_20mm_channels_with_r12_floor_fillets_pass_with_balanced_stock() {
    // 1. Narrow 5 mm wide x 12 mm deep x 35 mm long channel (w05 equivalent):
    //    floor flat strip is only 2.6 mm wide between two R1.2 floor fillets.
    let solid_w05 = make_filleted_channel_solid(40.0, 20.0, 35.0, 5.0, 12.0, 1.2);
    let (bytes_w05, imp_w05) = roundtrip_step_bytes(&solid_w05, "channel_w05_r12.step");
    let res_w05 = run_full_milling_plan("channel_w05_r12", bytes_w05, &imp_w05, "steel_4140", "steel");
    let unmade_w05 = not_made_rows(&res_w05.face_check);
    assert!(
        unmade_w05.is_empty(),
        "w05 channel with R1.2 floor fillets must have 0 not_made faces, got: {unmade_w05:?}"
    );
    assert_volume_balanced("channel_w05_r12", &res_w05.volume_balance);

    // 2. Wide 20 mm wide x 14 mm deep x 35 mm long channel (w20 equivalent):
    let solid_w20 = make_filleted_channel_solid(50.0, 22.0, 35.0, 20.0, 14.0, 1.2);
    let (bytes_w20, imp_w20) = roundtrip_step_bytes(&solid_w20, "channel_w20_r12.step");
    let res_w20 = run_full_milling_plan("channel_w20_r12", bytes_w20, &imp_w20, "steel_4140", "steel");
    let unmade_w20 = not_made_rows(&res_w20.face_check);
    assert!(
        unmade_w20.is_empty(),
        "w20 channel with R1.2 floor fillets must have 0 not_made faces, got: {unmade_w20:?}"
    );
    assert_volume_balanced("channel_w20_r12", &res_w20.volume_balance);
}

#[test]
fn issue_2333_negative_overhung_fillet_unreachable_narrow_deep_slot_and_deep_pocket_corner_stay_cannot_make() {
    // 1. Overhung / ceiling-blocked horizontal R1.2 fillet under solid roof lip -> MUST fail.
    let solid_overhang = make_overhung_blocked_fillet_solid();
    let (bytes_oh, imp_oh) = roundtrip_step_bytes(&solid_overhang, "overhung_r12.step");
    let res_oh = run_full_milling_plan("overhung_r12", bytes_oh, &imp_oh, "steel_4140", "steel");
    let unmade_oh = not_made_rows(&res_oh.face_check);
    assert!(
        !unmade_oh.is_empty(),
        "overhung ceiling-blocked R1.2 horizontal fillet MUST fail face_check, got all made!"
    );

    // 2. Ultra-narrow deep filleted channel (2.5 mm wide x 25 mm deep, R1.0 fillets):
    //    no bull-nose <= 2.5 mm exists and Ø2 6D ball-nose only reaches 12 mm < 25 mm -> MUST fail.
    let solid_deep_narrow = make_filleted_channel_solid(30.0, 32.0, 35.0, 2.5, 25.0, 1.0);
    let (bytes_dn, imp_dn) = roundtrip_step_bytes(&solid_deep_narrow, "deep_narrow_slot.step");
    let res_dn = run_full_milling_plan("deep_narrow_slot", bytes_dn, &imp_dn, "steel_4140", "steel");
    let unmade_dn = not_made_rows(&res_dn.face_check);
    assert!(
        !unmade_dn.is_empty(),
        "ultra-narrow 2.5 mm x 25 mm deep filleted channel MUST fail face_check, got all made!"
    );

    // 3. Deep vertical R1.2 corner fillet (40 mm deep) inside closed blind pocket -> MUST fail.
    let solid_pocket = make_deep_closed_pocket_vertical_r12_solid();
    let (bytes_pk, imp_pk) = roundtrip_step_bytes(&solid_pocket, "deep_closed_pocket_r12.step");
    let res_pk = run_full_milling_plan("deep_closed_pocket_r12", bytes_pk, &imp_pk, "steel_4140", "steel");
    let unmade_pk = not_made_rows(&res_pk.face_check);
    assert!(
        !unmade_pk.is_empty(),
        "40 mm deep vertical R1.2 corner fillet inside closed pocket MUST fail face_check, got all made!"
    );
}

#[test]
fn issue_2327_residual_stale_unchamferable_through_countersink_cavity_cone_routes_to_ball_without_orphan_op() {
    // Anonymized PT-013367 residual regression: a cached `machining_part_analysis` has a legacy
    // `source: "through_countersink"` hole on a 73.74° revolved cavity cone (F13, Ø11.549 -> Ø12.468)
    // alongside two genuine 90° dowel-pin countersinks (Ø5.04 -> Ø6.04). Because no chamfer mill has
    // a 73.74° angle, the stale `through_countersink` hole and its linked countersink must be dropped
    // so no orphan unavailable `op25_countersinks` op is emitted while the real 90° countersinks stay ready.
    init_stock_engine();
    let solid = make_open_step_fillet_solid(1.2, 10.0, 20.0);
    let (step_bytes, imported) = roundtrip_step_bytes(&solid, "stale_csk_cavity.step");
    let mut bnd = d2cnc_cad::sc_occ::Bnd::Bnd_Box::new();
    d2cnc_cad::sc_occ::BRepBndLib::brepbndlib::Add(&imported, &mut bnd).unwrap();
    let (x0, y0, z0, x1, y1, z1) = bnd.Get().unwrap();
    let bbox = json!({
        "x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1, "z_min": z0, "z_max": z1,
        "length": x1 - x0, "width": y1 - y0, "height": z1 - z0
    });
    let mut mf = MachiningFeatureRecognizer
        .recognize_from_shape(&imported, &bbox, &[], Some(&[]))
        .expect("recognize_from_shape");

    // Inject a stale legacy 73.74° cavity cone + `source: "through_countersink"` hole + countersink
    // record (matching PT-013367's cached DB payload) and a genuine 90° Ø5.04 -> Ø6.04 countersink.
    let cone_face = json!({
        "id": "F99",
        "type": "cone",
        "material_side": "internal",
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 15.0, "y": 10.0, "z": 23.4},
        "bbox": {"x_min": 8.76, "x_max": 21.24, "y_min": 3.76, "y_max": 16.24, "z_min": 23.38, "z_max": 24.0},
        "analytic_geometry": {
            "minor_diameter_mm": 11.549,
            "major_diameter_mm": 12.468,
            "included_angle_deg": 73.74,
            "axis_direction": [0.0, 0.0, 1.0],
            "open_direction": [0.0, 0.0, 1.0],
            "axial_range_mm": [23.38, 24.0]
        }
    });
    let stale_hole = json!({
        "id": "F99",
        "face_id": "F99",
        "source": "through_countersink",
        "source_face_ids": ["F99"],
        "diameter": 11.549,
        "depth": 0.613,
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 15.0, "y": 10.0, "z": 23.7},
        "material_side": "internal",
        "classification": "closed_cylindrical_hole"
    });
    let stale_csk = json!({
        "id": "countersink-face-99",
        "type": "countersink",
        "angle": 73.74,
        "depth": 0.613,
        "diameter": 11.549,
        "major_diameter": 12.468,
        "face_ids": ["F99"],
        "linked_hole_id": "F99",
        "open_side": "+Z",
        "side": "+Z",
        "center": {"x": 15.0, "y": 10.0, "z": 24.0},
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "confidence": "exact"
    });
    mf["faces"].as_array_mut().unwrap().push(cone_face);
    mf["holes"].as_array_mut().unwrap().push(stale_hole);
    mf["countersinks"].as_array_mut().unwrap().push(stale_csk);

    let analysis = json!({
        "bounding_box": bbox,
        "holes": mf["holes"],
        "countersinks": mf["countersinks"],
        "machining_features": mf,
    });
    let sha = json!("sha-stale-csk-2327");
    let rec = part_record(&Value::Null, &sha, "__body__", &sha, None, Some(&analysis)).unwrap();
    let base = json!({
        "step_sha256": sha,
        "bounding_box": bbox,
        "file_key": "stale_csk.step",
        "volume": 28000.0,
    });
    let geometry_data = with_part_record(&base, &rec, Some(true)).unwrap();
    let body = json!({
        "id": "stale_csk_2327",
        "material": "steel_4140",
        "material_family": "steel",
        "material_grade": "steel_4140",
        "process_type": "cnc_milling",
        "selected_configuration": {
            "material_family": "steel",
            "material_grade": "steel_4140",
            "process": "cnc_milling"
        },
        "geometry_data": geometry_data,
    });

    let cutters = catalogue_cutters_bt40("steel_4140", "steel");
    let owned = OwnedCutters::__init__(cutters, None, None);
    let bytes_a = Arc::<[u8]>::from(step_bytes);
    let bytes_b = Arc::clone(&bytes_a);
    let reads = StepReads {
        private_artifact: Rc::new(move |_k: &str, _r: &str| Ok(bytes_a.to_vec())),
        part_step_contents: Rc::new(move |_f: &Value, _n: &str| Ok(bytes_b.to_vec())),
    };
    let plan = with_step_reads(Some(reads), || {
        MachiningGeometryPlanBuilder.build(&body, None, Some(&owned), "")
    })
    .expect("build milling plan");
    let csk_ops: Vec<_> = plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "countersink")
        .collect();
    assert!(
        csk_ops.is_empty(),
        "unchamferable 73.74° stale through_countersink must NOT emit an orphan countersink op: {csk_ops:?}"
    );
}

#[test]
fn issue_2328_residual_bore_boss_recess_annular_vmc_handoff_picks_real_end_mill_and_rejects_unreachable() {
    // Anonymized PT-012493 turn-mill VMC handoff regression:
    // Central Ø12.6 mm boss (5.72 mm tall, z in [59.6, 65.32]) sitting at the bottom of a
    // 22.05 mm deep Ø33.0 mm bore (opening at +Z = 81.651), annular gap = (33.0 - 12.6)/2 = 10.2 mm.
    let analysis = json!({
        "faces": [
            {
                "id": "F1", "type": "cylinder", "material_side": "external",
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 67.2},
                "bbox": {"x_min": -24.0, "x_max": 24.0, "y_min": -24.0, "y_max": 24.0, "z_min": 52.8, "z_max": 81.651}
            },
            {
                "id": "F17", "type": "plane", "side": "+Z", "outward_side": "+Z",
                "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0},
                "center": {"x": 0.0, "y": 0.0, "z": 59.6},
                "bbox": {"x_min": -16.5, "x_max": 16.5, "y_min": -16.5, "y_max": 16.5, "z_min": 59.6, "z_max": 59.6}
            },
            {
                "id": "F22", "type": "cylinder", "material_side": "external", "diameter": 12.6,
                "axis": {"x": 0.0, "y": 0.0, "z": -1.0}, "center": {"x": 0.0, "y": 0.0, "z": 59.1},
                "bbox": {"x_min": -6.3, "x_max": 6.3, "y_min": -6.3, "y_max": 6.3, "z_min": 59.6, "z_max": 64.82},
                "analytic_geometry": {"radius_mm": 6.3, "axial_range_mm": [59.6, 64.82]}
            },
            {
                "id": "F26", "type": "cone", "material_side": "external",
                "axis": {"x": 0.0, "y": 0.0, "z": -1.0}, "center": {"x": 0.0, "y": 0.0, "z": 64.82},
                "bbox": {"x_min": -6.3, "x_max": 6.3, "y_min": -6.3, "y_max": 6.3, "z_min": 64.82, "z_max": 65.32},
                "analytic_geometry": {"major_diameter_mm": 12.6, "minor_diameter_mm": 11.6, "axial_range_mm": [64.82, 65.32]}
            }
        ]
    });
    let lathe_result = json!({
        "uncovered_features": [{
            "end": "front",
            "kind": "bore_boss_recess",
            "reason": "no_lathe_tool",
            "route_to": "cnc_milling",
            "feature_id": "bore_boss_recess:16",
            "face_ids": [16, 21, 25],
            "large_diameter_mm": 33.0,
            "small_diameter_mm": 12.6,
            "depth_mm": 5.72,
            "bore_depth_mm": 22.051
        }]
    });
    let handoffs = lathe_handoffs(Some(&lathe_result));
    assert_eq!(handoffs.len(), 1);

    let cutters = catalogue_cutters_bt40("steel_4140", "steel");
    let owned = OwnedCutters::__init__(cutters, None, None);
    let mut ranks: IndexMap<String, i64> = IndexMap::new();
    let ops = axial_handoff_operations(
        &handoffs,
        &analysis,
        "z",
        &json!({"x": 0.0, "y": 0.0}),
        Some(&owned),
        &mut ranks,
    )
    .expect("axial_handoff_operations");

    assert_eq!(ops.len(), 1, "expected 1 bore_boss_recess op: {ops:?}");
    let op = &ops[0];
    assert_eq!(op.status, "ready", "bore_boss_recess must be ready, got: {op:?}");
    assert_eq!(op.operation_type, "turned_profile");
    assert_eq!(op.params["face_selector"], json!(">Z"));
    assert_eq!(op.params["approach"], json!("bore_boss_recess"));
    assert_eq!(op.feature_ids, vec!["F17", "F22", "F26"]);
    let tool_d = op.params["tool"]["diameter_mm"].as_f64().unwrap();
    let tool_reach = op.params["tool"]["reach_mm"].as_f64().unwrap();
    assert!(
        tool_d <= 10.2 + 0.05 && tool_reach >= 22.051 - 0.05,
        "chosen end mill must fit 10.2 mm annular gap and 22.051 mm reach, got d={tool_d}, reach={tool_reach}"
    );

    // Negative check: tight 2.0 mm annular gap at 35 mm bore depth (beyond all <=Ø2 end mills) -> unavailable!
    let tight_handoff = json!([{
        "end": "front",
        "kind": "bore_boss_recess",
        "reason": "no_lathe_tool",
        "route_to": "cnc_milling",
        "feature_id": "bore_boss_recess:16",
        "face_ids": [16, 21, 25],
        "large_diameter_mm": 16.6,
        "small_diameter_mm": 12.6,
        "depth_mm": 5.72,
        "bore_depth_mm": 35.0
    }]);
    let mut deep_analysis = analysis.clone();
    deep_analysis["faces"][0]["bbox"]["z_max"] = json!(94.6);
    let mut ranks2: IndexMap<String, i64> = IndexMap::new();
    let tight_ops = axial_handoff_operations(
        tight_handoff.as_array().unwrap(),
        &deep_analysis,
        "z",
        &json!({"x": 0.0, "y": 0.0}),
        Some(&owned),
        &mut ranks2,
    )
    .expect("tight axial_handoff_operations");
    assert_eq!(tight_ops.len(), 1);
    assert_eq!(
        tight_ops[0].status, "unavailable",
        "unreachable 2 mm x 35 mm bore_boss_recess MUST stay unavailable: {:?}",
        tight_ops[0]
    );
}

