//! Part 1 of `lathe_cam/v1_engine.py`: geometry axis/frame, feature rows, axial handoffs,
//! turning target (2D/3D), nonturning/bosses/keyways, thread candidates, D2O tool limits,
//! tip direction checks, and station record consolidation.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use regex::Regex;
use d2cnc_classifier::edm_features::parse_owned_cutters;
use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
use d2cnc_classifier::models::{AxisCandidate, FaceFeature, StepGeometry};
use d2cnc_classifier::spin_test::_same_axis;
use sc_occ::gp::{gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf};
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use sc_occ::BRepAlgoAPI::{
    BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Defeaturing, BRepAlgoAPI_Fuse,
};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol};
use sc_occ::Bnd::Bnd_Box;
use sc_occ::GProp::GProp_GProps;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopAbs::TopAbs_FACE;
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::{topods, TopoDS_Compound, TopoDS_Shape};
use sc_py::{py_round, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::banded_target::banded_target;
use crate::boss_features::recognize_radial_bosses;
use crate::cam_resources::finite;
use crate::feature_tolerances::{parse_options, size_requirement, TIGHT_BAND_MM, TIGHT_IT_GRADE};
use crate::gear_teeth::gear_teeth_routes;
use crate::knurl_features::recognize_knurls;
use crate::material_regions::{extract_section_loops, SectionModel};
use crate::milling_features::{keyway_routes, recognize_nonturning};
use crate::procurable_tools::catalogue_rows_ref;
use crate::result_v1::result_issue;
use crate::section_boolean::from_section;
use crate::section_target::{
    _fallback, attach_section_target, envelope_section, turning_target_loops, SectionTarget,
};
use crate::taper_features::{taper_shank, taper_socket};
use crate::thread_spec::{
    match_candidates, match_tapped_bore_candidates, match_trapezoidal_candidates, ThreadSpec,
    COARSE_PITCH_MM,
};
use crate::tool_availability::resolver;
use crate::tool_inventory::_codes_match;
use crate::tool_tip::{physical_key, tip_family, tool_tip};

use super::{
    blocker_message, extract_shape, i64_list_from_value, points_zr_of, push_json_array_item,
    val_f64, val_i64_strict, wrap_shape, FoundAxis, TargetUnresolvedError, TurningTarget3d,
    D2O_BAR_FIELDS, D2O_LIMIT_ROLES, D2O_THREAD_FIELDS, D2O_TOOL_LIMIT_LISTS, GROOVE_ROLES,
    HANDOFF_KEEP_ASPECTS, MAX_THREAD_LENGTH_DIAMETERS, THREAD_EVIDENCE_TOL_MM,
    THREAD_EXCLUDING_KINDS, THREAD_EXCLUDING_TAPER_KINDS,
};

// py: lathe_cam/v1_engine.py::_block @ 7977aaf464ef
pub fn _block(
    result: &mut JsonMap<String, Value>,
    code: &str,
    message: Option<&str>,
    feature_ids: &[String],
    reason: Option<&str>,
    values: Option<&Value>,
    tool_role: Option<&str>,
) -> ScResult<()> {
    let default_msg = blocker_message(code)
        .ok_or_else(|| ScError::ValueError(format!("unregistered blocker code: {code}")))?;
    let msg = match message {
        Some(m) if !m.is_empty() => m,
        _ => default_msg,
    };
    let fids: Vec<Value> = feature_ids
        .iter()
        .map(|s| Value::String(s.clone()))
        .collect();
    let issue = result_issue(code, "blocker", msg, &fids, reason, values, tool_role);
    push_json_array_item(result, "blockers", Value::Object(issue));
    Ok(())
}

// py: lathe_cam/v1_engine.py::_dot @ b0766cb2f5fa
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    ((0.0_f64 + a.0 * b.0) + a.1 * b.1) + a.2 * b.2
}

// py: lathe_cam/v1_engine.py::_unit @ aa95804a0840
pub fn _unit(v: &[f64]) -> ScResult<(f64, f64, f64)> {
    if v.len() != 3 || !v.iter().all(|x| x.is_finite()) {
        return Err(ScError::ValueError(
            "axis direction requires three finite coordinates".to_string(),
        ));
    }
    let tup = (v[0], v[1], v[2]);
    let length = _dot(tup, tup).sqrt();
    if length < 1e-12 {
        return Err(ScError::ValueError("zero axis direction".to_string()));
    }
    Ok((tup.0 / length, tup.1 / length, tup.2 / length))
}

// py: lathe_cam/v1_engine.py::_cross @ 31fbb969da64
pub fn _cross(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

// py: lathe_cam/v1_engine.py::_find_axis @ c4324219f80f
pub fn _find_axis(geometry: &StepGeometry, hint: Option<&Value>) -> ScResult<Option<FoundAxis>> {
    if let Some(hint_val) = hint {
        let Some(hint_obj) = hint_val.as_object() else {
            return Err(ScError::ValueError(
                "spindle_axis must contain origin and direction".to_string(),
            ));
        };
        let dir_val = hint_obj
            .get("direction")
            .or_else(|| hint_obj.get("axis"))
            .and_then(|v| v.as_array())
            .ok_or_else(|| {
                ScError::ValueError("axis direction requires three finite coordinates".to_string())
            })?;
        let dir_vec: Vec<f64> = dir_val
            .iter()
            .map(|v| {
                val_f64(Some(v)).ok_or_else(|| {
                    ScError::ValueError(
                        "axis direction requires three finite coordinates".to_string(),
                    )
                })
            })
            .collect::<ScResult<Vec<_>>>()?;
        let direction = _unit(&dir_vec)?;
        let origin_vec: Vec<f64> = if let Some(orig) = hint_obj.get("origin") {
            let arr = orig
                .as_array()
                .ok_or_else(|| ScError::ValueError("invalid spindle axis origin".to_string()))?;
            arr.iter()
                .map(|v| {
                    val_f64(Some(v)).ok_or_else(|| {
                        ScError::ValueError("invalid spindle axis origin".to_string())
                    })
                })
                .collect::<ScResult<Vec<_>>>()?
        } else {
            vec![0.0, 0.0, 0.0]
        };
        if origin_vec.len() != 3 || !origin_vec.iter().all(|x| x.is_finite()) {
            return Err(ScError::ValueError(
                "invalid spindle axis origin".to_string(),
            ));
        }
        return Ok(Some((
            (origin_vec[0], origin_vec[1], origin_vec[2]),
            direction,
            "request".to_string(),
        )));
    }

    let mut candidates: Vec<AxisCandidate> = Vec::new();
    for face in &geometry.face_features {
        if !matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            continue;
        }
        let Some(axis_dir) = face.axis_direction else {
            continue;
        };
        let unit_dir = _unit(&[axis_dir.0, axis_dir.1, axis_dir.2])?;
        let candidate = AxisCandidate {
            label: face.index.to_string(),
            score: face.area,
            origin: Some(face.axis_origin.unwrap_or((0.0, 0.0, 0.0))),
            direction: Some(unit_dir),
        };
        if !candidates.iter().any(|c| _same_axis(&candidate, c, 1e-5)) {
            candidates.push(candidate);
        }
    }
    if candidates.is_empty() {
        return Ok(None);
    }

    let score = |candidate: &AxisCandidate| -> ScResult<f64> {
        let mut area = 0.0_f64;
        for face in &geometry.face_features {
            if matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
                if let Some(axis_dir) = face.axis_direction {
                    let u = _unit(&[axis_dir.0, axis_dir.1, axis_dir.2])?;
                    let other = AxisCandidate {
                        label: String::new(),
                        score: 0.0,
                        origin: Some(face.axis_origin.unwrap_or((0.0, 0.0, 0.0))),
                        direction: Some(u),
                    };
                    if _same_axis(candidate, &other, 1e-5) {
                        area += face.area;
                    }
                }
            } else if face.surface_type == "plane" {
                if let Some(normal) = face.normal {
                    if _dot(candidate.direction.unwrap_or((0.0, 0.0, 1.0)), normal).abs()
                        > 1.0 - 1e-7
                    {
                        area += face.area;
                    }
                }
            }
        }
        Ok(area)
    };

    let mut best_idx = 0usize;
    let mut best_score = f64::NEG_INFINITY;
    for (idx, cand) in candidates.iter().enumerate() {
        let s = score(cand)?;
        if s > best_score {
            best_score = s;
            best_idx = idx;
        }
    }
    let best = &candidates[best_idx];

    let shape = extract_shape(geometry)?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let best_face_idx: i32 = best
        .label
        .parse::<i32>()
        .map_err(|e| ScError::ValueError(e.to_string()))?;
    let face_shape = faces
        .FindKey(best_face_idx + 1)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let topo_face = topods::Face(&face_shape).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let surface =
        BRepAdaptor_Surface::new(&topo_face).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let kind = geometry
        .face_features
        .iter()
        .find(|f| f.index.to_string() == best.label)
        .map(|f| f.surface_type.as_str())
        .ok_or_else(|| ScError::ValueError("best axis face missing".to_string()))?;

    let ax1 = match kind {
        "cylinder" => surface
            .Cylinder()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .Axis(),
        "cone" => surface
            .Cone()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .Axis(),
        "torus" => surface
            .Torus()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .Axis(),
        other => {
            return Err(ScError::ValueError(format!(
                "unexpected axis surface kind: {other}"
            )))
        }
    };
    let dir = ax1.Direction();
    let loc = ax1.Location();
    let mut exact_axis = (dir.X(), dir.Y(), dir.Z());
    if _dot(exact_axis, best.direction.unwrap_or((0.0, 0.0, 1.0))) < 0.0 {
        exact_axis = (-exact_axis.0, -exact_axis.1, -exact_axis.2);
    }
    Ok(Some((
        (loc.X(), loc.Y(), loc.Z()),
        exact_axis,
        "coaxial_analytic_face_area".to_string(),
    )))
}

// py: lathe_cam/v1_engine.py::_canonical_geometry @ f8754ea20b8b
pub fn _canonical_geometry(
    geometry: &StepGeometry,
    found: &FoundAxis,
    reverse: bool,
) -> ScResult<(StepGeometry, JsonMap<String, Value>)> {
    let origin = found.0;
    let mut axis = found.1;
    let source = &found.2;
    let planes: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|f| {
            f.surface_type == "plane" && f.normal.is_some_and(|n| _dot(n, axis).abs() > 1.0 - 1e-7)
        })
        .collect();
    if geometry.vertex_points.is_empty() {
        return Err(ScError::ValueError(
            "part has no bounded axial extent".to_string(),
        ));
    }
    let projections: Vec<f64> = geometry
        .vertex_points
        .values()
        .map(|p| _dot((p.0 - origin.0, p.1 - origin.1, p.2 - origin.2), axis))
        .collect();
    let mut lo = projections.iter().copied().fold(f64::INFINITY, f64::min);
    let mut hi = projections
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    let at_lo: f64 = planes
        .iter()
        .filter(|f| {
            let d = (
                f.center.0 - origin.0,
                f.center.1 - origin.1,
                f.center.2 - origin.2,
            );
            (_dot(d, axis) - lo).abs() < 1e-4
        })
        .map(|f| f.area)
        .sum();
    let at_hi: f64 = planes
        .iter()
        .filter(|f| {
            let d = (
                f.center.0 - origin.0,
                f.center.1 - origin.1,
                f.center.2 - origin.2,
            );
            (_dot(d, axis) - hi).abs() < 1e-4
        })
        .map(|f| f.area)
        .sum();
    if (at_lo < at_hi - 1e-6) != reverse {
        axis = (-axis.0, -axis.1, -axis.2);
        let old_lo = lo;
        lo = -hi;
        hi = -old_lo;
    }
    let _ = lo;

    let basis = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)];
    let mut reference = basis[0];
    let mut best_dot = _dot(basis[0], axis).abs();
    for v in &basis[1..] {
        let d = _dot(*v, axis).abs();
        if d < best_dot {
            best_dot = d;
            reference = *v;
        }
    }
    let cr = _cross(reference, axis);
    let x = _unit(&[cr.0, cr.1, cr.2])?;
    let y = _cross(axis, x);

    let orig_shape = extract_shape(geometry)?;
    let build_transform = |z0: (f64, f64, f64)| -> ScResult<([[f64; 4]; 3], TopoDS_Shape)> {
        let rows = [
            [x.0, x.1, x.2, -_dot(x, z0)],
            [y.0, y.1, y.2, -_dot(y, z0)],
            [axis.0, axis.1, axis.2, -_dot(axis, z0)],
        ];
        let mut trsf = gp_Trsf::new();
        trsf.SetValues(
            rows[0][0], rows[0][1], rows[0][2], rows[0][3], rows[1][0], rows[1][1], rows[1][2],
            rows[1][3], rows[2][0], rows[2][1], rows[2][2], rows[2][3],
        )
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut xform = BRepBuilderAPI_Transform::new(orig_shape, &trsf, true)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let transformed = xform
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        Ok((rows, transformed))
    };

    let exact_bounds = |s: &TopoDS_Shape| -> ScResult<(f64, f64, f64, f64, f64, f64)> {
        let mut bounds = Bnd_Box::new();
        brepbndlib::AddOptimal_with(s, &mut bounds, false, false)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        bounds
            .Get()
            .map_err(|e| ScError::RuntimeError(e.to_string()))
    };

    let mut z0 = (
        origin.0 + hi * axis.0,
        origin.1 + hi * axis.1,
        origin.2 + hi * axis.2,
    );
    let (mut rows, mut shape) = build_transform(z0)?;
    let front = exact_bounds(&shape)?.5;
    if front > 1e-6 {
        z0 = (
            z0.0 + front * axis.0,
            z0.1 + front * axis.1,
            z0.2 + front * axis.2,
        );
        let next = build_transform(z0)?;
        rows = next.0;
        shape = next.1;
    }

    let matrix: Vec<Value> = rows
        .iter()
        .map(|r| Value::Array(r.iter().map(|v| Value::from(*v)).collect()))
        .chain(std::iter::once(serde_json::json!([0.0, 0.0, 0.0, 1.0])))
        .collect();

    let xform_pt = |p: (f64, f64, f64)| -> (f64, f64, f64) {
        (
            _dot((rows[0][0], rows[0][1], rows[0][2]), p) + rows[0][3],
            _dot((rows[1][0], rows[1][1], rows[1][2]), p) + rows[1][3],
            _dot((rows[2][0], rows[2][1], rows[2][2]), p) + rows[2][3],
        )
    };
    let xform_vec = |v: (f64, f64, f64)| -> (f64, f64, f64) {
        (
            _dot((rows[0][0], rows[0][1], rows[0][2]), v),
            _dot((rows[1][0], rows[1][1], rows[1][2]), v),
            _dot((rows[2][0], rows[2][1], rows[2][2]), v),
        )
    };

    let mut canonical = geometry.clone();
    canonical.shape = wrap_shape(shape.clone());
    canonical.center_of_mass = geometry.center_of_mass.map(xform_pt);
    canonical.vertex_points = geometry
        .vertex_points
        .iter()
        .map(|(k, p)| (*k, xform_pt(*p)))
        .collect();
    canonical.face_features = geometry
        .face_features
        .iter()
        .map(|f| {
            let mut nf = f.clone();
            nf.center = xform_pt(f.center);
            nf.axis_origin = f.axis_origin.map(xform_pt);
            nf.axis_direction = f.axis_direction.map(xform_vec);
            nf.normal = f.normal.map(xform_vec);
            nf.oriented_normal = f.oriented_normal.map(xform_vec);
            nf
        })
        .collect();
    canonical.edge_features = geometry
        .edge_features
        .iter()
        .map(|e| {
            let mut ne = e.clone();
            ne.center = xform_pt(e.center);
            ne.curve_origin = e.curve_origin.map(xform_pt);
            ne.curve_x_direction = e.curve_x_direction.map(xform_vec);
            ne.curve_y_direction = e.curve_y_direction.map(xform_vec);
            ne
        })
        .collect();
    canonical.boundary_intervals = IndexMap::new();

    let mut bounds = Bnd_Box::new();
    brepbndlib::AddOptimal_with(&shape, &mut bounds, true, false)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let (xmin, ymin, zmin, xmax, ymax, zmax) = bounds
        .Get()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    canonical.bounds_min = Some((xmin, ymin, zmin));
    canonical.bounds_max = Some((xmax, ymax, zmax));

    let mut frame = JsonMap::new();
    frame.insert(
        "axis_origin_mm".to_string(),
        serde_json::json!([origin.0, origin.1, origin.2]),
    );
    frame.insert(
        "axis_direction".to_string(),
        serde_json::json!([axis.0, axis.1, axis.2]),
    );
    frame.insert(
        "z0_origin_mm".to_string(),
        serde_json::json!([z0.0, z0.1, z0.2]),
    );
    frame.insert("source".to_string(), Value::String(source.clone()));
    frame.insert("source_to_canonical".to_string(), Value::Array(matrix));
    frame.insert("canonical_axis".to_string(), serde_json::json!([0, 0, 1]));
    frame.insert("z0".to_string(), Value::String("facing_end".to_string()));
    frame.insert("units".to_string(), Value::String("mm".to_string()));

    Ok((canonical, frame))
}

// py: lathe_cam/v1_engine.py::_feature_row @ 1f182fd58e47
pub fn _feature_row(feature: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let points = points_zr_of(feature);
    let zs: Vec<f64> = points.iter().map(|p| p.0).collect();
    let mut diameter =
        val_f64(feature.get("diameter_mm")).or_else(|| val_f64(feature.get("diameter_max_mm")));
    if diameter.is_none() && !points.is_empty() {
        let max_r = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        diameter = Some(2.0 * max_r);
    }
    let side = feature.get("side").cloned().unwrap_or(Value::Null);
    let side_str = side.as_str().unwrap_or("");
    let orig_kind = feature
        .get("kind")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    let kind = if orig_kind == "cylinder" {
        if side_str == "id" {
            "id_cylinder".to_string()
        } else {
            "od_cylinder".to_string()
        }
    } else if orig_kind == "radial_hole" {
        "cross_hole".to_string()
    } else {
        orig_kind.clone()
    };

    let mut row = JsonMap::new();
    row.insert(
        "feature_id".to_string(),
        feature.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    row.insert("kind".to_string(), Value::String(kind.clone()));
    row.insert("side".to_string(), side);
    row.insert(
        "diameter_mm".to_string(),
        diameter
            .map(|d| Value::from(py_round(d, 6)))
            .unwrap_or(Value::Null),
    );
    row.insert(
        "z_from_mm".to_string(),
        if !zs.is_empty() {
            let min_z = zs.iter().copied().fold(f64::INFINITY, f64::min);
            Value::from(py_round(min_z, 6))
        } else {
            feature.get("z0_mm").cloned().unwrap_or(Value::Null)
        },
    );
    row.insert(
        "z_to_mm".to_string(),
        if !zs.is_empty() {
            let max_z = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            Value::from(py_round(max_z, 6))
        } else {
            feature.get("z1_mm").cloned().unwrap_or(Value::Null)
        },
    );
    row.insert("covered_by".to_string(), Value::Array(Vec::new()));

    // Preserve exact front-to-back endpoint diameters on tapers and chamfers so downstream
    // consumers (e.g. ClearNC profile derivation) never have to guess endpoints from neighbors
    // across a vertical shoulder. Convention matches section_profile: `diameter_from_mm` at max Z
    // (front/facing end), `diameter_to_mm` at min Z (chuck end).
    if matches!(orig_kind.as_str(), "taper" | "chamfer") && points.len() >= 2 {
        let mut p_hi = points[0];
        let mut p_lo = points[0];
        let mut min_r = points[0].1;
        let mut max_r = points[0].1;
        for &pt in &points[1..] {
            if pt.0 > p_hi.0 {
                p_hi = pt;
            }
            if pt.0 < p_lo.0 {
                p_lo = pt;
            }
            if pt.1 < min_r {
                min_r = pt.1;
            }
            if pt.1 > max_r {
                max_r = pt.1;
            }
        }
        if (p_hi.0 - p_lo.0).abs() > 1e-7 {
            row.insert(
                "diameter_from_mm".to_string(),
                Value::from(py_round(2.0 * p_hi.1, 6)),
            );
            row.insert(
                "diameter_to_mm".to_string(),
                Value::from(py_round(2.0 * p_lo.1, 6)),
            );
            row.insert(
                "diameter_min_mm".to_string(),
                Value::from(py_round(2.0 * min_r, 6)),
            );
            row.insert(
                "diameter_max_mm".to_string(),
                Value::from(py_round(2.0 * max_r, 6)),
            );
        }
    }

    if matches!(orig_kind.as_str(), "bore" | "centre_hole") {
        for key in [
            "topology",
            "openings",
            "access",
            "diameter_min_mm",
            "diameter_max_mm",
            "source_edges",
            "pilot_diameter_mm",
            "seat_angle_deg",
            "centre_form",
            "countersink_diameter_mm",
        ] {
            if let Some(v) = feature.get(key) {
                row.insert(key.to_string(), v.clone());
            }
        }
    }

    if let Some(socket) = taper_socket(feature).or_else(|| taper_shank(feature)) {
        for (k, v) in socket {
            row.insert(k, v);
        }
    }

    for key in [
        "width_mm",
        "length_mm",
        "depth_mm",
        "height_mm",
        "across_flats_mm",
        "top_radius_mm",
        "turned_diameter_mm",
        "angle_deg",
        "turning_removes",
        "location",
        "bore_diameter_mm",
        "count",
        "spacing_deg",
        "across_corners_mm",
        "hex_feature_ids",
        "hex_group_feature_ids",
        "hex_group_across_flats_mm",
        "hex_group_length_mm",
    ] {
        if let Some(v) = feature.get(key) {
            if !row.contains_key(key) {
                row.insert(key.to_string(), v.clone());
            }
        }
    }

    if feature.get("profile_kind").and_then(|v| v.as_str()) == Some("arc") {
        if let Some(v) = feature.get("radius_mm") {
            row.insert("radius_mm".to_string(), v.clone());
        }
        if let Some(v) = feature.get("center_zr_mm") {
            row.insert("center_zr_mm".to_string(), v.clone());
        }
        if let Some(v) = feature.get("sweep_rad") {
            row.insert("sweep_rad".to_string(), v.clone());
        }
        if let Some(v) = feature.get("curvature") {
            row.insert("curvature".to_string(), v.clone());
        }
    }

    if kind == "gear_teeth" {
        for key in [
            "count",
            "module_estimate_mm",
            "tip_diameter_mm",
            "root_diameter_mm",
            "face_width_mm",
            "through",
        ] {
            if let Some(v) = feature.get(key) {
                row.insert(key.to_string(), v.clone());
            }
        }
    }

    if kind == "knurl" {
        for key in [
            "pattern",
            "standard",
            "teeth",
            "pitch_mm",
            "standard_pitch_mm",
            "tip_diameter_mm",
            "root_diameter_mm",
            "blank_diameter_mm",
            "blank_diameter_source",
            "z0_mm",
            "z1_mm",
            "source_face_ids",
        ] {
            if let Some(v) = feature.get(key) {
                row.insert(key.to_string(), v.clone());
            }
        }
    }

    row
}

// py: lathe_cam/v1_engine.py::_turned_face @ 8d281a438add
pub fn _turned_face(face: &FaceFeature) -> bool {
    if face.surface_type == "plane" {
        return face.normal.is_some_and(|n| n.2.abs() > 1.0 - 1e-8);
    }
    if !matches!(
        face.surface_type.as_str(),
        "cylinder" | "cone" | "torus" | "sphere"
    ) {
        return false;
    }
    let Some(origin) = face.axis_origin else {
        return false;
    };
    sc_py::py_hypot(origin.0, origin.1) < 1e-6
        && (face.surface_type == "sphere"
            || face.axis_direction.is_some_and(|d| d.2.abs() > 1.0 - 1e-8))
}

// py: lathe_cam/v1_engine.py::_axial_handoffs @ e3be4b504c8f
pub fn _axial_handoffs(
    geometry: &StepGeometry,
    handoff: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let parsed_items: Vec<JsonMap<String, Value>> = parse_options(request.get("options"))
        .ok()
        .flatten()
        .and_then(|p| p.get("items").and_then(|v| v.as_array()).cloned())
        .map(|arr| {
            arr.into_iter()
                .filter_map(|v| v.as_object().cloned())
                .collect()
        })
        .unwrap_or_default();

    let mut out = Vec::new();
    for record in handoff {
        let Some(z0) = val_f64(record.get("z0_mm")) else {
            continue;
        };
        let Some(z1) = val_f64(record.get("z1_mm")) else {
            continue;
        };
        let Some(small_d) = val_f64(record.get("small_diameter_mm")) else {
            continue;
        };
        let Some(large_d) = val_f64(record.get("large_diameter_mm")) else {
            continue;
        };
        let r_lo = small_d / 2.0;
        let r_hi = large_d / 2.0;
        let kind = record
            .get("kind")
            .and_then(|v| v.as_str())
            .unwrap_or("entry_bore");
        let is_boss_recess = kind == "bore_boss_recess";
        let z_floor = if record.get("end").and_then(|v| v.as_str()) == Some("back") {
            z1
        } else {
            z0
        };
        let mut faces: Vec<i64> = Vec::new();
        for face in &geometry.face_features {
            if is_boss_recess && face.surface_type == "plane" {
                let Some(normal) = face.oriented_normal.or(face.normal) else {
                    continue;
                };
                if normal.2.abs() < 1.0 - 1e-6 || (face.center.2 - z_floor).abs() > 1e-4 {
                    continue;
                }
                let verts = crate::milling_features::face_vertices(geometry, face.index);
                if verts.is_empty() {
                    continue;
                }
                let max_r = verts
                    .iter()
                    .map(|p| sc_py::py_hypot(p.0, p.1))
                    .fold(0.0_f64, f64::max);
                let min_r = verts
                    .iter()
                    .map(|p| sc_py::py_hypot(p.0, p.1))
                    .fold(f64::INFINITY, f64::min);
                if max_r <= r_hi + 1e-3 && max_r > r_lo + 1e-3 && min_r >= r_lo - 1e-3 {
                    faces.push(face.index);
                }
                continue;
            }
            if is_boss_recess {
                if !matches!(face.surface_type.as_str(), "cone" | "cylinder" | "torus") {
                    continue;
                }
            } else if !matches!(face.surface_type.as_str(), "cone" | "cylinder") {
                continue;
            }
            let (Some(origin), Some(direction)) = (face.axis_origin, face.axis_direction) else {
                continue;
            };
            if sc_py::py_hypot(origin.0, origin.1) > 1e-5
                || sc_py::py_hypot(direction.0, direction.1) > 1e-5
            {
                continue;
            }
            let z = face.center.2;
            let z_tol = 1e-4;
            if !(z0 - z_tol <= z && z <= z1 + z_tol) {
                continue;
            }
            let radius = face.radius.unwrap_or(f64::NAN);
            if face.surface_type == "cone" {
                // `face.radius` on a STEP cone is `gp_Cone::RefRadius()` at `axis_origin`,
                // which may lie outside the trimmed face (e.g., at `z = +0.01` or at the apex).
                // Check the actual radial span of the trimmed face vertices when available.
                let verts = crate::milling_features::face_vertices(geometry, face.index);
                if !verts.is_empty() {
                    let max_r = verts
                        .iter()
                        .map(|p| sc_py::py_hypot(p.0, p.1))
                        .fold(0.0_f64, f64::max);
                    let min_r = verts
                        .iter()
                        .map(|p| sc_py::py_hypot(p.0, p.1))
                        .fold(f64::INFINITY, f64::min);
                    if is_boss_recess {
                        if !(max_r <= r_hi + 1e-3) {
                            continue;
                        }
                    } else if !(min_r >= r_lo - 1e-3
                        && max_r <= r_hi + 1e-3
                        && max_r > r_lo + 1e-5)
                    {
                        continue;
                    }
                } else if is_boss_recess {
                    if !(radius <= r_hi + 1e-4) {
                        continue;
                    }
                } else if !(r_lo - 1e-4 <= radius && radius <= r_hi + 1e-4) {
                    continue;
                }
            } else if is_boss_recess {
                if !(radius <= r_hi + 1e-4) {
                    continue;
                }
            } else if face.surface_type == "cylinder"
                && !(r_lo + 1e-6 < radius && radius <= r_hi + 1e-4)
            {
                continue;
            }
            faces.push(face.index);
        }
        if faces.is_empty() {
            continue;
        }
        let face_set: BTreeSet<i64> = faces.iter().copied().collect();
        let mut tight = false;
        for item in &parsed_items {
            let mut ids: BTreeSet<i64> = i64_list_from_value(item.get("face_ids"))
                .into_iter()
                .collect();
            if let Some(fid) = item.get("feature_id").and_then(|v| v.as_str()) {
                if let Some(rest) = fid.strip_prefix("face:") {
                    if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
                        if let Ok(parsed_id) = rest.parse::<i64>() {
                            ids.insert(parsed_id);
                        }
                    }
                }
            }
            if ids.is_disjoint(&face_set) {
                continue;
            }
            let spec = item.get("spec").and_then(|v| v.as_object());
            let spec_type = spec.and_then(|s| s.get("type")).and_then(|v| v.as_str());
            let (band, grade) = if matches!(spec_type, Some("plus_minus" | "fit")) {
                size_requirement(spec.unwrap(), Some(2.0 * r_hi))
            } else {
                (None, None)
            };
            let aspect = item.get("aspect").and_then(|v| v.as_str()).unwrap_or("");
            if HANDOFF_KEEP_ASPECTS.contains(&aspect)
                || grade.is_some_and(|g| g <= TIGHT_IT_GRADE)
                || band.is_some_and(|b| b <= TIGHT_BAND_MM + 1e-9)
            {
                tight = true;
            }
        }
        if tight {
            continue;
        }
        let kind = record
            .get("kind")
            .and_then(|v| v.as_str())
            .unwrap_or("entry_bore");
        let mut values = JsonMap::new();
        for key in [
            "large_diameter_mm",
            "small_diameter_mm",
            "depth_mm",
            "bore_depth_mm",
            "cone_included_angle_deg",
            "end",
        ] {
            if let Some(v) = record.get(key) {
                values.insert(key.to_string(), v.clone());
            }
        }
        values.insert("z_from_mm".to_string(), Value::from(z0));
        values.insert("z_to_mm".to_string(), Value::from(z1));
        values.insert(
            "depth_from_end_face_mm".to_string(),
            record.get("depth_mm").cloned().unwrap_or(Value::Null),
        );
        if kind == "entry_bore" {
            values.insert("diameter_mm".to_string(), Value::from(large_d));
        }
        faces.sort_unstable();
        let min_face = faces[0];
        let mut entry = JsonMap::new();
        entry.insert(
            "feature_id".to_string(),
            Value::String(format!("{kind}:{min_face}")),
        );
        entry.insert("kind".to_string(), Value::String(kind.to_string()));
        entry.insert("side".to_string(), Value::String("id".to_string()));
        entry.insert(
            "source_face_ids".to_string(),
            Value::Array(faces.into_iter().map(Value::from).collect()),
        );
        entry.insert(
            "route_to".to_string(),
            Value::String("cnc_milling".to_string()),
        );
        entry.insert("diameter_mm".to_string(), Value::from(r_hi * 2.0));
        entry.insert(
            "depth_mm".to_string(),
            record.get("depth_mm").cloned().unwrap_or(Value::Null),
        );
        entry.insert("z0_mm".to_string(), Value::from(z0));
        entry.insert("z1_mm".to_string(), Value::from(z1));
        entry.insert(
            "handoff_reason".to_string(),
            Value::String("no_lathe_tool".to_string()),
        );
        entry.insert("handoff_values".to_string(), Value::Object(values));
        entry.insert(
            "source_feature_ids".to_string(),
            record
                .get("feature_ids")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        out.push(entry);
    }
    out
}

// py: lathe_cam/v1_engine.py::_fill_axial_handoffs @ 14ea6da8c6e6
pub fn _fill_axial_handoffs(
    geometry: &StepGeometry,
    rows: &[JsonMap<String, Value>],
) -> ScResult<StepGeometry> {
    if let Some(filled) =
        crate::section_target::try_fill_axial_handoffs_2d(geometry, rows)
    {
        return Ok(filled);
    }
    _fill_axial_handoffs_3d(geometry, rows)
}

pub fn _fill_axial_handoffs_3d(
    geometry: &StepGeometry,
    rows: &[JsonMap<String, Value>],
) -> ScResult<StepGeometry> {
    #[cfg(not(feature = "full-3d-sim"))]
    {
        let _ = (geometry, rows);
        return Err(ScError::ValueError(
            "3D axial handoff filling is disabled in minimal WebAssembly builds.".to_string(),
        ));
    }
    #[cfg(feature = "full-3d-sim")]
    {
    // The turning target can be a SectionTarget: Python `geometry.shape` forwards to its 3D geometry.
    let geometry = crate::section_target::geometry_3d(geometry)?;
    let mut shape = extract_shape(&geometry)?.clone();
    let dir_z = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    for row in rows {
        let values = row
            .get("handoff_values")
            .and_then(|v| v.as_object())
            .ok_or_else(|| ScError::ValueError("handoff_values missing".to_string()))?;
        let z0 = val_f64(values.get("z_from_mm"))
            .ok_or_else(|| ScError::ValueError("z_from_mm missing".to_string()))?;
        let z1 = val_f64(values.get("z_to_mm"))
            .ok_or_else(|| ScError::ValueError("z_to_mm missing".to_string()))?;
        let small = val_f64(values.get("small_diameter_mm"))
            .ok_or_else(|| ScError::ValueError("small_diameter_mm missing".to_string()))?
            / 2.0;
        let large = val_f64(values.get("large_diameter_mm"))
            .ok_or_else(|| ScError::ValueError("large_diameter_mm missing".to_string()))?
            / 2.0;
        let end = values.get("end").and_then(|v| v.as_str()).unwrap_or("front");
        let axis = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, z0), &dir_z)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let kind = row.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        let fuse_opt = if kind == "bore_boss_recess" {
            // Fill the annular pocket around the closed central boss flush with the bore wall
            // up to the boss top so turning bores a clean flat-bottom hole to `z_boss` and
            // milling pockets the remaining annular recess around the boss (d2o#2328).
            let plug = BRepPrimAPI_MakeCylinder::new(&axis, large, z1 - z0)
                .and_then(|mut c| c.Shape())
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            Some(
                BRepAlgoAPI_Fuse::new(&shape, &plug)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?,
            )
        } else {
            let outer = if kind == "entry_cone" {
                let (r_z0, r_z1) = if end == "back" {
                    (large, small)
                } else {
                    (small, large)
                };
                BRepPrimAPI_MakeCone::new(&axis, r_z0, r_z1, z1 - z0)
                    .and_then(|mut c| c.Shape())
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?
            } else {
                BRepPrimAPI_MakeCylinder::new(&axis, large, z1 - z0)
                    .and_then(|mut c| c.Shape())
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?
            };
            let hole_axis = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, z0 - 1.0), &dir_z)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let hole = BRepPrimAPI_MakeCylinder::new(&hole_axis, small, z1 - z0 + 2.0)
                .and_then(|mut c| c.Shape())
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let cut = BRepAlgoAPI_Cut::new(&outer, &hole)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            if cut.IsDone() {
                let cut_shape = cut
                    .Shape()
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                Some(
                    BRepAlgoAPI_Fuse::new(&shape, &cut_shape)
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?,
                )
            } else {
                None
            }
        };
        let fuse = match fuse_opt {
            Some(f) if f.IsDone() => f,
            _ => {
                let fid = row
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("unknown");
                return Err(ScError::ValueError(format!(
                    "The turning target cannot keep the material of {fid}."
                )));
            }
        };
        let fused = fuse
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut unify = ShapeUpgrade_UnifySameDomain::new(&fused, true, true, true)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        unify
            .Build()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        shape = unify
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    let mut writer = STEPControl_Writer::new();
    writer
        .Transfer(&shape, STEPControl_AsIs)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let bytes = writer
        .write_to_bytes("turning-target.step")
        .map_err(|_| ScError::ValueError("turning target export failed".to_string()))?;
    #[cfg(feature = "probe")]
    probe_keep_target_bytes(&bytes);
    load_step_geometry_from_bytes(&bytes, "turning-target.step", None)
        .map_err(|e| ScError::RuntimeError(e.to_string()))
    }
}

/// Parity probe only (cargo feature `probe`, off in release builds): keep a copy of the hand-off turning
/// target STEP in `$SC_PROBE_TARGET_DIR`, so a probe can compare it with the Python file without the header.
#[cfg(feature = "probe")]
fn probe_keep_target_bytes(bytes: &[u8]) {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static COUNT: AtomicUsize = AtomicUsize::new(0);
    if let Some(dir) = std::env::var_os("SC_PROBE_TARGET_DIR") {
        let n = COUNT.fetch_add(1, Ordering::Relaxed);
        let name = format!("rs-{}-{n}.step", std::process::id());
        if let Err(e) = std::fs::write(std::path::Path::new(&dir).join(name), bytes) {
            eprintln!("probe: turning target write failed: {e}");
        }
    }
}

// py: lathe_cam/v1_engine.py::_turning_target @ a5096a836589
pub fn _turning_target(
    geometry: &StepGeometry,
    handed_off: &[JsonMap<String, Value>],
    envelopes: &[(f64, Vec<i64>, Option<f64>)],
) -> Result<StepGeometry, TargetUnresolvedError> {
    let by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let removed_set: BTreeSet<i64> = handed_off
        .iter()
        .flat_map(|f| i64_list_from_value(f.get("source_face_ids")))
        .collect();
    let removed: Vec<i64> = removed_set.iter().copied().collect();
    let nonturned: BTreeSet<i64> = by_id
        .iter()
        .filter(|(_, face)| !_turned_face(face))
        .map(|(fid, _)| *fid)
        .collect();

    let attempt_2d =
        (|| -> Result<(Vec<Vec<crate::section_boolean::Edge>>, f64, usize), String> {
            if removed.is_empty() || removed.iter().any(|fid| !by_id.contains_key(fid)) {
                return Err("feature_faces_unknown".to_string());
            }
            if !nonturned.is_subset(&removed_set) {
                return Err("nonturned_face_not_handed_off".to_string());
            }
            let mut attempts: Vec<Vec<i64>> = vec![removed.clone()];
            let kept: Vec<i64> = removed
                .iter()
                .copied()
                .filter(|fid| !_turned_face(by_id[fid]))
                .collect();
            if !kept.is_empty() && kept != removed {
                attempts.push(kept);
            }
            let avoid_sets: Vec<BTreeSet<i64>> = attempts
                .iter()
                .map(|a| a.iter().copied().chain(nonturned.iter().copied()).collect())
                .collect();
            turning_target_loops(geometry, &avoid_sets, envelopes)
                .map_err(|e| e.message().to_string())
        })();

    match attempt_2d {
        Err(reason) => {
            let short: String = reason.chars().take(60).collect();
            _fallback("turning_target", &short);
            let target3d = _turning_target_3d(geometry, handed_off, envelopes)?;
            let Some(z_bands) = target3d.z_bands else {
                return Ok(target3d.geometry);
            };
            let target = target3d.geometry;
            let model_res = extract_section_loops(
                &target,
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 1.0),
                Some((0.0, 1.0, 0.0)),
                None,
            );
            if let Ok(model) = model_res {
                if model.issues.is_empty() && !model.loops.is_empty() {
                    if let Ok(loops) = from_section(&model.loops) {
                        let mut prov = JsonMap::new();
                        prov.insert(
                            "features".to_string(),
                            Value::Array(
                                handed_off
                                    .iter()
                                    .filter_map(|f| f.get("feature_id").cloned())
                                    .collect(),
                            ),
                        );
                        prov.insert("method".to_string(), Value::String("z_bands".to_string()));
                        prov.insert(
                            "z_bands".to_string(),
                            Value::Array(z_bands.into_iter().map(Value::Object).collect()),
                        );
                        let target_arc = Arc::new(target.clone());
                        let mat = Arc::new(move || Ok((*target_arc).clone()));
                        if let Ok(st) =
                            SectionTarget::new(&loops, "turning_target", mat, Some(prov))
                        {
                            return Ok(attach_section_target(Arc::new(st)));
                        }
                    }
                }
            }
            Ok(target)
        }
        Ok((loops, bound, angle)) => {
            let mut provenance = JsonMap::new();
            provenance.insert(
                "features".to_string(),
                Value::Array(
                    handed_off
                        .iter()
                        .filter_map(|f| f.get("feature_id").cloned())
                        .collect(),
                ),
            );
            provenance.insert("section_angle_index".to_string(), Value::from(angle as i64));
            provenance.insert("containment_bound_mm".to_string(), Value::from(bound));
            if angle >= 16 {
                if let Some(env) = envelopes.get(angle - 16) {
                    provenance.insert("section_angle_rad".to_string(), Value::from(env.0));
                }
            }
            let geom_clone = geometry.clone();
            let handed_clone = handed_off.to_vec();
            let env_clone = envelopes.to_vec();
            let loops_clone = loops.clone();
            let mat = Arc::new(move || {
                // Materialize directly by revolving the already-proven 2D turning target loops
                // (avoids falling back into `BRepAlgoAPI_Defeaturing` / HANG-52 when `loops` came
                // from `heal_section` — d2o#2339).
                #[cfg(feature = "full-3d-sim")]
                {
                    let pieces = crate::section_target::_pieces(&loops_clone);
                    let mut model = crate::material_regions::section_from_pieces(
                        geom_clone.source_sha256.as_deref().unwrap_or(""),
                        (0.0, 0.0, 0.0),
                        (0.0, 0.0, 1.0),
                        (0.0, 1.0, 0.0),
                        &pieces,
                        None,
                    );
                    if model.issues.is_empty() && model.faces().len() == 1 {
                        if let Ok(dir_z) = gp_Dir::new(0.0, 0.0, 1.0) {
                            let ax1 = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir_z);
                            if let Ok(mut rev) = BRepPrimAPI_MakeRevol::new(
                                &model.faces()[0],
                                &ax1,
                                2.0 * std::f64::consts::PI,
                                true,
                            ) {
                                if let Ok(rev_shape) = rev.Shape() {
                                    let mut writer = STEPControl_Writer::new();
                                    if writer.Transfer(&rev_shape, STEPControl_AsIs).is_ok() {
                                        if let Ok(bytes) =
                                            writer.write_to_bytes("turning-target.step")
                                        {
                                            if let Ok(reloaded) = load_step_geometry_from_bytes(
                                                &bytes,
                                                "turning-target.step",
                                                None,
                                            ) {
                                                return Ok(reloaded);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                _turning_target_3d(&geom_clone, &handed_clone, &env_clone)
                    .map(|t| t.geometry)
                    .map_err(|e| ScError::ValueError(e.message))
            });
            let st = SectionTarget::new(&loops, "turning_target", mat, Some(provenance))
                .map_err(|e| TargetUnresolvedError::simple(e.message().to_string()))?;
            Ok(attach_section_target(Arc::new(st)))
        }
    }
}

// py: lathe_cam/v1_engine.py::_turning_target_3d @ 42896f267854
pub fn _turning_target_3d(
    geometry: &StepGeometry,
    handed_off: &[JsonMap<String, Value>],
    envelopes: &[(f64, Vec<i64>, Option<f64>)],
) -> Result<TurningTarget3d, TargetUnresolvedError> {
    #[cfg(not(feature = "full-3d-sim"))]
    {
        let _ = (geometry, handed_off, envelopes);
        return Err(TargetUnresolvedError::simple(
            "3D turning target defeaturing is disabled in minimal WebAssembly builds.".to_string(),
        ));
    }
    #[cfg(feature = "full-3d-sim")]
    {
    let orig_shape = extract_shape(geometry)?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(orig_shape, TopAbs_FACE, &mut faces)
        .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
    let by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();

    let removed_set: BTreeSet<i64> = handed_off
        .iter()
        .flat_map(|f| i64_list_from_value(f.get("source_face_ids")))
        .collect();
    let removed_all: Vec<i64> = removed_set.iter().copied().collect();
    let mut attempts: Vec<Vec<i64>> = vec![removed_all.clone()];
    let kept: Vec<i64> = removed_all
        .iter()
        .copied()
        .filter(|fid| by_id.get(fid).is_none_or(|f| !_turned_face(f)))
        .collect();
    if !kept.is_empty() && kept != removed_all {
        attempts.push(kept);
    }

    let failed = |features: &[JsonMap<String, Value>]| -> TargetUnresolvedError {
        let mut claimed: BTreeSet<i64> = handed_off
            .iter()
            .flat_map(|f| i64_list_from_value(f.get("source_face_ids")))
            .collect();
        for k in recognize_knurls(geometry, 1e-4) {
            for fid in i64_list_from_value(k.get("source_face_ids")) {
                claimed.insert(fid);
            }
        }
        let unclaimed: Vec<i64> = by_id
            .iter()
            .filter(|(fid, face)| !_turned_face(face) && !claimed.contains(fid))
            .map(|(fid, _)| *fid)
            .collect();
        if !unclaimed.is_empty() {
            let face = by_id[&unclaimed[0]];
            let kinds: BTreeSet<&str> = unclaimed
                .iter()
                .map(|fid| by_id[fid].surface_type.as_str())
                .collect();
            let kinds_str: Vec<&str> = kinds.into_iter().collect();
            let count = if unclaimed.len() == 1 {
                "1 face".to_string()
            } else {
                format!("{} faces", unclaimed.len())
            };
            let mut vals = JsonMap::new();
            vals.insert(
                "face_count".to_string(),
                Value::from(unclaimed.len() as i64),
            );
            if face.surface_type == "cylinder" {
                if let Some(r) = face.radius {
                    if r != 0.0 {
                        vals.insert("diameter_mm".to_string(), Value::from(py_round(2.0 * r, 6)));
                    }
                }
            }
            return TargetUnresolvedError {
                message: format!(
                    "The part has {count} ({}) that is neither turned nor a milling feature, so no turning target keeps it.",
                    kinds_str.join(", ")
                ),
                feature_ids: unclaimed.iter().map(|fid| format!("face:{fid}")).collect(),
                reason: Some("nonturned_face_unclaimed".to_string()),
                values: Some(vals),
            };
        }
        let msg = features
            .iter()
            .map(|f| {
                format!(
                    "Feature {} ({}) could not be removed from the turning target.",
                    f.get("feature_id").and_then(|v| v.as_str()).unwrap_or(""),
                    f.get("kind").and_then(|v| v.as_str()).unwrap_or("")
                )
            })
            .collect::<Vec<_>>()
            .join(" ");
        TargetUnresolvedError {
            message: msg,
            feature_ids: features
                .iter()
                .filter_map(|f| {
                    f.get("feature_id")
                        .and_then(|v| v.as_str())
                        .map(String::from)
                })
                .collect(),
            reason: None,
            values: None,
        }
    };

    if removed_all.is_empty()
        || removed_all
            .iter()
            .any(|&fid| fid < 0 || fid >= faces.Size() as i64)
    {
        return Err(failed(handed_off));
    }

    let measure = |s: &TopoDS_Shape, kind: &str| -> ScResult<f64> {
        let mut props = GProp_GProps::new();
        match kind {
            "volume" => brepgprop::VolumeProperties(s, &mut props)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?,
            "area" => brepgprop::SurfaceProperties(s, &mut props)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?,
            "length" => brepgprop::LinearProperties(s, &mut props)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?,
            _ => return Err(ScError::ValueError(format!("unknown measure kind {kind}"))),
        }
        Ok(props.Mass().abs())
    };

    let initial_volume = measure(orig_shape, "volume")?;
    let volume_tol = (initial_volume * 1e-9).max(1e-7);

    let common =
        |a: &TopoDS_Shape, b: &TopoDS_Shape| -> Result<TopoDS_Shape, TargetUnresolvedError> {
            let op = BRepAlgoAPI_Common::new(a, b)
                .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
            if !op.IsDone() {
                return Err(failed(handed_off));
            }
            op.Shape()
                .map_err(|e| TargetUnresolvedError::simple(e.to_string()))
        };

    let unresolved = |s: &TopoDS_Shape,
                      removed: &[i64]|
     -> Result<Vec<JsonMap<String, Value>>, TargetUnresolvedError> {
        let mut remaining = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(s, TopAbs_FACE, &mut remaining)
            .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
        let changed =
            remaining.Size() < faces.Size() || measure(s, "volume")? > initial_volume + volume_tol;
        let valid = BRepCheck_Analyzer::new(s)
            .map(|a| a.IsValid())
            .unwrap_or(false);
        if !changed || !valid {
            return Ok(handed_off.to_vec());
        }
        let lost = BRepAlgoAPI_Cut::new(orig_shape, s)
            .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
        if !lost.IsDone() {
            return Ok(handed_off.to_vec());
        }
        let lost_shape = lost
            .Shape()
            .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
        if measure(&lost_shape, "volume")? > volume_tol {
            return Ok(handed_off.to_vec());
        }
        let builder = BRep_Builder::new();
        let mut boundary = TopoDS_Compound::new();
        builder
            .MakeCompound(&mut boundary)
            .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
        let mut boundary_shape = boundary;
        for idx in 1..=remaining.Size() {
            let key = remaining
                .FindKey(idx)
                .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
            builder
                .Add(&mut boundary_shape, &key)
                .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
        }
        let removed_lookup: BTreeSet<i64> = removed.iter().copied().collect();
        let mut still = Vec::new();
        for f in handed_off {
            let mut survives = false;
            for fid in i64_list_from_value(f.get("source_face_ids")) {
                if !removed_lookup.contains(&fid) {
                    continue;
                }
                let fk = faces
                    .FindKey((fid + 1) as i32)
                    .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
                let c = common(&fk, &boundary_shape)?;
                if measure(&c, "area")? > 1e-7 {
                    survives = true;
                    break;
                }
            }
            if survives {
                still.push(f.clone());
            }
        }
        Ok(still)
    };

    let heal = |removed: &[i64]| -> Result<
        (Option<TopoDS_Shape>, Vec<JsonMap<String, Value>>),
        TargetUnresolvedError,
    > {
        let mut op = BRepAlgoAPI_Defeaturing::new();
        op.SetShape(orig_shape);
        for &fid in removed {
            let fk = faces
                .FindKey((fid + 1) as i32)
                .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
            op.AddFaceToRemove(&fk);
        }
        let shape_opt = match op.Build() {
            Ok(()) if op.IsDone() => op.Shape().ok(),
            _ => None,
        };
        let pend = match &shape_opt {
            Some(sh) if !sh.IsNull() => unresolved(sh, removed)?,
            _ => handed_off.to_vec(),
        };
        Ok((shape_opt, pend))
    };

    let mut z_bands: Option<Vec<JsonMap<String, Value>>> = None;
    let mut final_shape: Option<TopoDS_Shape> = None;
    let mut pending: Vec<JsonMap<String, Value>> = handed_off.to_vec();

    // Fail fast with `nonturned_face_unclaimed` before extracting 16 sections, Z-bands, or
    // invoking 3D `BRepAlgoAPI_Defeaturing` (HANG-52) whenever unclaimed non-turned faces exist
    // outside `removed_set` (plus knurls and hex flats): removing only `removed_set` cannot
    // resolve them (d2o#2329, d2o#2339).
    let has_unclaimed_nonturned = {
        let mut claimed: BTreeSet<i64> = removed_set.clone();
        for k in recognize_knurls(geometry, 1e-4) {
            for fid in i64_list_from_value(k.get("source_face_ids")) {
                claimed.insert(fid);
            }
        }
        if let Ok(hex) = crate::hex_stock::source_hex_stock(geometry) {
            for fid in i64_list_from_value(hex.get("flat_face_ids")) {
                claimed.insert(fid);
            }
        }
        by_id
            .iter()
            .any(|(fid, face)| !_turned_face(face) && !claimed.contains(fid))
    };
    if has_unclaimed_nonturned {
        return Err(failed(&pending));
    }

    // Try fast axisymmetric section revolution and Z-banded target construction FIRST before
    // invoking SolidCore's 3D `BRepAlgoAPI_Defeaturing`, which can hang (>180s) on intersecting
    // cross-holes and multi-face turn-mill features (SolidCore HANG-52).
    {
        let meets = |section: &SectionModel,
                     section_envelope: &BTreeSet<i64>,
                     face_ids: &BTreeSet<i64>|
         -> bool {
            let active: BTreeSet<i64> = face_ids.difference(section_envelope).copied().collect();
            for lp in &section.loops {
                let edges = lp
                    .get("edges")
                    .and_then(|v| v.as_array())
                    .map(|a| a.as_slice())
                    .unwrap_or(&[]);
                for e_val in edges {
                    let Some(e) = e_val.as_object() else {
                        continue;
                    };
                    let length = if e.get("kind").and_then(|v| v.as_str()) == Some("arc") {
                        let r = val_f64(e.get("radius_mm")).unwrap_or(0.0);
                        let sw = val_f64(e.get("sweep_rad")).unwrap_or(0.0);
                        r * sw.abs()
                    } else {
                        let pts = points_zr_of(e);
                        pts.windows(2)
                            .map(|w| sc_py::py_hypot(w[1].0 - w[0].0, w[1].1 - w[0].1))
                            .sum()
                    };
                    if length <= 1e-6 {
                        continue;
                    }
                    for fid in i64_list_from_value(e.get("face_ids")) {
                        if active.contains(&fid) {
                            return true;
                        }
                    }
                }
            }
            false
        };

        let mut sections: Vec<(SectionModel, BTreeSet<i64>)> = Vec::with_capacity(16);
        for i in 0..16 {
            let angle = (i as f64) * std::f64::consts::PI / 8.0;
            if let Ok(sec) = extract_section_loops(
                geometry,
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 1.0),
                Some((angle.cos(), angle.sin(), 0.0)),
                None,
            ) {
                sections.push((sec, BTreeSet::new()));
            }
        }
        let ax1 = gp_Ax1::new(
            &gp_Pnt::new(0.0, 0.0, 0.0),
            &gp_Dir::new(0.0, 0.0, 1.0)
                .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?,
        );
        let nonturned_ids: BTreeSet<i64> = by_id
            .iter()
            .filter(|(_, f)| !_turned_face(f))
            .map(|(fid, _)| *fid)
            .collect();
        for rem in &attempts {
            let avoid: BTreeSet<i64> = rem
                .iter()
                .copied()
                .chain(nonturned_ids.iter().copied())
                .collect();
            let mut extra: Vec<(SectionModel, BTreeSet<i64>)> = Vec::new();
            for (angle, env_ids, bore_end) in envelopes {
                let env_set: BTreeSet<i64> = env_ids.iter().copied().collect();
                if let Ok(sec) = envelope_section(geometry, *angle, &env_set, &avoid, *bore_end) {
                    extra.push((sec, env_set));
                }
            }
            for (sec, env_set) in sections.iter_mut().chain(extra.iter_mut()) {
                if !sec.issues.is_empty() || sec.faces().len() != 1 {
                    continue;
                }
                if meets(sec, env_set, &avoid) {
                    continue;
                }
                if let Ok(mut rev) = BRepPrimAPI_MakeRevol::new(
                    &sec.faces()[0],
                    &ax1,
                    2.0 * std::f64::consts::PI,
                    true,
                ) {
                    if let Ok(rev_shape) = rev.Shape() {
                        if unresolved(&rev_shape, rem)?.is_empty() {
                            final_shape = Some(rev_shape);
                            pending.clear();
                            break;
                        }
                    }
                }
            }
            if final_shape.is_some() {
                break;
            }
        }
        if final_shape.is_none() {
            let angles: Vec<f64> = envelopes
                .iter()
                .filter(|(_, _, bore_end)| bore_end.is_none())
                .map(|(a, _, _)| *a)
                .collect();
            for rem in &attempts {
                let avoid: BTreeSet<i64> = rem
                    .iter()
                    .copied()
                    .chain(nonturned_ids.iter().copied())
                    .collect();
                if let Some((banded, bands)) = banded_target(geometry, &avoid, &angles)? {
                    if unresolved(&banded, rem)?.is_empty() {
                        final_shape = Some(banded);
                        z_bands = Some(bands);
                        pending.clear();
                        break;
                    }
                }
            }
        }
    }

    if final_shape.is_none() {
        for rem in &attempts {
            let (sh, pend) = heal(rem)?;
            pending = pend;
            if pending.is_empty() {
                final_shape = sh;
                break;
            }
        }
    }

    if final_shape.is_none() {
        return Err(failed(&pending));
    }

    let shape = final_shape.ok_or_else(|| failed(&pending))?;
    let mut writer = STEPControl_Writer::new();
    writer
        .Transfer(&shape, STEPControl_AsIs)
        .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
    let bytes = writer
        .write_to_bytes("turning-target.step")
        .map_err(|_| TargetUnresolvedError::simple("turning target export failed"))?;
    let target = load_step_geometry_from_bytes(&bytes, "turning-target.step", None)
        .map_err(|e| TargetUnresolvedError::simple(e.to_string()))?;
    let knurl_ids: BTreeSet<i64> = recognize_knurls(&target, 1e-4)
        .iter()
        .flat_map(|k| i64_list_from_value(k.get("source_face_ids")))
        .collect();
    if target.body_count != 1 || !_nonturning_features(&target, &knurl_ids)?.is_empty() {
        return Err(failed(handed_off));
    }
    Ok(TurningTarget3d {
        geometry: target,
        z_bands,
    })
    }
}

// py: lathe_cam/v1_engine.py::_nonturning_features @ b65dd3853983
pub fn _nonturning_features(
    geometry: &StepGeometry,
    exclude_face_ids: &BTreeSet<i64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    recognize_nonturning(geometry, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), exclude_face_ids)
}

// py: lathe_cam/v1_engine.py::_keyway_routes @ 9f3a81151909
pub fn _keyway_routes(
    nonturning: Vec<JsonMap<String, Value>>,
    request: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let options = request.get("options").and_then(|v| v.as_object());
    let owned_val = options.and_then(|o| o.get("owned_milling_cutters"));
    let cutters = parse_owned_cutters(owned_val)?;
    let Some(cutters) = cutters else {
        return Ok(nonturning);
    };
    let kw = keyway_routes(&nonturning, &cutters);
    Ok(gear_teeth_routes(&kw, &cutters))
}

// py: lathe_cam/v1_engine.py::_radial_bosses @ 713226879c3d
pub fn _radial_bosses(
    geometry: &StepGeometry,
    exclude_face_ids: &BTreeSet<i64>,
) -> Vec<JsonMap<String, Value>> {
    recognize_radial_bosses(geometry, exclude_face_ids)
}

#[derive(Debug, Clone)]
pub struct ThreadEnds {
    pub chamfers: Vec<f64>,
    pub grooves: Vec<(f64, Option<f64>)>,
    pub free: bool,
}

// py: lathe_cam/v1_engine.py::_thread_ends @ 1092af8a930f
pub fn _thread_ends(
    feature: &JsonMap<String, Value>,
    profile: &[JsonMap<String, Value>],
    part_z: Option<(f64, f64)>,
) -> ThreadEnds {
    let side = feature.get("side").and_then(|v| v.as_str()).unwrap_or("");
    let radius = val_f64(feature.get("diameter_mm")).unwrap_or(0.0) / 2.0;
    let z0 = val_f64(feature.get("z_from_mm")).unwrap_or(0.0);
    let z1 = val_f64(feature.get("z_to_mm")).unwrap_or(0.0);
    let (lo, hi) = if z0 <= z1 { (z0, z1) } else { (z1, z0) };
    let touch = |z: f64, end: f64| (z - end).abs() < 1e-4;

    let grooves: Vec<&JsonMap<String, Value>> = profile
        .iter()
        .filter(|g| {
            g.get("kind").and_then(|v| v.as_str()) == Some("groove")
                && g.get("side").and_then(|v| v.as_str()) == Some(side)
                && val_f64(g.get("z0_mm")).is_some()
                && val_f64(g.get("z1_mm")).is_some()
        })
        .collect();
    let lines: Vec<(&str, Vec<(f64, f64)>)> = profile
        .iter()
        .filter_map(|f| {
            if f.get("side").and_then(|v| v.as_str()) != Some(side) {
                return None;
            }
            let k = f.get("kind").and_then(|v| v.as_str())?;
            if !matches!(k, "chamfer" | "cylinder") {
                return None;
            }
            let pts = points_zr_of(f);
            if pts.len() < 2 {
                return None;
            }
            Some((k, pts))
        })
        .collect();

    let inward = |r: f64| {
        if side == "od" {
            r < radius - 1e-6
        } else {
            r > radius + 1e-6
        }
    };

    let mut chamfers = Vec::new();
    for (kind, pts) in &lines {
        if *kind != "chamfer" {
            continue;
        }
        let first = pts[0];
        let last = *pts.last().unwrap();
        for (near, far) in [(first, last), (last, first)] {
            if (touch(near.0, lo) || touch(near.0, hi))
                && (near.1 - radius).abs() < 1e-3
                && inward(far.1)
                && !(lo < far.0 && far.0 < hi)
                && !grooves.iter().any(|g| {
                    let ga = val_f64(g.get("z0_mm")).unwrap_or(0.0);
                    let gb = val_f64(g.get("z1_mm")).unwrap_or(0.0);
                    let (glo, ghi) = if ga <= gb { (ga, gb) } else { (gb, ga) };
                    glo - 1e-4 <= far.0 && far.0 <= ghi + 1e-4
                })
            {
                chamfers.push(far.1);
            }
        }
    }

    let mut ends = Vec::new();
    for groove in &grooves {
        let ga = val_f64(groove.get("z0_mm")).unwrap_or(0.0);
        let gb = val_f64(groove.get("z1_mm")).unwrap_or(0.0);
        let (a, b) = if ga <= gb { (ga, gb) } else { (gb, ga) };
        if touch(b, lo) || touch(a, hi) {
            let other = if touch(b, lo) { a } else { b };
            let mut past: Option<f64> = None;
            for (kind, pts) in &lines {
                if *kind != "cylinder" {
                    continue;
                }
                let mid_z = (pts[0].0 + pts.last().unwrap().0) / 2.0;
                for &(z, r) in &[pts[0], *pts.last().unwrap()] {
                    if touch(z, other) && !(a + 1e-4 < mid_z && mid_z < b - 1e-4) {
                        past = Some(r);
                        break;
                    }
                }
                if past.is_some() {
                    break;
                }
            }
            ends.push((val_f64(groove.get("radius_mm")).unwrap_or(0.0), past));
        }
    }

    let free = part_z.is_some_and(|(pz0, pz1)| {
        touch(pz0, lo) || touch(pz0, hi) || touch(pz1, lo) || touch(pz1, hi)
    });
    ThreadEnds {
        chamfers,
        grooves: ends,
        free,
    }
}

// py: lathe_cam/v1_engine.py::_thread_evidence @ 5508078c8a0d
pub fn _thread_evidence(
    feature: &JsonMap<String, Value>,
    spec: &ThreadSpec,
    ends: &ThreadEnds,
) -> bool {
    let tol = THREAD_EVIDENCE_TOL_MM;
    let d = val_f64(feature.get("diameter_mm")).unwrap_or(0.0);
    let side = feature.get("side").and_then(|v| v.as_str()).unwrap_or("");
    let (start, relief) = if side == "od" {
        let st: Vec<bool> = ends
            .chamfers
            .iter()
            .map(|&r| 2.0 * r <= spec.minor_mm() + tol)
            .collect();
        let rel = ends.grooves.iter().any(|&(bottom, past)| {
            2.0 * bottom <= spec.minor_mm() + tol && past.is_some_and(|p| 2.0 * p > d + tol)
        });
        (st, rel)
    } else {
        let st: Vec<bool> = ends
            .chamfers
            .iter()
            .map(|&r| 2.0 * r >= spec.major_mm - tol)
            .collect();
        let rel = ends.grooves.iter().any(|&(bottom, past)| {
            2.0 * bottom >= spec.major_mm - tol && past.is_some_and(|p| 2.0 * p < d - tol)
        });
        (st, rel)
    };
    start.iter().any(|&b| b) || relief || (ends.free && start.is_empty())
}

// py: lathe_cam/v1_engine.py::_crosses @ a3a3f8a820ca
pub fn _crosses(feature: &JsonMap<String, Value>, hole: &JsonMap<String, Value>) -> bool {
    let origin = hole.get("axis_origin").and_then(|v| v.as_array());
    let direction = hole.get("axis_direction").and_then(|v| v.as_array());
    let Some(hole_d) = val_f64(hole.get("diameter_mm")) else {
        return false;
    };
    let (Some(orig), Some(dir)) = (origin, direction) else {
        return false;
    };
    if orig.len() < 3 || dir.len() < 3 {
        return false;
    }
    let (ox, oy, oz) = (
        orig[0].as_f64().unwrap_or(0.0),
        orig[1].as_f64().unwrap_or(0.0),
        orig[2].as_f64().unwrap_or(0.0),
    );
    let (dx, dy) = (
        dir[0].as_f64().unwrap_or(0.0),
        dir[1].as_f64().unwrap_or(0.0),
    );
    let z0 = val_f64(feature.get("z_from_mm")).unwrap_or(0.0);
    let z1 = val_f64(feature.get("z_to_mm")).unwrap_or(0.0);
    let (lo, hi) = if z0 <= z1 { (z0, z1) } else { (z1, z0) };
    let r = hole_d / 2.0;
    let planar = sc_py::py_hypot(dx, dy);
    let offset = if planar > 1e-9 {
        (ox * dy - oy * dx).abs() / planar
    } else {
        f64::INFINITY
    };
    let feat_d = val_f64(feature.get("diameter_mm")).unwrap_or(0.0);
    lo - r < oz && oz < hi + r && offset < feat_d / 2.0
}

// py: lathe_cam/v1_engine.py::_thread_candidates @ 2af293417192
pub fn _thread_candidates(
    features: &[JsonMap<String, Value>],
    added: &BTreeSet<String>,
    profile: Option<&[JsonMap<String, Value>]>,
    holes: &[JsonMap<String, Value>],
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut result = Vec::new();
    let mut seen: BTreeSet<(String, PyFloat, PyFloat, PyFloat)> = BTreeSet::new();
    let profile = profile.unwrap_or(features);

    let largest: Option<f64> = features
        .iter()
        .filter(|f| {
            matches!(
                f.get("side").and_then(|v| v.as_str()),
                Some("od" | "radial_wall")
            )
        })
        .filter_map(|f| val_f64(f.get("diameter_mm")))
        .reduce(f64::max);

    let centres: Vec<(f64, f64)> = features
        .iter()
        .filter(|f| f.get("kind").and_then(|v| v.as_str()) == Some("centre_hole"))
        .filter_map(|f| {
            let a = val_f64(f.get("z_from_mm"))?;
            let b = val_f64(f.get("z_to_mm"))?;
            Some(if a <= b { (a, b) } else { (b, a) })
        })
        .collect();

    let spans = |kinds: &[&str]| -> Vec<(String, f64, f64)> {
        features
            .iter()
            .filter_map(|f| {
                let k = f.get("kind").and_then(|v| v.as_str())?;
                if !kinds.contains(&k) {
                    return None;
                }
                let a = val_f64(f.get("z_from_mm"))?;
                let b = val_f64(f.get("z_to_mm"))?;
                let s = f
                    .get("side")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                Some(if a <= b { (s, a, b) } else { (s, b, a) })
            })
            .collect()
    };

    let modeled = spans(&["thread_od", "thread_id"]);
    let grooves = spans(&["groove"]);
    let keyed = spans(THREAD_EXCLUDING_KINDS);
    let tapers = spans(THREAD_EXCLUDING_TAPER_KINDS);
    let radial_holes: Vec<&JsonMap<String, Value>> = holes
        .iter()
        .filter(|h| h.get("kind").and_then(|v| v.as_str()) == Some("radial_hole"))
        .collect();

    let seats: BTreeSet<(String, PyFloat)> = features
        .iter()
        .filter_map(|f| {
            let k = f.get("kind").and_then(|v| v.as_str())?;
            if !matches!(k, "od_cylinder" | "id_cylinder" | "bore") {
                return None;
            }
            let d = val_f64(f.get("diameter_mm"))?;
            let z0 = val_f64(f.get("z_from_mm"))?;
            let z1 = val_f64(f.get("z_to_mm"))?;
            let (flo, fhi) = if z0 <= z1 { (z0, z1) } else { (z1, z0) };
            if keyed
                .iter()
                .any(|(_, a, b)| *a < fhi - 1e-4 && *b > flo + 1e-4)
            {
                let side = f
                    .get("side")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                Some((side, PyFloat(py_round(d, 6))))
            } else {
                None
            }
        })
        .collect();

    let mut zs: Vec<f64> = profile
        .iter()
        .flat_map(|f| points_zr_of(f).into_iter().map(|p| p.0))
        .collect();
    if zs.is_empty() {
        for f in features {
            if let Some(a) = val_f64(f.get("z_from_mm")) {
                zs.push(a);
            }
            if let Some(b) = val_f64(f.get("z_to_mm")) {
                zs.push(b);
            }
        }
    }
    let part_z = if zs.is_empty() {
        None
    } else {
        Some((
            zs.iter().copied().fold(f64::INFINITY, f64::min),
            zs.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        ))
    };

    for feature in features {
        let kind = feature.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        if !matches!(kind, "od_cylinder" | "id_cylinder" | "bore") {
            continue;
        }
        let Some(diameter) = val_f64(feature.get("diameter_mm")) else {
            continue;
        };
        let fid = feature
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        if added.contains(fid) {
            continue;
        }
        let side = feature.get("side").and_then(|v| v.as_str()).unwrap_or("");
        let (Some(z_from), Some(z_to)) = (
            val_f64(feature.get("z_from_mm")),
            val_f64(feature.get("z_to_mm")),
        ) else {
            continue;
        };
        let (lo, hi) = if z_from <= z_to {
            (z_from, z_to)
        } else {
            (z_to, z_from)
        };
        if side == "id"
            && centres
                .iter()
                .any(|&(clo, chi)| clo - 1e-6 <= lo && hi <= chi + 1e-6)
        {
            continue;
        }
        if side == "od" && largest.is_none_or(|l| diameter >= l - 1e-6) {
            continue;
        }
        if modeled
            .iter()
            .any(|(s, a, b)| s == side && *a < hi - 1e-4 && *b > lo + 1e-4)
            || tapers
                .iter()
                .any(|(s, a, b)| s == side && *a < hi - 1e-4 && *b > lo + 1e-4)
            || seats.contains(&(side.to_string(), PyFloat(py_round(diameter, 6))))
            || grooves
                .iter()
                .any(|(s, a, b)| s == side && *a - 1e-4 <= lo && hi <= *b + 1e-4)
            || keyed
                .iter()
                .any(|(_, a, b)| *a < hi - 1e-4 && *b > lo + 1e-4)
            || radial_holes.iter().any(|h| _crosses(feature, h))
        {
            continue;
        }
        let ends = _thread_ends(feature, profile, part_z);
        if ends.grooves.iter().any(|&(_, past)| {
            past.is_some_and(|p| (2.0 * p - diameter).abs() <= THREAD_EVIDENCE_TOL_MM)
        }) {
            continue;
        }
        let mut suggestions = if side == "id" {
            match_tapped_bore_candidates(diameter)?
        } else {
            match_candidates(diameter, side, 0.2)?
        };
        let mut trapezoidal = match_trapezoidal_candidates(diameter, side, 0.2)?;
        suggestions.retain(|s| _thread_evidence(feature, s, &ends));
        trapezoidal.retain(|s| _thread_evidence(feature, s, &ends));
        let mut offered = true;
        let length = (z_to - z_from).abs();
        if length > MAX_THREAD_LENGTH_DIAMETERS * diameter + 1e-9 {
            offered = false;
        }
        suggestions.retain(|s| length + 1e-9 >= 2.0 * s.pitch_mm);
        trapezoidal.retain(|s| length + 1e-9 >= 2.0 * s.pitch_mm);
        suggestions.sort_by_key(|s| {
            let coarse = COARSE_PITCH_MM
                .iter()
                .find(|(m, _)| (*m - s.major_mm).abs() < 1e-9)
                .map(|(_, p)| *p);
            coarse.is_none_or(|p| (s.pitch_mm - p).abs() > 1e-9)
        });
        let key = (
            side.to_string(),
            PyFloat(diameter),
            PyFloat(z_from),
            PyFloat(z_to),
        );
        if (!suggestions.is_empty() || !trapezoidal.is_empty()) && seen.insert(key) {
            let mut row = JsonMap::new();
            row.insert("side".to_string(), Value::String(side.to_string()));
            row.insert("diameter_mm".to_string(), Value::from(diameter));
            row.insert("z_from_mm".to_string(), Value::from(z_from));
            row.insert("z_to_mm".to_string(), Value::from(z_to));
            row.insert(
                "suggested".to_string(),
                Value::Array(
                    suggestions
                        .into_iter()
                        .map(|s| Value::String(s.designation))
                        .collect(),
                ),
            );
            row.insert(
                "suggested_trapezoidal".to_string(),
                Value::Array(
                    trapezoidal
                        .into_iter()
                        .map(|s| Value::String(s.designation))
                        .collect(),
                ),
            );
            row.insert("offered".to_string(), Value::Bool(offered));
            result.push(row);
        }
    }
    Ok(result)
}

// py: lathe_cam/v1_engine.py::_d2o_thread_fields @ 5959198d3b72
pub fn _d2o_thread_fields(
    item: &JsonMap<String, Value>,
    where_label: &str,
) -> ScResult<JsonMap<String, Value>> {
    let mut out = JsonMap::new();
    let range_re =
        Regex::new(r"^\s*(\d+(?:\.\d+)?)\s*(?:-|\u{2013}|to)\s*(\d+(?:\.\d+)?)\s*(?:mm)?\s*$")
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    for &(source, key) in D2O_THREAD_FIELDS {
        let Some(raw) = item.get(source) else {
            continue;
        };
        if raw.is_null() {
            continue;
        }
        let parsed: Value = if key == "pitch_range_mm" {
            let candidate = if let Some(s) = raw.as_str() {
                if let Some(caps) = range_re.captures(s) {
                    let a: f64 = caps[1].parse().unwrap_or(f64::NAN);
                    let b: f64 = caps[2].parse().unwrap_or(f64::NAN);
                    Value::Array(vec![Value::from(a), Value::from(b)])
                } else {
                    raw.clone()
                }
            } else {
                raw.clone()
            };
            let arr = candidate.as_array().ok_or_else(|| {
                ScError::ValueError(format!(
                    "{where_label} pitch_range must be two positive numbers, the smaller first."
                ))
            })?;
            if arr.len() != 2 {
                return Err(ScError::ValueError(format!(
                    "{where_label} pitch_range must be two positive numbers, the smaller first."
                )));
            }
            let v0 = val_f64(arr.first());
            let v1 = val_f64(arr.get(1));
            let (Some(a), Some(b)) = (v0, v1) else {
                return Err(ScError::ValueError(format!(
                    "{where_label} pitch_range must be two positive numbers, the smaller first."
                )));
            };
            if !finite(&Value::from(a)) || !finite(&Value::from(b)) || a <= 0.0 || b <= 0.0 || a > b
            {
                return Err(ScError::ValueError(format!(
                    "{where_label} pitch_range must be two positive numbers, the smaller first."
                )));
            }
            Value::Array(vec![Value::from(a), Value::from(b)])
        } else {
            let Some(num) = val_f64(Some(raw)) else {
                return Err(ScError::ValueError(format!(
                    "{where_label} {source} must be a positive finite number."
                )));
            };
            if !finite(&Value::from(num)) || num <= 0.0 {
                return Err(ScError::ValueError(format!(
                    "{where_label} {source} must be a positive finite number."
                )));
            }
            Value::from(num)
        };
        if let Some(existing) = out.get(key) {
            if existing != &parsed {
                return Err(ScError::ValueError(format!(
                    "{where_label} gives two values for {key}."
                )));
            }
        }
        out.insert(key.to_string(), parsed);
    }
    Ok(out)
}

// py: lathe_cam/v1_engine.py::_apply_d2o_thread_fields @ a38f85a9716c
pub fn _apply_d2o_thread_fields(
    machine: &mut JsonMap<String, Value>,
    tooling: &JsonMap<String, Value>,
    rows: &mut IndexMap<String, JsonMap<String, Value>>,
    assembly_id: &dyn Fn(&JsonMap<String, Value>) -> Option<String>,
) -> ScResult<()> {
    let catalogue: IndexMap<String, JsonMap<String, Value>> = catalogue_rows_ref()
        .iter()
        .filter(|r| {
            r.get("role")
                .and_then(|v| v.as_str())
                .is_some_and(|s| s.starts_with("thread_"))
        })
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r.clone()))
        })
        .collect();

    let ensure_thread_row = |aid: &str,
                             machine: &mut JsonMap<String, Value>,
                             rows: &mut IndexMap<String, JsonMap<String, Value>>|
     -> bool {
        if !rows.contains_key(aid) {
            if let Some(cat_row) = catalogue.get(aid) {
                let copy = cat_row.clone();
                push_json_array_item(machine, "assemblies", Value::Object(copy.clone()));
                rows.insert(aid.to_string(), copy);
            }
        }
        rows.get(aid)
            .and_then(|r| r.get("role"))
            .and_then(|v| v.as_str())
            .is_some_and(|s| s.starts_with("thread_"))
    };

    for &name in D2O_TOOL_LIMIT_LISTS {
        let items = tooling
            .get(name)
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        for item_val in &items {
            let Some(item) = item_val.as_object() else {
                continue;
            };
            let label = item
                .get("assembly_id")
                .or_else(|| item.get("tool_key"))
                .and_then(|v| v.as_str())
                .unwrap_or("None");
            let fields = _d2o_thread_fields(item, &format!("tooling.{name} {label}"))?;
            if fields.is_empty() {
                continue;
            }
            if let Some(aid) = assembly_id(item) {
                if ensure_thread_row(&aid, machine, rows) {
                    if let Some(row) = rows.get_mut(&aid) {
                        for (k, v) in fields {
                            row.insert(k, v);
                        }
                        row.insert(
                            "thread_fields_source".to_string(),
                            Value::String("d2o_tooling".to_string()),
                        );
                    }
                }
            }
        }
    }

    if let Some(inv) = tooling.get("inventory").and_then(|v| v.as_object()) {
        let inserts = inv
            .get("inserts")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        for item_val in &inserts {
            let Some(item) = item_val.as_object() else {
                continue;
            };
            let specs = item.get("specs").and_then(|v| v.as_object());
            let mut merged = specs.cloned().unwrap_or_default();
            for (k, v) in item {
                merged.insert(k.clone(), v.clone());
            }
            let item_id = item
                .get("item_id")
                .and_then(|v| v.as_str())
                .unwrap_or("None");
            let fields =
                _d2o_thread_fields(&merged, &format!("tooling.inventory insert {item_id}"))?;
            let code = item
                .get("iso_code")
                .or_else(|| specs.and_then(|s| s.get("iso_code")))
                .and_then(|v| v.as_str());
            if fields.is_empty() {
                continue;
            }
            let Some(code_str) = code else {
                continue;
            };
            if code_str.is_empty() {
                continue;
            }
            let all_aids: Vec<String> = rows.keys().chain(catalogue.keys()).cloned().collect();
            for aid in all_aids {
                let candidate = rows.get(&aid).or_else(|| catalogue.get(&aid));
                let Some(cand) = candidate else {
                    continue;
                };
                let is_thread = cand
                    .get("role")
                    .and_then(|v| v.as_str())
                    .is_some_and(|s| s.starts_with("thread_"));
                let cand_code = cand
                    .get("insert_iso")
                    .or_else(|| cand.get("insert_code"))
                    .and_then(|v| v.as_str());
                if is_thread && _codes_match(Some(code_str), cand_code) {
                    if ensure_thread_row(&aid, machine, rows) {
                        if let Some(row) = rows.get_mut(&aid) {
                            for (k, v) in &fields {
                                row.insert(k.clone(), v.clone());
                            }
                            row.insert(
                                "thread_fields_source".to_string(),
                                Value::String("d2o_tooling".to_string()),
                            );
                        }
                    }
                }
            }
        }
    }

    // Write mutated rows back into machine["assemblies"].
    if let Some(Value::Array(arr)) = machine.get_mut("assemblies") {
        for item in arr.iter_mut() {
            if let Some(obj) = item.as_object_mut() {
                if let Some(aid) = obj
                    .get("assembly_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                {
                    if let Some(updated) = rows.get(&aid) {
                        *obj = updated.clone();
                    }
                }
            }
        }
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_apply_d2o_tool_limits @ 66a508635ee4
pub fn _apply_d2o_tool_limits(
    machine: &mut JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
) -> ScResult<()> {
    let tooling = request
        .get("tooling")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let mut rows: IndexMap<String, JsonMap<String, Value>> = machine
        .get("assemblies")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|v| {
                    let obj = v.as_object()?;
                    let aid = obj.get("assembly_id")?.as_str()?.to_string();
                    Some((aid, obj.clone()))
                })
                .collect()
        })
        .unwrap_or_default();

    let mut resolve_map: IndexMap<String, JsonMap<String, Value>> = catalogue_rows_ref()
        .iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r.clone()))
        })
        .collect();
    for (k, v) in &rows {
        resolve_map.insert(k.clone(), v.clone());
    }
    let assembly_id = resolver(&resolve_map);

    for &name in D2O_TOOL_LIMIT_LISTS {
        let Some(items_val) = tooling.get(name) else {
            continue;
        };
        if items_val.is_null() {
            continue;
        }
        let Some(items) = items_val.as_array() else {
            return Err(ScError::ValueError(format!(
                "tooling.{name} must be a list of objects."
            )));
        };
        if items.iter().any(|i| !i.is_object()) {
            return Err(ScError::ValueError(format!(
                "tooling.{name} must be a list of objects."
            )));
        }
        for item_val in items {
            let item = item_val.as_object().unwrap();
            let Some(aid) = assembly_id(item) else {
                continue;
            };
            let Some(row) = rows.get_mut(&aid) else {
                continue;
            };
            let role = row
                .get("role")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            if role == "bore" {
                let measured = item.get("measured").and_then(|v| v.as_object());
                for &field in D2O_BAR_FIELDS {
                    let mut val_opt = item.get(field).cloned().filter(|v| !v.is_null());
                    if val_opt.is_none() && field == "f_mm" {
                        if let Some(offset) = val_f64(measured.and_then(|m| m.get("x_offset_mm"))) {
                            if finite(&Value::from(offset)) && offset > 0.0 {
                                val_opt = Some(Value::from(offset / 2.0));
                            }
                        }
                    }
                    let Some(v) = val_opt else {
                        continue;
                    };
                    let num = val_f64(Some(&v)).ok_or_else(|| {
                        ScError::ValueError(format!(
                            "tooling.{name} {field} of {aid} must be a positive finite number."
                        ))
                    })?;
                    if !finite(&Value::from(num)) || num <= 0.0 {
                        return Err(ScError::ValueError(format!(
                            "tooling.{name} {field} of {aid} must be a positive finite number."
                        )));
                    }
                    row.insert(field.to_string(), Value::from(num));
                    let src_key = format!("{}_source", field.trim_end_matches("_mm"));
                    row.insert(src_key, Value::String("d2o_tooling".to_string()));
                }
                continue;
            }
            if GROOVE_ROLES.contains(&role.as_str()) {
                if let Some(nr) = item.get("nose_radius_mm").filter(|v| !v.is_null()) {
                    let num = val_f64(Some(nr)).ok_or_else(|| {
                        ScError::ValueError(format!(
                            "tooling.{name} nose_radius_mm of {aid} must be a positive finite number."
                        ))
                    })?;
                    if !finite(&Value::from(num)) || num <= 0.0 {
                        return Err(ScError::ValueError(format!(
                            "tooling.{name} nose_radius_mm of {aid} must be a positive finite number."
                        )));
                    }
                    row.insert("nose_radius_mm".to_string(), Value::from(num));
                    row.insert(
                        "nose_radius_source".to_string(),
                        Value::String("d2o_tooling".to_string()),
                    );
                    continue;
                }
            }
            if !D2O_LIMIT_ROLES.contains(&role.as_str()) {
                continue;
            }
            let shank_v = item.get("shank_diameter_mm").filter(|v| !v.is_null());
            let depth_v = item.get("max_depth_mm").filter(|v| !v.is_null());
            for v_opt in [shank_v, depth_v] {
                if let Some(v) = v_opt {
                    let num = val_f64(Some(v)).ok_or_else(|| {
                        ScError::ValueError(format!(
                            "tooling.{name} limits of {aid} must be positive finite numbers."
                        ))
                    })?;
                    if !finite(&Value::from(num)) || num <= 0.0 {
                        return Err(ScError::ValueError(format!(
                            "tooling.{name} limits of {aid} must be positive finite numbers."
                        )));
                    }
                }
            }
            if let Some(shank) = val_f64(shank_v) {
                if row.get("actual_shank_mm").is_none_or(|v| v.is_null()) {
                    row.insert("actual_shank_mm".to_string(), Value::from(shank));
                    row.insert(
                        "actual_shank_source".to_string(),
                        Value::String("d2o_tooling".to_string()),
                    );
                }
            }
            if let Some(depth) = val_f64(depth_v) {
                let known = val_f64(row.get("max_depth_mm"));
                if known.is_none_or(|k| depth < k) {
                    row.insert("max_depth_mm".to_string(), Value::from(depth));
                    row.insert(
                        "max_depth_source".to_string(),
                        Value::String("d2o_tooling".to_string()),
                    );
                }
            }
        }
    }

    _apply_d2o_thread_fields(machine, &tooling, &mut rows, &assembly_id)?;
    super::part_02::_apply_d2o_blade_radii(&mut rows, &tooling)?;

    if let Some(Value::Array(arr)) = machine.get_mut("assemblies") {
        for item in arr.iter_mut() {
            if let Some(obj) = item.as_object_mut() {
                if let Some(aid) = obj
                    .get("assembly_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                {
                    if let Some(updated) = rows.get(&aid) {
                        *obj = updated.clone();
                    }
                }
            }
        }
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_tip_direction_problems @ c9a92ac44b4c
pub fn _tip_direction_problems(
    items: &[JsonMap<String, Value>],
    rows: &IndexMap<String, JsonMap<String, Value>>,
    assembly_id: &dyn Fn(&JsonMap<String, Value>) -> Option<String>,
) -> Vec<JsonMap<String, Value>> {
    let mut problems = Vec::new();
    for item in items {
        if let Some(mut problem) =
            _tip_direction_mismatch(std::slice::from_ref(item), rows, assembly_id)
        {
            let aid = assembly_id(item)
                .map(Value::String)
                .or_else(|| item.get("assembly_id").cloned().filter(|v| !v.is_null()))
                .or_else(|| item.get("tool_key").cloned().filter(|v| !v.is_null()))
                .unwrap_or(Value::Null);
            problem.insert("assembly_id".to_string(), aid);
            problems.push(problem);
        }
    }
    problems
}

// py: lathe_cam/v1_engine.py::_tip_direction_mismatch @ 1be830304add
pub fn _tip_direction_mismatch(
    items: &[JsonMap<String, Value>],
    rows: &IndexMap<String, JsonMap<String, Value>>,
    assembly_id: &dyn Fn(&JsonMap<String, Value>) -> Option<String>,
) -> Option<JsonMap<String, Value>> {
    for item in items {
        let Some(value) = item.get("tip_direction") else {
            continue;
        };
        if value.is_null() {
            continue;
        }
        let aid = assembly_id(item);
        let tip_int = val_i64_strict(Some(value));
        if tip_int.is_none_or(|v| !(0..=9).contains(&v)) {
            let mut vals = JsonMap::new();
            vals.insert(
                "assembly_id".to_string(),
                aid.clone().map(Value::String).unwrap_or(Value::Null),
            );
            vals.insert(
                "station".to_string(),
                item.get("station").cloned().unwrap_or(Value::Null),
            );
            vals.insert("d2o_tip_direction".to_string(), value.clone());
            let label = aid
                .as_deref()
                .or_else(|| item.get("tool_key").and_then(|v| v.as_str()))
                .unwrap_or("None");
            let mut out = JsonMap::new();
            out.insert(
                "reason".to_string(),
                Value::String("tip_direction_invalid".to_string()),
            );
            out.insert("values".to_string(), Value::Object(vals));
            out.insert(
                "message".to_string(),
                Value::String(format!(
                    "The tooling tip_direction of {label} must be an integer from 0 to 9."
                )),
            );
            return Some(out);
        }
        let tip_val = tip_int.unwrap();
        let Some(aid_str) = aid else {
            continue;
        };
        let Some(row) = rows.get(&aid_str) else {
            continue;
        };
        let role = row.get("role").and_then(|v| v.as_str()).unwrap_or("");
        if let Some((fam0, fam1)) = tip_family(role) {
            if tip_val != fam0 && tip_val != fam1 {
                let mut vals = JsonMap::new();
                vals.insert("assembly_id".to_string(), Value::String(aid_str.clone()));
                vals.insert(
                    "station".to_string(),
                    item.get("station").cloned().unwrap_or(Value::Null),
                );
                vals.insert("d2o_tip_direction".to_string(), Value::from(tip_val));
                vals.insert("engine_tip_direction".to_string(), Value::from(fam0));
                vals.insert("mirror_tip_direction".to_string(), Value::from(fam1));
                let mut out = JsonMap::new();
                out.insert(
                    "reason".to_string(),
                    Value::String("tip_direction_mismatch".to_string()),
                );
                out.insert("values".to_string(), Value::Object(vals));
                out.insert(
                    "message".to_string(),
                    Value::String(format!(
                        "D2O tip direction {tip_val} of {aid_str} does not fit a {role} tool (tip {fam0} or {fam1}). The program moves the imaginary tip of the station tip direction (G40); correct the tool record in D2O."
                    )),
                );
                return Some(out);
            }
        }
    }
    None
}

// py: lathe_cam/v1_engine.py::_tool_tip @ dd9335783407
pub fn _tool_tip(row: &JsonMap<String, Value>) -> (Option<i64>, Option<&'static str>) {
    let (tip, basis) = tool_tip(row);
    (tip, basis)
}

fn _norm_alnum_upper(text: &str) -> String {
    text.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_uppercase())
        .collect()
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct PhysicalToolIdentity {
    tip_family: (i64, i64),
    holder_norm: String,
    insert_full_norm: String,
    insert_grade_norm: String,
    orientation_norm: String,
    nose_radius_um: i64,
    tip_dir: Option<i64>,
}

fn _unmounted_physical_identity(row: &JsonMap<String, Value>) -> Option<PhysicalToolIdentity> {
    let role = row.get("role").and_then(Value::as_str)?;
    let family = tip_family(role)?;
    let (holder_norm, _) = physical_key(row)?;
    let insert_raw = ["insert_iso", "insert_code"]
        .iter()
        .find_map(|k| row.get(*k).and_then(Value::as_str))
        .map(str::trim)
        .filter(|s| !s.is_empty())?;
    let insert_full_norm = _norm_alnum_upper(insert_raw);
    if insert_full_norm.is_empty() {
        return None;
    }
    let insert_grade_norm = row
        .get("insert_grade")
        .and_then(Value::as_str)
        .map(_norm_alnum_upper)
        .unwrap_or_default();
    let orientation_norm = row
        .get("orientation")
        .or_else(|| row.get("hand"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .unwrap_or_default();
    let nose_radius_um = val_f64(row.get("nose_radius_mm"))
        .map(|r| (r * 1000.0).round() as i64)
        .unwrap_or(0);
    let (tip_dir, _) = _tool_tip(row);
    Some(PhysicalToolIdentity {
        tip_family: family,
        holder_norm,
        insert_full_norm,
        insert_grade_norm,
        orientation_norm,
        nose_radius_um,
        tip_dir,
    })
}

// py: lathe_cam/v1_engine.py::_one_record_per_station_tool @ 434a7b048576
pub fn _one_record_per_station_tool(
    planned: &mut JsonMap<String, Value>,
    rows: &IndexMap<String, JsonMap<String, Value>>,
    stations: &IndexMap<String, JsonMap<String, Value>>,
    excluded: &BTreeSet<String>,
) -> IndexMap<String, String> {
    let mut by_key: IndexMap<(String, String), Vec<String>> = IndexMap::new();
    for aid in stations.keys() {
        if excluded.contains(aid) {
            continue;
        }
        if let Some(row) = rows.get(aid) {
            if let Some(key) = physical_key(row) {
                by_key.entry(key).or_default().push(aid.clone());
            }
        }
    }

    let mut merged: IndexMap<String, String> = IndexMap::new();
    if let Some(Value::Array(ops)) = planned.get_mut("operations") {
        for task_val in ops.iter_mut() {
            let Some(task) = task_val.as_object_mut() else {
                continue;
            };
            let Some(aid) = task
                .get("tool_id")
                .and_then(|v| v.as_str())
                .map(String::from)
            else {
                continue;
            };
            if stations.contains_key(&aid) {
                continue;
            }
            let Some(row) = rows.get(&aid) else {
                continue;
            };
            let Some(key) = physical_key(row) else {
                continue;
            };
            if let Some(targets) = by_key.get(&key) {
                if targets.len() == 1 {
                    let target = targets[0].clone();
                    merged.insert(aid, target.clone());
                    task.insert("tool_id".to_string(), Value::String(target));
                }
            }
        }
    }

    // Also consolidate unmounted/catalogue assemblies that represent the exact same physical
    // holder + insert + grade + orientation + nose radius (e.g. role-split `od_rough` and
    // `od_finish` catalogue rows for the same polished aluminum VBGT/SVUBR tool) onto a single
    // tool record so the turret allocator assigns one station instead of duplicating it.
    let mut unmounted_groups: IndexMap<PhysicalToolIdentity, Vec<String>> = IndexMap::new();
    if let Some(Value::Array(ops)) = planned.get("operations") {
        for task_val in ops {
            let Some(aid) = task_val
                .as_object()
                .and_then(|t| t.get("tool_id"))
                .and_then(Value::as_str)
            else {
                continue;
            };
            if stations.contains_key(aid) || excluded.contains(aid) || merged.contains_key(aid) {
                continue;
            }
            let Some(row) = rows.get(aid) else {
                continue;
            };
            if let Some(pk) = physical_key(row) {
                if by_key.get(&pk).is_some_and(|targets| targets.len() > 1) {
                    continue;
                }
            }
            let Some(ident) = _unmounted_physical_identity(row) else {
                continue;
            };
            let group = unmounted_groups.entry(ident).or_default();
            if !group.iter().any(|existing| existing == aid) {
                group.push(aid.to_string());
            }
        }
    }
    let mut unmounted_merged: IndexMap<String, String> = IndexMap::new();
    for (_ident, group) in unmounted_groups {
        if group.len() <= 1 {
            continue;
        }
        // Prefer stocked over unstocked, then larger maximum_doc (so roughing DOC limits remain
        // valid for all operations using the merged tool), then first appearance.
        let target = group
            .iter()
            .enumerate()
            .min_by(|(idx_a, aid_a), (idx_b, aid_b)| {
                let row_a = rows.get(aid_a.as_str());
                let row_b = rows.get(aid_b.as_str());
                let stocked_a = row_a
                    .and_then(|r| r.get("stocked"))
                    .and_then(Value::as_bool)
                    != Some(false);
                let stocked_b = row_b
                    .and_then(|r| r.get("stocked"))
                    .and_then(Value::as_bool)
                    != Some(false);
                let doc_a = row_a
                    .and_then(|r| val_f64(r.get("maximum_doc")))
                    .unwrap_or(0.0);
                let doc_b = row_b
                    .and_then(|r| val_f64(r.get("maximum_doc")))
                    .unwrap_or(0.0);
                (!stocked_a)
                    .cmp(&(!stocked_b))
                    .then_with(|| PyFloat(-doc_a).cmp(&PyFloat(-doc_b)))
                    .then_with(|| idx_a.cmp(idx_b))
            })
            .map(|(_, aid)| aid.clone())
            .unwrap();
        for aid in group {
            if aid != target {
                unmounted_merged.insert(aid.clone(), target.clone());
                merged.insert(aid, target.clone());
            }
        }
    }
    if !unmounted_merged.is_empty() {
        if let Some(Value::Array(ops)) = planned.get_mut("operations") {
            for task_val in ops.iter_mut() {
                if let Some(task) = task_val.as_object_mut() {
                    if let Some(aid) = task
                        .get("tool_id")
                        .and_then(|v| v.as_str())
                        .map(String::from)
                    {
                        if let Some(target) = unmounted_merged.get(&aid) {
                            task.insert("tool_id".to_string(), Value::String(target.clone()));
                        }
                    }
                }
            }
        }
    }

    if let Some(Value::Array(selected)) = planned.get_mut("selected_tools") {
        for sel_val in selected.iter_mut() {
            if let Some(sel) = sel_val.as_object_mut() {
                if let Some(aid) = sel
                    .get("assembly_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                {
                    if let Some(target) = merged.get(&aid) {
                        sel.insert("assembly_id".to_string(), Value::String(target.clone()));
                    }
                }
            }
        }
    }

    if let Some(Value::Array(specs)) = planned.get_mut("corner_specs") {
        for spec_val in specs.iter_mut() {
            if let Some(spec) = spec_val.as_object_mut() {
                if let Some(aid) = spec
                    .get("tool_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                {
                    if let Some(target) = merged.get(&aid) {
                        spec.insert("tool_id".to_string(), Value::String(target.clone()));
                    }
                }
            }
        }
    }

    if !merged.is_empty() {
        let mut m = JsonMap::new();
        for (k, v) in &merged {
            m.insert(k.clone(), Value::String(v.clone()));
        }
        planned.insert("merged_tool_records".to_string(), Value::Object(m));
    }
    merged
}

#[cfg(test)]
mod station_merge_tests {
    use super::*;
    use serde_json::json;

    fn make_od_row(
        role: &str,
        holder: &str,
        insert: &str,
        grade: &str,
        nose_r: f64,
        max_doc: f64,
        stocked: bool,
    ) -> JsonMap<String, Value> {
        json!({
            "role": role,
            "holder_sku": holder,
            "insert_code": insert,
            "insert_grade": grade,
            "orientation": "right_hand",
            "nose_radius_mm": nose_r,
            "maximum_doc": max_doc,
            "stocked": stocked,
        })
        .as_object()
        .unwrap()
        .clone()
    }

    #[test]
    fn merges_identical_unmounted_rough_and_finish_catalog_tools_onto_one_record() {
        let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        rows.insert(
            "od_profile_vbgt_polished_svubr".to_string(),
            make_od_row(
                "od_rough",
                "SVUBR-2525M-16",
                "VBGT160404-AR",
                "Korloy H01 uncoated polished",
                0.4,
                1.0,
                false,
            ),
        );
        rows.insert(
            "od_finish_vbgt_polished_svubr".to_string(),
            make_od_row(
                "od_finish",
                "SVUBR-2525M-16",
                "VBGT160404-AR",
                "Korloy H01 uncoated polished",
                0.4,
                0.5,
                false,
            ),
        );
        rows.insert(
            "od_finish_dcmt_r02".to_string(),
            make_od_row(
                "od_finish",
                "SDJCR-2525M-11",
                "DCMT11T302",
                "Carbide",
                0.2,
                0.5,
                false,
            ),
        );

        let mut planned = json!({
            "operations": [
                { "tool_id": "od_profile_vbgt_polished_svubr", "operation_kind": "od_rough" },
                { "tool_id": "od_finish_dcmt_r02", "operation_kind": "od_finish" },
                { "tool_id": "od_finish_vbgt_polished_svubr", "operation_kind": "od_finish" },
            ],
            "selected_tools": [
                { "assembly_id": "od_profile_vbgt_polished_svubr" },
                { "assembly_id": "od_finish_vbgt_polished_svubr" },
                { "assembly_id": "od_finish_dcmt_r02" },
            ],
            "corner_specs": [
                { "tool_id": "od_finish_vbgt_polished_svubr" },
                { "tool_id": "od_finish_dcmt_r02" },
            ]
        })
        .as_object()
        .unwrap()
        .clone();

        let stations: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        let excluded: BTreeSet<String> = BTreeSet::new();

        let merged = _one_record_per_station_tool(&mut planned, &rows, &stations, &excluded);
        assert_eq!(
            merged.get("od_finish_vbgt_polished_svubr").map(String::as_str),
            Some("od_profile_vbgt_polished_svubr"),
            "identical physical unmounted rough+finish pair should merge into rough record (larger DOC)"
        );
        assert!(
            !merged.contains_key("od_finish_dcmt_r02"),
            "distinct R0.2 holder/insert must stay separate"
        );

        let ops = planned["operations"].as_array().unwrap();
        assert_eq!(ops[0]["tool_id"], "od_profile_vbgt_polished_svubr");
        assert_eq!(ops[1]["tool_id"], "od_finish_dcmt_r02");
        assert_eq!(ops[2]["tool_id"], "od_profile_vbgt_polished_svubr");
    }

    #[test]
    fn preserves_distinct_insert_grades_and_explicit_separate_turret_stations() {
        let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        rows.insert(
            "cnmg_steel".to_string(),
            make_od_row("od_rough", "MCBNR-2525", "CNMG120408", "Steel", 0.8, 3.0, true),
        );
        rows.insert(
            "cnmg_stainless".to_string(),
            make_od_row("od_finish", "MCBNR-2525", "CNMG120408-MM", "GC1125", 0.8, 1.5, false),
        );
        rows.insert(
            "mounted_rough".to_string(),
            make_od_row("od_rough", "SVUBR-2525M-16", "VBGT160404-AR", "H01", 0.4, 1.0, true),
        );
        rows.insert(
            "mounted_finish".to_string(),
            make_od_row("od_finish", "SVUBR-2525M-16", "VBGT160404-AR", "H01", 0.4, 0.5, true),
        );

        let mut planned = json!({
            "operations": [
                { "tool_id": "cnmg_steel" },
                { "tool_id": "cnmg_stainless" },
                { "tool_id": "mounted_rough" },
                { "tool_id": "mounted_finish" },
            ],
            "selected_tools": [
                { "assembly_id": "cnmg_steel" },
                { "assembly_id": "cnmg_stainless" },
                { "assembly_id": "mounted_rough" },
                { "assembly_id": "mounted_finish" },
            ]
        })
        .as_object()
        .unwrap()
        .clone();

        let mut stations: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        stations.insert(
            "mounted_rough".to_string(),
            json!({ "station": 1 }).as_object().unwrap().clone(),
        );
        stations.insert(
            "mounted_finish".to_string(),
            json!({ "station": 2 }).as_object().unwrap().clone(),
        );
        let excluded: BTreeSet<String> = BTreeSet::new();

        let merged = _one_record_per_station_tool(&mut planned, &rows, &stations, &excluded);
        assert!(
            merged.is_empty(),
            "distinct insert codes/grades and explicitly mounted turret stations must never merge: {merged:?}"
        );
    }
}
