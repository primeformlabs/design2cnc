//! 1:1 Rust port of `backend/app/services/brep_feature_extractor.py` (903 lines, 36 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The OCCT calls use `d2cnc_cad::sc_occ` behind the feature `occt`. Without the feature the Python import of OCC
//! fails: the functions take their Python `except ImportError` path (no faces, an empty topology, no loops).
//!
//! Differences from Python:
//! * `_shape_key` uses `HashCode(2147483647)` (the first Python try; pythonocc 7.9 has no `HashCode` and uses the
//!   64-bit `hash(shape)`). The key only joins the two passes over the same edges. A 31-bit code can be the same for
//!   two edges, so the key adds the place of the edge among the edges of that code that are not `IsSame` (the
//!   `SHAPE_KEYS` list of one `extract`): two different edges never share a key.
//! * `_curve_parameters` gives `GCPnts_QuasiUniformDeflection` the whole curve range: the range is the
//!   `FirstParameter`..`LastParameter` of the same curve, so it is the Python `low`..`high`.
//! * `_planar_steps` takes the sides in their first order in the levels; Python iterates a `set` of str, whose order
//!   changes with the hash seed of each process.
//! * `_silhouette_profile`: the shared shapely helpers have no `unary_union(..., grid_size=1e-4)`; when the float union
//!   fails, the port gives no silhouette (Python tries the grid union first).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use crate::shared::shapely::{Cap, Geometry, Join};

#[cfg(feature = "solidcore")]
use d2cnc_cad::sc_occ as occ;

/// The OCCT types of the extractor (pythonocc objects in Python).
#[cfg(feature = "solidcore")]
mod occ_types {
    pub use d2cnc_cad::sc_occ::BRepAdaptor::{BRepAdaptor_Curve as CurveAdaptor, BRepAdaptor_Surface as SurfaceAdaptor};
    pub use d2cnc_cad::sc_occ::TopoDS::TopoDS_Shape as OccShape;
}

/// Without the `occt` feature no OCCT object exists: these types only keep the signatures.
#[cfg(not(feature = "solidcore"))]
mod occ_types {
    pub struct OccShape;
    pub struct SurfaceAdaptor;
    pub struct CurveAdaptor;
}

pub use occ_types::{CurveAdaptor, OccShape, SurfaceAdaptor};

/// v9: a pocket requires enclosing adjacent walls on its actual access face (#585).
/// v10: openings through the part are pockets or slots; their round walls are not grooves (#1493).
/// v11: an opening whose exit face is at coordinate 0 is through too (#1521).
/// v12: the outer profile is the outline of the whole part across Z when no one face covers it (#1536).
/// v13: sampled curve chords <= 0.005 mm (#1566).
/// v14: exclude floor holes/counterbores/sub-pockets from pocket islands (#2220, #2236).
/// v15: extract full cone analytic geometry (radii, included angle, material side, open side, axial range) for through-countersinks.
pub const BREP_FEATURE_EXTRACTOR_VERSION: &str = "brep-planar-feature-extractor-v15";
/// A curved loop edge is sampled so that no chord is farther than this from the curve (#1566): the outside profile is
/// cut from these points, and a chord inside a curve is a cut into the part (32 points on a Ø39.2 mm circle: 0.10 mm).
pub const CURVE_CHORD_MM: f64 = 0.005;
/// Two outline points nearer than this are one (the silhouette close leaves edges of 0.0002 mm that SubCAD refuses).
pub const OUTLINE_POINT_MM: f64 = 0.02;
pub const MIN_PLANAR_FEATURE_AREA_MM2: f64 = 4.0;
pub const MIN_GROOVE_SPAN_DEG: f64 = 120.0;
pub const MIN_STEP_DEPTH_MM: f64 = 0.5;

/// An OCCT error as the Python exception that pythonocc raises.
#[cfg(feature = "solidcore")]
fn occ_error(error: occ::OccError) -> ScError {
    ScError::RuntimeError(format!("{error:?}"))
}

fn fv(value: f64) -> Value {
    num_f(value)
}

/// `d[key]` of a dict.
fn key_of<'a>(v: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(v).and_then(|map| map.get(key)).ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

/// `x or {}` / `x or []`.
fn or_empty(v: &Value) -> &Value {
    if truthy(v) { v } else { &NONE }
}

/// `float(region.get("area") or 0.0)`.
fn area_of(region: &Value) -> ScResult<f64> {
    py_float(or(get(region, "area"), &json!(0.0)))
}

// py: backend/app/services/brep_feature_extractor.py::brep_extraction_capability @ 90da18f7298b
pub fn brep_extraction_capability() -> Value {
    #[cfg(feature = "solidcore")]
    {
        json!({"available": true, "provider": "pythonocc-core", "version": BREP_FEATURE_EXTRACTOR_VERSION})
    }
    #[cfg(not(feature = "solidcore"))]
    {
        json!({"available": false, "provider": "pythonocc-core", "version": BREP_FEATURE_EXTRACTOR_VERSION,
               "reason": "No module named 'OCC'"})
    }
}

// py: backend/app/services/brep_feature_extractor.py::_number @ 0e517b90004b
pub fn _number(value: &Value) -> Option<f64> {
    // py-suspect-ok
    if value.is_null() { None } else { py_float(value).ok() }
}

// py: backend/app/services/brep_feature_extractor.py::_axis_name @ 3ff5046eb0ed
/// ``tolerance``: Python default 0.75.
pub fn _axis_name(vector: &Value, tolerance: Option<f64>) -> ScResult<Option<String>> {
    let tolerance = tolerance.unwrap_or(0.75);
    let mut best: Option<(&str, f64)> = None;
    for key in ["x", "y", "z"] {
        let value = py_float(or(get(vector, key), &json!(0.0)))?.abs();
        if best.map_or(true, |(_, score)| value > score) {
            best = Some((key, value));
        }
    }
    let (name, score) = best.unwrap_or(("x", 0.0));
    Ok(if score >= tolerance { Some(name.to_string()) } else { None })
}

// py: backend/app/services/brep_feature_extractor.py::_axis_side @ 74154db2d7b2
pub fn _axis_side(vector: &Value) -> ScResult<String> {
    let axis = _axis_name(vector, None)?.unwrap_or_else(|| "z".to_string());
    let sign = if py_float(or(get(vector, &axis), &json!(0.0)))? >= 0.0 { "+" } else { "-" };
    Ok(format!("{sign}{}", axis.to_uppercase()))
}

// py: backend/app/services/brep_feature_extractor.py::_round_key @ 3c2d869a12f1
/// ``tolerance``: Python default 0.25.
pub fn _round_key(value: f64, tolerance: Option<f64>) -> ScResult<f64> {
    let tolerance = tolerance.unwrap_or(0.25);
    if tolerance <= 0.0 {
        return Ok(py_round(value, 3));
    }
    Ok(py_round(py_round0(value / tolerance)? as f64 * tolerance, 3))
}

/// One planar level: the plane faces of one side at one rounded coordinate.
#[derive(Clone, Debug)]
pub struct _PlanarLevel {
    pub side: String,
    pub axis: String,
    pub coordinate: f64,
    pub regions: Vec<Value>,
}

impl _PlanarLevel {
    // py: backend/app/services/brep_feature_extractor.py::_PlanarLevel.area @ d2bf9e2560fe
    pub fn area(&self) -> ScResult<f64> {
        let mut total = 0.0;
        for region in &self.regions {
            total += area_of(region)?;
        }
        Ok(total)
    }

    // py: backend/app/services/brep_feature_extractor.py::_PlanarLevel.largest @ 6d9f9a0fb216
    pub fn largest(&self) -> ScResult<Value> {
        let mut best: Option<(&Value, f64)> = None;
        for region in &self.regions {
            let area = area_of(region)?;
            if best.map_or(true, |(_, top)| area > top) {
                best = Some((region, area));
            }
        }
        best.map(|(region, _)| region.clone()).ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))
    }
}

/// Extract conservative planar machining features from an OCCT B-Rep.
///
/// This extractor does not try to be a complete CAM feature recognizer. It
/// creates a durable face/level model and high-confidence-enough simple
/// milling features that the operation planner can consume before falling back
/// to heuristics.
pub struct BrepFeatureExtractor;

#[cfg(feature = "solidcore")]
thread_local! {
    /// The edges of the running `extract`, by their 31-bit hash code (`_shape_key`).
    static SHAPE_KEYS: std::cell::RefCell<std::collections::HashMap<i32, Vec<OccShape>>> = Default::default();
}

/// Empties `SHAPE_KEYS` at the start and at the end of one `extract` (also on an error return).
#[cfg(feature = "solidcore")]
struct ShapeKeys;

#[cfg(feature = "solidcore")]
impl ShapeKeys {
    fn start() -> Self {
        SHAPE_KEYS.with(|keys| keys.borrow_mut().clear());
        ShapeKeys
    }
}

#[cfg(feature = "solidcore")]
impl Drop for ShapeKeys {
    fn drop(&mut self) {
        SHAPE_KEYS.with(|keys| keys.borrow_mut().clear());
    }
}

impl BrepFeatureExtractor {
    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor.extract @ cfee3e869d03
    pub fn extract(&self, shape: &OccShape, bbox: &Value) -> ScResult<Value> {
        #[cfg(feature = "solidcore")]
        let _keys = ShapeKeys::start();
        let mut faces = self._extract_faces(shape, bbox)?;
        let topology = self._extract_topology(shape, &mut faces)?;
        let planar_regions: Vec<Value> = faces.iter().filter(|face| py_eq(get(face, "type"), &json!("plane"))).cloned().collect();
        let levels = self._planar_levels(&planar_regions)?;
        let planar_steps = self._planar_steps(&levels);
        let raised_profiles = self._raised_profiles(&levels, bbox)?;
        let (pockets, slots) = self._pockets_and_slots(&levels, bbox, Some(&faces), Some(&topology))?;
        let profiles = self._profile_features_with_faces(&planar_regions, &faces, bbox)?;
        // The round walls of a pocket or a slot are cut with it: they are not grooves of their own (#1493).
        let mut walls: IndexSet<String> = IndexSet::new();
        for feature in pockets.iter().chain(slots.iter()) {
            for identifier in as_list(or_empty(get(or_empty(get(feature, "boundary_check")), "wall_face_ids"))) {
                walls.insert(py_str(identifier));
            }
        }
        let cylindrical_grooves = self._cylindrical_grooves(&faces, Some(&walls))?;
        let level_payloads: Vec<Value> = levels.iter().map(|level| self._level_payload(level)).collect::<ScResult<_>>()?;
        // D2O does not detect bends (#196): the Step Classifier gives every bend of a part.
        let adjacent_pair_count = get(&topology, "adjacent_pair_count");
        let adjacent_pair_count = if truthy(adjacent_pair_count) { py_int_of(adjacent_pair_count)? } else { 0 };
        Ok(json!({
            "version": BREP_FEATURE_EXTRACTOR_VERSION,
            "faces": faces,
            // Sheet unfolding needs the face graph, not merely a bend count.
            // Keep the B-Rep adjacency/edge IDs so downstream code can retain
            // source identity while transforming wires into a flat frame.
            "sheet_topology": topology,
            "planar_regions": planar_regions,
            "planar_levels": level_payloads,
            "planar_steps": planar_steps,
            "raised_profiles": raised_profiles,
            "pockets": pockets,
            "slots": slots,
            "profiles": profiles,
            "cylindrical_grooves": cylindrical_grooves,
            "coverage": {
                "face_count": faces.len() as i64,
                "planar_region_count": planar_regions.len() as i64,
                "planar_level_count": levels.len() as i64,
                "raised_profile_count": raised_profiles.len() as i64,
                "pocket_count": pockets.len() as i64,
                "slot_count": slots.len() as i64,
                "profile_count": profiles.len() as i64,
                "cylindrical_groove_count": cylindrical_grooves.len() as i64,
                "topology_edge_count": as_list(or_empty(get(&topology, "edges"))).len() as i64,
                "topology_adjacent_pair_count": adjacent_pair_count,
            },
        }))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._extract_faces @ 953170fdbd57
    pub fn _extract_faces(&self, shape: &OccShape, part_bbox: &Value) -> ScResult<Vec<Value>> {
        #[cfg(not(feature = "solidcore"))]
        {
            Ok(Vec::new())
        }
        #[cfg(feature = "solidcore")]
        {
            use occ::GeomAbs::GeomAbs_SurfaceType;
            use occ::TopAbs::TopAbs_ShapeEnum;
            let mut faces: Vec<Value> = Vec::new();
            let mut explorer = occ::TopExp::TopExp_Explorer::new(shape, TopAbs_ShapeEnum::TopAbs_FACE).map_err(occ_error)?;
            let mut face_index: i64 = 0;
            while explorer.More() {
                face_index += 1;
                let mut one = || -> ScResult<Option<Value>> {
                    let face = occ::TopoDS::topods::Face(&explorer.Current().map_err(occ_error)?).map_err(occ_error)?;
                    let adaptor = occ::BRepAdaptor::BRepAdaptor_Surface::new(&face).map_err(occ_error)?;
                    let surface_type = adaptor.GetType();
                    let bbox = self._face_bbox(&face)?;
                    let mut props = occ::GProp::GProp_GProps::new();
                    occ::BRepGProp::brepgprop::SurfaceProperties(&face, &mut props).map_err(occ_error)?;
                    let area = props.Mass();
                    if surface_type == GeomAbs_SurfaceType::GeomAbs_Plane {
                        let direction = adaptor.Plane().map_err(occ_error)?.Axis().Direction();
                        let normal = json!({"x": fv(direction.X()), "y": fv(direction.Y()), "z": fv(direction.Z())});
                        let axis = _axis_name(&normal, None)?.unwrap_or_else(|| "z".to_string());
                        let low = py_float(or(get(&bbox, &format!("{axis}_min")), &json!(0.0)))?;
                        let high = py_float(or(get(&bbox, &format!("{axis}_max")), &json!(0.0)))?;
                        let coordinate = (low + high) / 2.0;
                        let (length, width) = self._face_plane_dimensions(&axis, &bbox)?;
                        let loops = self._face_loops(&face, &axis, part_bbox, face_index)?;
                        let mut payload = json!({
                            "id": format!("F{face_index}"),
                            "type": "plane",
                            "normal": normal,
                            "axis": axis,
                            "side": _axis_side(&normal)?,
                            "coordinate": fv(py_round(coordinate, 3)),
                            "center": {"x": key_of(&bbox, "x_center")?.clone(), "y": key_of(&bbox, "y_center")?.clone(),
                                       "z": key_of(&bbox, "z_center")?.clone()},
                            "bbox": bbox,
                            "area": fv(py_round(area, 3)),
                            "length": fv(py_round(length, 3)),
                            "width": fv(py_round(width, 3)),
                            "confidence": "exact",
                        });
                        if let Some(outward) = Self::_outward_plane_normal(&face, &adaptor) {
                            let outward_side = if _axis_name(&outward, None)?.is_some() { json!(_axis_side(&outward)?) } else { Value::Null };
                            payload["outward_normal"] = outward;
                            payload["outward_side"] = outward_side;
                        }
                        if !loops.is_empty() {
                            payload["loops"] = Value::Array(loops);
                        }
                        Ok(Some(payload))
                    } else if surface_type == GeomAbs_SurfaceType::GeomAbs_Cylinder {
                        let cyl = adaptor.Cylinder().map_err(occ_error)?;
                        let direction = cyl.Axis().Direction();
                        let axis = json!({"x": fv(direction.X()), "y": fv(direction.Y()), "z": fv(direction.Z())});
                        let axis_name = _axis_name(&axis, None)?.unwrap_or_else(|| "x".to_string());
                        let u_span = self._surface_parameter_span(&adaptor, "u");
                        let angular_span = u_span.filter(|span| *span != 0.0).map(|span| py_min2(span.abs(), std::f64::consts::PI * 2.0));
                        let location = cyl.Location();
                        let origin = [location.X(), location.Y(), location.Z()];
                        let vector = [direction.X(), direction.Y(), direction.Z()];
                        let coordinate = ["x", "y", "z"].iter().position(|key| *key == axis_name).unwrap_or(0);
                        let (v_first, v_last) = (adaptor.FirstVParameter(), adaptor.LastVParameter());
                        let (v_lo, v_hi) = if v_first <= v_last { (v_first, v_last) } else { (v_last, v_first) };
                        let mut axial_range: Vec<f64> = [v_first, v_last]
                            .iter()
                            .map(|parameter| origin[coordinate] + vector[coordinate] * parameter)
                            .collect();
                        if axial_range[1] < axial_range[0] {
                            axial_range.swap(0, 1);
                        }
                        let dir_norm = (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt();
                        let max_dir_comp = if dir_norm > 1e-12 {
                            vector[0].abs().max(vector[1].abs()).max(vector[2].abs()) / dir_norm
                        } else {
                            0.0
                        };
                        let cyl_length = if max_dir_comp < crate::milling_setup_plan::CARDINAL_AXIS_DOT
                            && v_lo.is_finite()
                            && v_hi.is_finite()
                        {
                            (v_hi - v_lo).abs()
                        } else {
                            self._cylinder_length(&axis_name, &bbox)?
                        };
                        let centre = cyl.Location();
                        let radius = cyl.Radius();
                        let mut analytic = json!({
                            "radius_mm": fv(radius),
                            "axis_origin_mm": origin.iter().map(|v| fv(*v)).collect::<Vec<_>>(),
                            "axis_direction": vector.iter().map(|v| fv(*v)).collect::<Vec<_>>(),
                            "axial_range_mm": axial_range.iter().map(|v| fv(*v)).collect::<Vec<_>>(),
                        });
                        if v_lo.is_finite() && v_hi.is_finite() {
                            analytic["v_range_mm"] = json!([fv(v_lo), fv(v_hi)]);
                        }
                        Ok(Some(json!({
                            "id": format!("F{face_index}"),
                            "type": "cylinder",
                            "axis": axis,
                            "side": _axis_side(&axis)?,
                            "axis_name": axis_name,
                            "center": {"x": fv(centre.X()), "y": fv(centre.Y()), "z": fv(centre.Z())},
                            "diameter": fv(py_round(radius * 2.0, 3)),
                            "length": fv(py_round(cyl_length, 3)),
                            "angular_span_deg": match angular_span {
                                Some(span) => fv(py_round(span * (180.0 / std::f64::consts::PI), 3)),
                                None => Value::Null,
                            },
                            "partial_cylinder": angular_span.is_some_and(|span| span < std::f64::consts::PI * 1.85),
                            "material_side": Self::_cylinder_material_side(&face, &adaptor),
                            "analytic_geometry": analytic,
                            "bbox": bbox,
                            "area": fv(py_round(area, 3)),
                            "confidence": "exact",
                        })))
                    } else if surface_type == GeomAbs_SurfaceType::GeomAbs_Cone {
                        let cone = adaptor.Cone().map_err(occ_error)?;
                        let direction = cone.Axis().Direction();
                        let axis = json!({"x": fv(direction.X()), "y": fv(direction.Y()), "z": fv(direction.Z())});
                        let axis_name_opt = _axis_name(&axis, None)?;
                        let u_span = self._surface_parameter_span(&adaptor, "u");
                        let angular_span = u_span.filter(|span| *span != 0.0).map(|span| py_min2(span.abs(), std::f64::consts::PI * 2.0));
                        let centre = cone.Location();
                        let origin = [centre.X(), centre.Y(), centre.Z()];
                        let dir_raw = [direction.X(), direction.Y(), direction.Z()];
                        let dir_norm = (dir_raw[0] * dir_raw[0] + dir_raw[1] * dir_raw[1] + dir_raw[2] * dir_raw[2]).sqrt();
                        let vector = if dir_norm > 1e-12 {
                            [dir_raw[0] / dir_norm, dir_raw[1] / dir_norm, dir_raw[2] / dir_norm]
                        } else {
                            dir_raw
                        };
                        let u_mid = (adaptor.FirstUParameter() + adaptor.LastUParameter()) / 2.0;
                        let v_lo = adaptor.FirstVParameter();
                        let v_hi = adaptor.LastVParameter();
                        let mut analytic = JsonMap::new();
                        analytic.insert("axis_origin_mm".into(), json!(origin.iter().map(|v| fv(*v)).collect::<Vec<_>>()));
                        analytic.insert("axis_direction".into(), json!(vector.iter().map(|v| fv(*v)).collect::<Vec<_>>()));
                        let semi_angle_rad = cone.SemiAngle().abs();
                        if semi_angle_rad.is_finite() && semi_angle_rad > 0.0 {
                            let semi_deg = semi_angle_rad.to_degrees();
                            analytic.insert("semi_angle_deg".into(), fv(py_round(semi_deg, 3)));
                            analytic.insert("included_angle_deg".into(), fv(py_round(semi_deg * 2.0, 3)));
                        }
                        let mut open_side: Option<String> = None;
                        if u_mid.is_finite() && v_lo.is_finite() && v_hi.is_finite() {
                            if let (Ok(p0), Ok(p1)) = (adaptor.Value(u_mid, v_lo), adaptor.Value(u_mid, v_hi)) {
                                let measure_end = |p: &occ::gp::gp_Pnt| -> (f64, f64, [f64; 3]) {
                                    let d = [p.X() - origin[0], p.Y() - origin[1], p.Z() - origin[2]];
                                    let t = d[0] * vector[0] + d[1] * vector[1] + d[2] * vector[2];
                                    let rx = d[0] - t * vector[0];
                                    let ry = d[1] - t * vector[1];
                                    let rz = d[2] - t * vector[2];
                                    let r = (rx * rx + ry * ry + rz * rz).sqrt();
                                    (t, r, [p.X(), p.Y(), p.Z()])
                                };
                                let (t0, r0, c0) = measure_end(&p0);
                                let (t1, r1, c1) = measure_end(&p1);
                                let (t_lo, t_hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
                                if t_lo.is_finite() && t_hi.is_finite() {
                                    analytic.insert("v_range_mm".into(), json!([fv(py_round(t_lo, 4)), fv(py_round(t_hi, 4))]));
                                }
                                let (minor_r, major_r) = if r0 <= r1 { (r0, r1) } else { (r1, r0) };
                                analytic.insert("minor_diameter_mm".into(), fv(py_round(minor_r * 2.0, 4)));
                                analytic.insert("major_diameter_mm".into(), fv(py_round(major_r * 2.0, 4)));
                                let dt = (t1 - t0).abs();
                                if dt > 1e-6 && major_r > minor_r + 1e-6 {
                                    let open_sign = if r1 >= r0 {
                                        if t1 >= t0 { 1.0 } else { -1.0 }
                                    } else if t0 >= t1 {
                                        1.0
                                    } else {
                                        -1.0
                                    };
                                    let open_vec = [vector[0] * open_sign, vector[1] * open_sign, vector[2] * open_sign];
                                    analytic.insert("open_direction".into(), json!(open_vec.iter().map(|v| fv(*v)).collect::<Vec<_>>()));
                                    let open_dir_json = json!({"x": fv(open_vec[0]), "y": fv(open_vec[1]), "z": fv(open_vec[2])});
                                    if _axis_name(&open_dir_json, None)?.is_some() {
                                        open_side = Some(_axis_side(&open_dir_json)?);
                                    }
                                }
                                if let Some(ref ax_name) = axis_name_opt {
                                    let idx = ["x", "y", "z"].iter().position(|k| *k == ax_name.as_str()).unwrap_or(0);
                                    let (a_lo, a_hi) = if c0[idx] <= c1[idx] { (c0[idx], c1[idx]) } else { (c1[idx], c0[idx]) };
                                    analytic.insert("axial_range_mm".into(), json!([fv(py_round(a_lo, 4)), fv(py_round(a_hi, 4))]));
                                }
                            }
                        }
                        let mut payload = json!({
                            "id": format!("F{face_index}"),
                            "type": "cone",
                            "axis": axis,
                            "side": _axis_side(&axis)?,
                            "center": {"x": fv(centre.X()), "y": fv(centre.Y()), "z": fv(centre.Z())},
                            "angular_span_deg": match angular_span {
                                Some(span) => fv(py_round(span * (180.0 / std::f64::consts::PI), 3)),
                                None => Value::Null,
                            },
                            "material_side": Self::_cone_material_side(&face, &adaptor),
                            "analytic_geometry": Value::Object(analytic),
                            "bbox": bbox,
                            "area": fv(py_round(area, 3)),
                            "confidence": "exact",
                        });
                        if let Some(ax_name) = axis_name_opt {
                            payload["axis_name"] = json!(ax_name);
                        }
                        if let Some(side) = open_side {
                            payload["open_side"] = json!(side);
                        }
                        Ok(Some(payload))
                    } else {
                        Ok(Some(json!({
                            "id": format!("F{face_index}"),
                            "type": "freeform",
                            "bbox": bbox,
                            "area": fv(py_round(area, 3)),
                            "confidence": "exact",
                        })))
                    }
                };
                // A face whose reading fails is left out (Python `except Exception: pass`).
                if let Ok(Some(payload)) = one() {
                    faces.push(payload);
                }
                explorer.Next();
            }
            Ok(faces)
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._outward_plane_normal @ 1b9444a5f525
    /// The plane normal that points out of the material: the surface normal, reversed for a
    /// reversed face. ``side`` is the plane axis only and does not tell where the material is.
    pub fn _outward_plane_normal(face: &OccShape, adaptor: &SurfaceAdaptor) -> Option<Value> {
        #[cfg(not(feature = "solidcore"))]
        {
            None
        }
        #[cfg(feature = "solidcore")]
        {
            use occ::gp::{gp_Pnt, gp_Vec};
            use occ::TopAbs::TopAbs_Orientation;
            let orientation = face.Orientation();
            if !matches!(orientation, TopAbs_Orientation::TopAbs_FORWARD | TopAbs_Orientation::TopAbs_REVERSED) {
                return None;
            }
            let u = (adaptor.FirstUParameter() + adaptor.LastUParameter()) / 2.0;
            let v = (adaptor.FirstVParameter() + adaptor.LastVParameter()) / 2.0;
            if !u.is_finite() || !v.is_finite() {
                return None;
            }
            let (mut point, mut du, mut dv) = (gp_Pnt::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0));
            adaptor.D1(u, v, &mut point, &mut du, &mut dv).ok()?;
            let mut normal = du.Crossed(&dv);
            if orientation == TopAbs_Orientation::TopAbs_REVERSED {
                // gp_Vec.Reverse() negates each coordinate.
                normal = gp_Vec::new(-normal.X(), -normal.Y(), -normal.Z());
            }
            let size = normal.Magnitude();
            if size <= 1e-12 {
                return None;
            }
            Some(json!({"x": fv(py_round(normal.X() / size, 6)), "y": fv(py_round(normal.Y() / size, 6)),
                        "z": fv(py_round(normal.Z() / size, 6))}))
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._cylinder_material_side @ f5220135af9b
    /// Use the oriented face normal to distinguish an outside wall from a bore.
    pub fn _cylinder_material_side(face: &OccShape, adaptor: &SurfaceAdaptor) -> String {
        #[cfg(not(feature = "solidcore"))]
        {
            "unverified".to_string()
        }
        #[cfg(feature = "solidcore")]
        {
            use occ::gp::{gp_Pnt, gp_Vec};
            use occ::TopAbs::TopAbs_Orientation;
            let side = || -> Option<String> {
                let orientation = face.Orientation();
                if !matches!(orientation, TopAbs_Orientation::TopAbs_FORWARD | TopAbs_Orientation::TopAbs_REVERSED) {
                    return Some("unverified".into());
                }
                let u = (adaptor.FirstUParameter() + adaptor.LastUParameter()) / 2.0;
                let v = (adaptor.FirstVParameter() + adaptor.LastVParameter()) / 2.0;
                if !u.is_finite() || !v.is_finite() {
                    return Some("unverified".into());
                }
                let (mut point, mut du, mut dv) = (gp_Pnt::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0));
                adaptor.D1(u, v, &mut point, &mut du, &mut dv).ok()?;
                let mut normal = du.Crossed(&dv);
                if orientation == TopAbs_Orientation::TopAbs_REVERSED {
                    normal = gp_Vec::new(-normal.X(), -normal.Y(), -normal.Z());
                }
                let cylinder = adaptor.Cylinder().ok()?;
                let direction = cylinder.Axis().Direction();
                let axis = gp_Vec::new(direction.X(), direction.Y(), direction.Z());
                let mut radial = gp_Vec::from_pnts(&cylinder.Location(), &point);
                // radial.Subtract(axis.Multiplied(radial.Dot(axis))): gp_Vec.Multiplied scales each coordinate.
                let scale = radial.Dot(&axis);
                radial = radial.Subtracted(&gp_Vec::new(axis.X() * scale, axis.Y() * scale, axis.Z() * scale));
                let denominator = normal.Magnitude() * radial.Magnitude();
                if denominator <= 1e-12 {
                    return Some("unverified".into());
                }
                let alignment = normal.Dot(&radial) / denominator;
                if alignment.abs() < 0.9 {
                    return Some("unverified".into());
                }
                Some(if alignment > 0.0 { "external" } else { "internal" }.into())
            };
            side().unwrap_or_else(|| "unverified".into())
        }
    }

    /// Use the oriented face normal to distinguish an outside tapered wall from an internal countersink/bore cone.
    pub fn _cone_material_side(face: &OccShape, adaptor: &SurfaceAdaptor) -> String {
        #[cfg(not(feature = "solidcore"))]
        {
            "unverified".to_string()
        }
        #[cfg(feature = "solidcore")]
        {
            use occ::gp::{gp_Pnt, gp_Vec};
            use occ::TopAbs::TopAbs_Orientation;
            let side = || -> Option<String> {
                let orientation = face.Orientation();
                if !matches!(orientation, TopAbs_Orientation::TopAbs_FORWARD | TopAbs_Orientation::TopAbs_REVERSED) {
                    return Some("unverified".into());
                }
                let u = (adaptor.FirstUParameter() + adaptor.LastUParameter()) / 2.0;
                let v = (adaptor.FirstVParameter() + adaptor.LastVParameter()) / 2.0;
                if !u.is_finite() || !v.is_finite() {
                    return Some("unverified".into());
                }
                let (mut point, mut du, mut dv) = (gp_Pnt::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0));
                adaptor.D1(u, v, &mut point, &mut du, &mut dv).ok()?;
                let mut normal = du.Crossed(&dv);
                if orientation == TopAbs_Orientation::TopAbs_REVERSED {
                    normal = gp_Vec::new(-normal.X(), -normal.Y(), -normal.Z());
                }
                let cone = adaptor.Cone().ok()?;
                let direction = cone.Axis().Direction();
                let axis = gp_Vec::new(direction.X(), direction.Y(), direction.Z());
                let mut radial = gp_Vec::from_pnts(&cone.Location(), &point);
                let scale = radial.Dot(&axis);
                radial = radial.Subtracted(&gp_Vec::new(axis.X() * scale, axis.Y() * scale, axis.Z() * scale));
                // Project outward normal perpendicular to the cone axis to isolate radial orientation.
                let n_axial = normal.Dot(&axis);
                let n_radial = normal.Subtracted(&gp_Vec::new(axis.X() * n_axial, axis.Y() * n_axial, axis.Z() * n_axial));
                let denominator = n_radial.Magnitude() * radial.Magnitude();
                if denominator <= 1e-12 {
                    return Some("unverified".into());
                }
                let alignment = n_radial.Dot(&radial) / denominator;
                if alignment.abs() < 0.85 {
                    return Some("unverified".into());
                }
                Some(if alignment > 0.0 { "external" } else { "internal" }.into())
            };
            side().unwrap_or_else(|| "unverified".into())
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._extract_topology @ 40d8b4c1c7d4
    pub fn _extract_topology(&self, shape: &OccShape, faces: &mut Vec<Value>) -> ScResult<Value> {
        #[cfg(not(feature = "solidcore"))]
        {
            Ok(json!({"edges": [], "face_edges": {}, "edge_faces": {}, "adjacent_faces": {}, "adjacent_pair_count": 0}))
        }
        #[cfg(feature = "solidcore")]
        {
            use occ::TopAbs::TopAbs_ShapeEnum;
            let face_ids: Vec<String> = faces
                .iter()
                .enumerate()
                .map(|(index, face)| {
                    let id = get(face, "id");
                    if truthy(id) { py_str(id) } else { format!("F{}", index + 1) }
                })
                .collect();
            let mut face_edges: IndexMap<String, Vec<String>> = IndexMap::new();
            let mut edge_records: IndexMap<String, Value> = IndexMap::new();
            let mut edge_key_to_id: IndexMap<String, String> = IndexMap::new();
            let mut edge_index: i64 = 0;

            let mut face_exp = occ::TopExp::TopExp_Explorer::new(shape, TopAbs_ShapeEnum::TopAbs_FACE).map_err(occ_error)?;
            let mut face_index: usize = 0;
            while face_exp.More() {
                face_index += 1;
                let face_id = if face_index <= face_ids.len() { face_ids[face_index - 1].clone() } else { format!("F{face_index}") };
                face_edges.entry(face_id.clone()).or_default();
                let current = face_exp.Current().map_err(occ_error)?;
                let mut edge_exp = occ::TopExp::TopExp_Explorer::new(&current, TopAbs_ShapeEnum::TopAbs_EDGE).map_err(occ_error)?;
                while edge_exp.More() {
                    let edge = edge_exp.Current().map_err(occ_error)?;
                    let edge_key = self._shape_key(&edge);
                    if !edge_key_to_id.contains_key(&edge_key) {
                        edge_index += 1;
                        let edge_id = format!("E{edge_index}");
                        edge_key_to_id.insert(edge_key.clone(), edge_id.clone());
                        edge_records.insert(edge_id.clone(), self._edge_payload(&edge, &edge_id));
                    }
                    let edge_id = edge_key_to_id[&edge_key].clone();
                    face_edges.get_mut(&face_id).map(|list| list.push(edge_id.clone()));
                    let record = edge_records.get_mut(&edge_id).and_then(Value::as_object_mut);
                    if let Some(record) = record {
                        let list = record.entry("face_ids").or_insert_with(|| json!([]));
                        if let Value::Array(items) = list {
                            if !items.iter().any(|item| item.as_str() == Some(face_id.as_str())) {
                                items.push(Value::String(face_id.clone()));
                            }
                        }
                    }
                    edge_exp.Next();
                }
                face_exp.Next();
            }

            let mut adjacent_faces: IndexMap<String, IndexMap<String, Value>> = IndexMap::new();
            let mut adjacent_pair_count: i64 = 0;
            for edge in edge_records.values() {
                let shared_face_ids: Vec<String> = as_list(or_empty(get(edge, "face_ids"))).iter().map(py_str).collect();
                if shared_face_ids.len() < 2 {
                    continue;
                }
                for (left_index, left) in shared_face_ids.iter().enumerate() {
                    for right in &shared_face_ids[left_index + 1..] {
                        adjacent_pair_count += 1;
                        self._add_face_adjacency(&mut adjacent_faces, left, right, edge)?;
                        self._add_face_adjacency(&mut adjacent_faces, right, left, edge)?;
                    }
                }
            }

            // Native hashes only join the two extraction passes. Persist stable edge IDs instead.
            for face in faces.iter_mut() {
                let Some(loops) = face.get_mut("loops").and_then(Value::as_array_mut) else { continue };
                for loop_ in loops.iter_mut() {
                    let Some(map) = loop_.as_object_mut() else { continue };
                    let keys: Vec<String> = map
                        .shift_remove("_edge_keys")
                        .map(|keys| as_list(&keys).iter().map(py_str).collect())
                        .unwrap_or_default();
                    let edge_ids: Vec<Value> =
                        keys.iter().filter_map(|key| edge_key_to_id.get(key)).map(|id| Value::String(id.clone())).collect();
                    map.insert("edge_ids".into(), Value::Array(edge_ids));
                    if let Some(Value::Array(segments)) = map.get_mut("segments") {
                        for (segment, key) in segments.iter_mut().zip(keys.iter()) {
                            let id = edge_key_to_id.get(key).map(|id| Value::String(id.clone())).unwrap_or(Value::Null);
                            segment["edge_id"] = id;
                        }
                    }
                }
            }

            let mut edge_faces = JsonMap::new();
            for (edge_id, edge) in &edge_records {
                edge_faces.insert(edge_id.clone(), or(get(edge, "face_ids"), &json!([])).clone());
            }
            let mut adjacent = JsonMap::new();
            for (face_id, entries) in adjacent_faces {
                let mut keyed: Vec<(PyFloat, Value)> = Vec::new();
                for entry in entries.into_values() {
                    keyed.push((PyFloat(py_float(or(get(&entry, "shared_length_mm"), &json!(0.0)))?), entry));
                }
                let sorted: Vec<Value> = py_sorted_by_key(keyed, |item| item.0, true).into_iter().map(|item| item.1).collect();
                adjacent.insert(face_id, Value::Array(sorted));
            }
            let mut face_edges_value = JsonMap::new();
            for (face_id, list) in face_edges {
                face_edges_value.insert(face_id, json!(list));
            }
            Ok(json!({
                "edges": edge_records.into_values().collect::<Vec<Value>>(),
                "face_edges": Value::Object(face_edges_value),
                "edge_faces": Value::Object(edge_faces),
                "adjacent_faces": Value::Object(adjacent),
                "adjacent_pair_count": adjacent_pair_count,
            }))
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._shape_key @ 964da63c7f69
    pub fn _shape_key(&self, shape: &OccShape) -> String {
        // py-suspect-ok
        #[cfg(feature = "solidcore")]
        {
            let code = shape.HashCode(2_147_483_647);
            SHAPE_KEYS.with(|keys| {
                let mut keys = keys.borrow_mut();
                let same = keys.entry(code).or_default();
                let place = match same.iter().position(|seen| seen.IsSame(shape)) {
                    Some(place) => place,
                    None => {
                        same.push(shape.clone());
                        same.len() - 1
                    }
                };
                if place == 0 { format!("hash:{code}") } else { format!("hash:{code}:{place}") }
            })
        }
        #[cfg(not(feature = "solidcore"))]
        {
            String::from("id:0")
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._edge_payload @ 990d21ac6713
    /// Python also takes the pythonocc classes (`BRepAdaptor_Curve`, `GProp_GProps`, `brepgprop_LinearProperties`);
    /// the port calls them directly.
    pub fn _edge_payload(&self, edge: &OccShape, edge_id: &str) -> Value {
        let mut length = 0.0_f64;
        let mut curve_type = String::from("unknown");
        #[cfg(feature = "solidcore")]
        {
            use occ::GeomAbs::GeomAbs_CurveType;
            let mut props = occ::GProp::GProp_GProps::new();
            length = match occ::BRepGProp::brepgprop::LinearProperties(edge, &mut props) {
                Ok(()) => props.Mass(),
                Err(_) => 0.0,
            };
            curve_type = match occ::BRepAdaptor::BRepAdaptor_Curve::new(edge) {
                Ok(curve) => {
                    // OCCT exposes GeomAbs curve types as numeric enums (for example
                    // ``0`` for a line).  Do not persist the raw enum: downstream
                    // sheet-outline code needs a stable semantic distinction.
                    let curve_kind = curve.GetType();
                    if curve_kind == GeomAbs_CurveType::GeomAbs_Line {
                        "line".into()
                    } else if curve_kind == GeomAbs_CurveType::GeomAbs_Circle {
                        "circle".into()
                    } else {
                        format!("occt_curve_{}", curve_kind as i32)
                    }
                }
                Err(_) => "unknown".into(),
            };
        }
        json!({
            "id": edge_id,
            "type": curve_type,
            "length": fv(py_round(py_max2(length, 0.0), 3)),
            "face_ids": [],
        })
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._add_face_adjacency @ 5ba96981365b
    pub fn _add_face_adjacency(&self, adjacent_faces: &mut IndexMap<String, IndexMap<String, Value>>, source: &str, target: &str,
                               edge: &Value) -> ScResult<()> {
        let source_entries = adjacent_faces.entry(source.to_string()).or_default();
        let entry = source_entries
            .entry(target.to_string())
            .or_insert_with(|| json!({"face_id": target, "edge_ids": [], "shared_length_mm": 0.0}));
        let edge_id = py_str(or(get(edge, "id"), &json!("")));
        if !edge_id.is_empty() {
            if let Some(Value::Array(ids)) = entry.get_mut("edge_ids") {
                if !ids.iter().any(|item| item.as_str() == Some(edge_id.as_str())) {
                    ids.push(Value::String(edge_id));
                }
            }
        }
        let shared = py_float(or(get(entry, "shared_length_mm"), &json!(0.0)))?;
        entry["shared_length_mm"] = fv(py_round(shared + _number(get(edge, "length")).filter(|v| *v != 0.0).unwrap_or(0.0), 3));
        Ok(())
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._surface_parameter_span @ ff60b8e74325
    pub fn _surface_parameter_span(&self, adaptor: &SurfaceAdaptor, parameter: &str) -> Option<f64> {
        #[cfg(feature = "solidcore")]
        {
            if parameter == "u" {
                return Some(adaptor.LastUParameter() - adaptor.FirstUParameter());
            }
            Some(adaptor.LastVParameter() - adaptor.FirstVParameter())
        }
        #[cfg(not(feature = "solidcore"))]
        {
            None
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._cylinder_length @ 2c8bafeb4c7f
    pub fn _cylinder_length(&self, axis_name: &str, bbox: &Value) -> ScResult<f64> {
        let key = match axis_name {
            "x" => "length",
            "y" => "width",
            _ => "height",
        };
        py_float(or(get(bbox, key), &json!(0.0)))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._face_loops @ 8416f846f0dc
    pub fn _face_loops(&self, face: &OccShape, axis: &str, part_bbox: &Value, face_index: i64) -> ScResult<Vec<Value>> {
        #[cfg(not(feature = "solidcore"))]
        {
            Ok(Vec::new())
        }
        #[cfg(feature = "solidcore")]
        {
            use occ::GeomAbs::GeomAbs_CurveType;
            use occ::TopAbs::{TopAbs_Orientation, TopAbs_ShapeEnum};
            let mut loops: Vec<Value> = Vec::new();
            let mut wire_exp = occ::TopExp::TopExp_Explorer::new(face, TopAbs_ShapeEnum::TopAbs_WIRE).map_err(occ_error)?;
            let mut wire_index: i64 = 0;
            while wire_exp.More() {
                wire_index += 1;
                let mut points: Vec<(f64, f64)> = Vec::new();
                let mut points_3d: Vec<(f64, f64, f64)> = Vec::new();
                let mut segments: Vec<Value> = Vec::new();
                let mut edge_keys: Vec<String> = Vec::new();
                let mut walk = |points: &mut Vec<(f64, f64)>, points_3d: &mut Vec<(f64, f64, f64)>, segments: &mut Vec<Value>,
                                edge_keys: &mut Vec<String>|
                 -> ScResult<()> {
                    let wire = occ::TopoDS::topods::Wire(&wire_exp.Current().map_err(occ_error)?).map_err(occ_error)?;
                    let mut edge_exp = occ::BRepTools::BRepTools_WireExplorer::new(&wire, None).map_err(occ_error)?;
                    while edge_exp.More() {
                        let edge = edge_exp.Current().map_err(occ_error)?;
                        let curve = occ::BRepAdaptor::BRepAdaptor_Curve::new(&edge).map_err(occ_error)?;
                        let (mut first, mut last) = (curve.FirstParameter(), curve.LastParameter());
                        if edge.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
                            std::mem::swap(&mut first, &mut last);
                        }
                        let curve_kind = curve.GetType();
                        let is_line = curve_kind == GeomAbs_CurveType::GeomAbs_Line;
                        let curve_type = if is_line {
                            "line".to_string()
                        } else if curve_kind == GeomAbs_CurveType::GeomAbs_Circle {
                            "circle".to_string()
                        } else {
                            format!("occt_curve_{}", curve_kind as i32)
                        };
                        // Preserve rounded STEP edges as a polyline within CURVE_CHORD_MM of the curve.
                        let parameters = if is_line { vec![first, last] } else { Self::_curve_parameters(&curve, first, last) };
                        let mut segment_points_2d: Vec<Value> = Vec::new();
                        let mut segment_points_3d: Vec<Value> = Vec::new();
                        for t in parameters {
                            let point = curve.Value(t).map_err(occ_error)?;
                            let (x, y, z) = (point.X(), point.Y(), point.Z());
                            let projected = self._project_point([x, y, z], axis, part_bbox);
                            // Each segment retains both endpoints, including the
                            // endpoint shared with the preceding segment.
                            segment_points_2d.push(json!([fv(py_round(projected.0, 4)), fv(py_round(projected.1, 4))]));
                            segment_points_3d.push(json!([fv(py_round(x, 4)), fv(py_round(y, 4)), fv(py_round(z, 4))]));
                            if points.is_empty() || self._point_distance(points[points.len() - 1], projected) > 0.01 {
                                points.push(projected);
                                points_3d.push((x, y, z));
                            }
                        }
                        if segment_points_2d.len() >= 2 {
                            edge_keys.push(self._shape_key(&edge));
                            segments.push(json!({
                                "type": if is_line { "line" } else { "curve_tessellated" },
                                "source_curve_type": curve_type,
                                "points": segment_points_2d,
                                "points_3d": segment_points_3d,
                                "tolerance_mm": if is_line { 0.0 } else { CURVE_CHORD_MM },
                            }));
                        }
                        edge_exp.Next();
                    }
                    Ok(())
                };
                if walk(&mut points, &mut points_3d, &mut segments, &mut edge_keys).is_err() {
                    points.clear();
                    points_3d.clear();
                    segments.clear();
                    edge_keys.clear();
                }

                let clean_points = self._clean_loop_points(&points);
                if clean_points.len() >= 3 {
                    let area = self._polygon_area(&clean_points);
                    let xs: Vec<f64> = clean_points.iter().map(|point| point.0).collect();
                    let ys: Vec<f64> = clean_points.iter().map(|point| point.1).collect();
                    let low = |values: &[f64]| values[1..].iter().fold(values[0], |a, b| py_min2(a, *b));
                    let high = |values: &[f64]| values[1..].iter().fold(values[0], |a, b| py_max2(a, *b));
                    let exact = segments.iter().all(|segment| py_eq(&segment["type"], &json!("line")));
                    loops.push(json!({
                        "id": format!("F{face_index}-W{wire_index}"),
                        "type": "profile_loop",
                        "points": clean_points.iter().map(|(x, y)| json!([fv(py_round(*x, 4)), fv(py_round(*y, 4))])).collect::<Vec<_>>(),
                        "points_3d": points_3d.iter()
                            .map(|(x, y, z)| json!([fv(py_round(*x, 4)), fv(py_round(*y, 4)), fv(py_round(*z, 4))]))
                            .collect::<Vec<_>>(),
                        "segments": segments,
                        "_edge_keys": edge_keys,
                        "area": fv(py_round(area.abs(), 3)),
                        "signed_area": fv(py_round(area, 3)),
                        "bbox": {
                            "x_min": fv(py_round(low(&xs), 3)),
                            "x_max": fv(py_round(high(&xs), 3)),
                            "y_min": fv(py_round(low(&ys), 3)),
                            "y_max": fv(py_round(high(&ys), 3)),
                            "length": fv(py_round(high(&xs) - low(&xs), 3)),
                            "width": fv(py_round(high(&ys) - low(&ys), 3)),
                        },
                        "confidence": if exact { "exact" } else { "inferred" },
                    }));
                }
                wire_exp.Next();
            }
            let mut keyed: Vec<(PyFloat, Value)> = Vec::new();
            for entry in loops {
                keyed.push((PyFloat(area_of(&entry)?), entry));
            }
            Ok(py_sorted_by_key(keyed, |item| item.0, true).into_iter().map(|item| item.1).collect())
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._project_point @ 13848bb71dbb
    /// ``point``: the X, Y and Z of the OCCT point.
    pub fn _project_point(&self, point: [f64; 3], axis: &str, part_bbox: &Value) -> (f64, f64) {
        let [x, y, z] = point;
        let centre = |key: &str| {
            (_number(get(part_bbox, &format!("{key}_min"))).unwrap_or(0.0) + _number(get(part_bbox, &format!("{key}_max"))).unwrap_or(0.0))
                / 2.0
        };
        let (x_center, y_center, z_center) = (centre("x"), centre("y"), centre("z"));
        if axis == "x" {
            return (y - y_center, z - z_center);
        }
        if axis == "y" {
            return (x - x_center, z - z_center);
        }
        (x - x_center, y - y_center)
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._point_distance @ ed15039e6444
    pub fn _point_distance(&self, first: (f64, f64), second: (f64, f64)) -> f64 {
        // py-suspect-ok
        ((first.0 - second.0).powf(2.0) + (first.1 - second.1).powf(2.0)).powf(0.5)
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._curve_parameters @ ebbdf1a660bc
    /// The parameters of a curved edge from ``first`` to ``last`` with no chord farther than CURVE_CHORD_MM from the
    /// curve (OCCT deflection sampling); 32 even steps when the sampler fails.
    pub fn _curve_parameters(curve: &CurveAdaptor, first: f64, last: f64) -> Vec<f64> {
        let (low, high) = (py_min2(first, last), py_max2(first, last));
        #[cfg(feature = "solidcore")]
        {
            // The range of the curve is `low`..`high`: `first` and `last` are its own parameters (see the module note).
            if let Ok(sampler) = occ::GCPnts::GCPnts_QuasiUniformDeflection::new(curve, CURVE_CHORD_MM) {
                if sampler.IsDone() && sampler.NbPoints() >= 2 {
                    let mut values: Vec<f64> = (1..=sampler.NbPoints()).map(|index| sampler.Parameter(index)).collect();
                    if first > last {
                        values.reverse();
                    }
                    return values;
                }
            }
        }
        (0..32).map(|index| first + (last - first) * index as f64 / 31.0).collect()
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._clean_loop_points @ bc056ad8d50a
    pub fn _clean_loop_points(&self, points: &[(f64, f64)]) -> Vec<(f64, f64)> {
        let mut cleaned: Vec<(f64, f64)> = Vec::new();
        for point in points {
            if cleaned.is_empty() || self._point_distance(cleaned[cleaned.len() - 1], *point) > 0.05 {
                cleaned.push(*point);
            }
        }
        if cleaned.len() >= 2 && self._point_distance(cleaned[0], cleaned[cleaned.len() - 1]) <= 0.05 {
            cleaned.pop();
        }
        cleaned
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._polygon_area @ 13c6874f94aa
    pub fn _polygon_area(&self, points: &[(f64, f64)]) -> f64 {
        let mut area = 0.0;
        for (index, point) in points.iter().enumerate() {
            let next_point = points[(index + 1) % points.len()];
            area += point.0 * next_point.1 - next_point.0 * point.1;
        }
        area / 2.0
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._face_bbox @ a8c122b840ff
    pub fn _face_bbox(&self, face: &OccShape) -> ScResult<Value> {
        #[cfg(not(feature = "solidcore"))]
        {
            Err(ScError::RuntimeError("needs the occt feature".into()))
        }
        #[cfg(feature = "solidcore")]
        {
            let mut bbox = occ::Bnd::Bnd_Box::new();
            occ::BRepBndLib::brepbndlib::Add(face, &mut bbox).map_err(occ_error)?;
            let (x_min, y_min, z_min, x_max, y_max, z_max) = bbox.Get().map_err(occ_error)?;
            let r = |value: f64| fv(py_round(value, 3));
            Ok(json!({
                "x_min": r(x_min),
                "x_max": r(x_max),
                "y_min": r(y_min),
                "y_max": r(y_max),
                "z_min": r(z_min),
                "z_max": r(z_max),
                "length": r(py_max2(x_max - x_min, 0.0)),
                "width": r(py_max2(y_max - y_min, 0.0)),
                "height": r(py_max2(z_max - z_min, 0.0)),
                "x_center": r((x_min + x_max) / 2.0),
                "y_center": r((y_min + y_max) / 2.0),
                "z_center": r((z_min + z_max) / 2.0),
            }))
        }
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._face_plane_dimensions @ 17c9784bf758
    pub fn _face_plane_dimensions(&self, axis: &str, bbox: &Value) -> ScResult<(f64, f64)> {
        let (first, second) = match axis {
            "x" => ("width", "height"),
            "y" => ("length", "height"),
            _ => ("length", "width"),
        };
        Ok((py_float(key_of(bbox, first)?)?, py_float(key_of(bbox, second)?)?))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._planar_levels @ 4cebc065e74e
    pub fn _planar_levels(&self, planar_regions: &[Value]) -> ScResult<Vec<_PlanarLevel>> {
        let mut grouped: Vec<((String, String, f64), Vec<Value>)> = Vec::new();
        for region in planar_regions {
            let area = _number(get(region, "area")).filter(|v| *v != 0.0).unwrap_or(0.0);
            if area < MIN_PLANAR_FEATURE_AREA_MM2 {
                continue;
            }
            let side = py_str(or(get(region, "side"), &json!("")));
            let axis = py_str(or(get(region, "axis"), &json!("z")));
            let coordinate = _number(get(region, "coordinate"));
            let Some(coordinate) = coordinate.filter(|_| !side.is_empty()) else { continue };
            let key = (side, axis, _round_key(coordinate, None)?);
            // Python dict keys: equal floats (also 0.0 and -0.0) are one key, which keeps its first value.
            if let Some(entry) = grouped.iter_mut().find(|(found, _)| found.0 == key.0 && found.1 == key.1 && found.2 == key.2) {
                entry.1.push(region.clone());
            } else {
                grouped.push((key, vec![region.clone()]));
            }
        }
        let levels: Vec<_PlanarLevel> = grouped
            .into_iter()
            .map(|((side, axis, coordinate), regions)| _PlanarLevel { side, axis, coordinate, regions })
            .collect();
        Ok(py_sorted_by_key(levels, |level| (level.axis.clone(), level.side.clone(), PyFloat(level.coordinate)), false))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._level_payload @ 0cad3093020f
    pub fn _level_payload(&self, level: &_PlanarLevel) -> ScResult<Value> {
        Ok(json!({
            "id": format!("level-{}-{}", level.side, fmt_g(level.coordinate)),
            "side": level.side,
            "axis": level.axis,
            "coordinate": fv(level.coordinate),
            "area": fv(py_round(level.area()?, 3)),
            "region_ids": level.regions.iter().map(|region| py_str(get(region, "id"))).collect::<Vec<String>>(),
            "largest_region_id": py_str(get(&level.largest()?, "id")),
            "confidence": "exact",
        }))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._planar_steps @ f23f28ec79db
    pub fn _planar_steps(&self, levels: &[_PlanarLevel]) -> Vec<Value> {
        let mut steps: Vec<Value> = Vec::new();
        let mut sides: Vec<String> = Vec::new();
        for level in levels {
            if !sides.contains(&level.side) {
                sides.push(level.side.clone());
            }
        }
        for side in &sides {
            let side_levels: Vec<&_PlanarLevel> =
                py_sorted_by_key(levels.iter().filter(|level| &level.side == side), |level| PyFloat(level.coordinate), false);
            for index in 1..side_levels.len() {
                let lower = side_levels[index - 1];
                let upper = side_levels[index];
                let depth = (upper.coordinate - lower.coordinate).abs();
                if depth < MIN_STEP_DEPTH_MM {
                    continue;
                }
                steps.push(json!({
                    "id": format!("step-{side}-{index}"),
                    "type": "planar_step",
                    "side": side,
                    "lower_level_id": format!("level-{}-{}", lower.side, fmt_g(lower.coordinate)),
                    "upper_level_id": format!("level-{}-{}", upper.side, fmt_g(upper.coordinate)),
                    "depth": fv(py_round(depth, 3)),
                    "confidence": "exact",
                }));
            }
        }
        steps
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._raised_profiles @ ba77c400a812
    pub fn _raised_profiles(&self, levels: &[_PlanarLevel], bbox: &Value) -> ScResult<Vec<Value>> {
        let z_levels: Vec<&_PlanarLevel> = py_sorted_by_key(
            levels.iter().filter(|level| level.side == "+Z" && level.axis == "z"),
            |level| PyFloat(level.coordinate),
            false,
        );
        if z_levels.len() < 2 {
            return Ok(Vec::new());
        }
        let top = z_levels[z_levels.len() - 1];
        let lower_candidates = &z_levels[..z_levels.len() - 1];
        let mut base: Option<(&_PlanarLevel, f64)> = None;
        for level in lower_candidates {
            let area = level.area()?;
            if base.map_or(true, |(_, best)| area > best) {
                base = Some((level, area));
            }
        }
        let Some((base, _)) = base else { return Ok(Vec::new()) };
        let top_region = top.largest()?;
        let top_bbox = or_empty(get(&top_region, "bbox"));
        let z_min = _number(get(bbox, "z_min")).filter(|v| *v != 0.0).unwrap_or(z_levels[0].coordinate);
        let base_height = py_max2(base.coordinate - z_min, 0.1);
        let top_area = _number(get(&top_region, "area")).filter(|v| *v != 0.0).unwrap_or(0.0);
        let bbox_area = py_max2(
            _number(get(bbox, "length")).filter(|v| *v != 0.0).unwrap_or(0.0)
                * _number(get(bbox, "width")).filter(|v| *v != 0.0).unwrap_or(0.0),
            1.0,
        );
        if top_area >= bbox_area * 0.92 {
            return Ok(Vec::new());
        }
        let first_of = |a: &Value, b: &Value| -> f64 {
            _number(a).filter(|v| *v != 0.0).or_else(|| _number(b).filter(|v| *v != 0.0)).unwrap_or(0.0)
        };
        Ok(vec![json!({
            "id": "raised-profile-top-1",
            "type": "raised_profile",
            "upper_length": fv(py_round(first_of(get(top_bbox, "length"), get(&top_region, "length")), 3)),
            "upper_width": fv(py_round(first_of(get(top_bbox, "width"), get(&top_region, "width")), 3)),
            "base_height": fv(py_round(base_height, 3)),
            "top_level": fv(top.coordinate),
            "base_level": fv(base.coordinate),
            "source_region_id": get(&top_region, "id").clone(),
            "confidence": "exact",
        })])
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._pockets_and_slots @ f58fb137fa42
    /// ``faces``, ``topology``: Python default None.
    pub fn _pockets_and_slots(&self, levels: &[_PlanarLevel], bbox: &Value, faces: Option<&[Value]>, topology: Option<&Value>)
                              -> ScResult<(Vec<Value>, Vec<Value>)> {
        use crate::brep_pockets::{enclosed_floor_features, through_openings};
        let faces = faces.unwrap_or(&[]);
        let empty = json!({});
        let topology = topology.filter(|value| truthy(value)).unwrap_or(&empty);
        // Planar levels alone cannot distinguish a pocket from a step or a knuckle end face.
        let (mut pockets, mut slots) = enclosed_floor_features(faces, topology)?;
        let (through_pockets, through_slots) = through_openings(faces, topology)?;
        pockets.extend(through_pockets);
        slots.extend(through_slots);
        Ok((pockets, slots))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._profile_features @ 021598eb9652
    pub fn _profile_features(&self, planar_regions: &[Value], bbox: &Value) -> ScResult<Vec<Value>> {
        self._profile_features_with_faces(planar_regions, &[], bbox)
    }

    pub fn _profile_features_with_faces(
        &self,
        planar_regions: &[Value],
        faces: &[Value],
        bbox: &Value,
    ) -> ScResult<Vec<Value>> {
        let mut candidates: Vec<Value> = Vec::new();
        for region in planar_regions {
            if !str_in(get(region, "side"), &["+Z", "-Z"]) {
                continue;
            }
            let loops = as_list(or_empty(get(region, "loops")));
            if loops.is_empty() {
                continue;
            }
            let mut best: Option<(&Value, f64)> = None;
            for entry in loops {
                let area = area_of(entry)?;
                if best.map_or(true, |(_, top)| area > top) {
                    best = Some((entry, area));
                }
            }
            let Some((loop_, _)) = best else { continue };
            let points = or(get(loop_, "points"), &json!([])).clone();
            if as_list(&points).len() < 3 {
                continue;
            }
            let loop_bbox = or_empty(get(loop_, "bbox"));
            let exact = py_eq(get(loop_, "confidence"), &json!("exact"));
            candidates.push(json!({
                "id": format!("profile-{}", py_str(get(region, "id"))),
                "type": "outer_profile",
                "side": get(region, "side").clone(),
                "source_region_id": get(region, "id").clone(),
                "profile": {"type": "polygon", "points": points, "segments": or(get(loop_, "segments"), &json!([])).clone()},
                "area": get(loop_, "area").clone(),
                "length": get(loop_bbox, "length").clone(),
                "width": get(loop_bbox, "width").clone(),
                "confidence": or(get(loop_, "confidence"), &json!("inferred")).clone(),
                "coverage_note": if exact { Value::Null }
                    else { json!("Curved outer boundaries use sampled points. The requested tolerance needs verification.") },
            }));
        }
        if candidates.is_empty() {
            return Ok(Vec::new());
        }
        let target_area = py_max2(
            _number(get(bbox, "length")).filter(|v| *v != 0.0).unwrap_or(0.0)
                * _number(get(bbox, "width")).filter(|v| *v != 0.0).unwrap_or(0.0),
            0.0,
        );
        let mut keyed: Vec<(PyFloat, Value)> = Vec::new();
        for item in candidates {
            let area = area_of(&item)?;
            keyed.push((PyFloat(if target_area > 0.0 { (area - target_area).abs() } else { area }), item));
        }
        let candidates: Vec<Value> =
            py_sorted_by_key(keyed, |item| item.0, !(target_area > 0.0)).into_iter().map(|item| item.1).collect();
        let silhouette = Self::_silhouette_profile_with_faces(&candidates, faces, bbox)?;
        let mut out: Vec<Value> = silhouette.into_iter().collect();
        out.extend(candidates.into_iter().take(3));
        Ok(out)
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._silhouette_profile @ c4454667e706
    /// The outline of the whole part seen along Z, when no one face covers it (#1536).
    ///
    /// The outside profile is cut from Z through the part, so its outline must hold every face across Z. A U bracket
    /// (PT-002426) has no face that covers it: the outline of one arm cut the other arm and the base away. The union of
    /// the outer loops of the faces across Z is the outline; a part with a face that covers it keeps that face's loop
    /// (exact, with its segments). None when the union is not one piece.
    pub fn _silhouette_profile(candidates: &[Value]) -> ScResult<Option<Value>> {
        Self::_silhouette_profile_with_faces(candidates, &[], &json!({}))
    }

    /// Like [`Self::_silhouette_profile`], but when the union of Z-planar face loops falls short of
    /// the part's XY bounding box (e.g. a horizontal side boss/cylinder like `PT-010277` `F17`
    /// protruding past the Z-planar faces), unions the XY footprints of protruding exterior faces
    /// into the silhouette so `finish_envelope` cuts the true stepped outline instead of falling
    /// back to a full bounding-box rectangle.
    pub fn _silhouette_profile_with_faces(
        candidates: &[Value],
        faces: &[Value],
        bbox: &Value,
    ) -> ScResult<Option<Value>> {
        if !shapely::available() {
            return Ok(None);
        }
        let mut shapes: Vec<(&Value, Geometry)> = Vec::new();
        for item in candidates {
            let mut points: Vec<(f64, f64)> = Vec::new();
            for point in as_list(get(or_empty(get(item, "profile")), "points")) {
                let items = as_list(point);
                if items.len() >= 2 {
                    points.push((py_float(&items[0])?, py_float(&items[1])?));
                }
            }
            if points.len() >= 3 {
                let shape = Geometry::polygon(&points, &[])?.buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?;
                if shape.area()? > 1e-9 {
                    shapes.push((item, shape));
                }
            }
        }
        if shapes.is_empty() {
            return Ok(None);
        }
        // Touching faces at different levels share an edge: close the seams before the outline is read.
        let mut geoms: Vec<Geometry> = shapes.iter().map(|(_, shape)| shape.clone()).collect();
        let mut union = match shapely::unary_union(&geoms) {
            Ok(union) => union,
            // Nearly collinear edges of two loops can stop the float union with a GEOS "non-noded intersection"
            // (ST-18, PT-003288, #1708). Python then tries the union on a 0.0001 mm grid; the shared helpers have no
            // grid union, so the part has no silhouette here, and the file parse goes on.
            Err(_) => return Ok(None),
        };
        let mut augmented_with_protruding = false;
        if !faces.is_empty() {
            if let (Some(bx0), Some(bx1), Some(by0), Some(by1)) = (
                _number(get(bbox, "x_min")),
                _number(get(bbox, "x_max")),
                _number(get(bbox, "y_min")),
                _number(get(bbox, "y_max")),
            ) {
                let span_x = bx1 - bx0;
                let span_y = by1 - by0;
                let cx = (bx0 + bx1) / 2.0;
                let cy = (by0 + by1) / 2.0;
                if let Ok((ux0, uy0, ux1, uy1)) = union.bounds() {
                    if (ux1 - ux0) < span_x - 0.5 || (uy1 - uy0) < span_y - 0.5 {
                        let mut extras: Vec<Geometry> = Vec::new();
                        for face in faces {
                            if !is_dict(face) {
                                continue;
                            }
                            if get_str(face, "type") == Some("plane")
                                && str_in(get(face, "outward_side"), &["+Z", "-Z"])
                            {
                                continue;
                            }
                            let ftype = get_str(face, "type").unwrap_or("");
                            let is_z_revolved = matches!(ftype, "cylinder" | "cone")
                                && get_str(face, "axis_name") == Some("z");
                            let is_partial_arc = get(face, "partial_cylinder").as_bool() == Some(true)
                                || _number(get(face, "angular_span_deg")).is_some_and(|a| a < 270.0);
                            if get_str(face, "material_side") == Some("internal")
                                && !(is_z_revolved && is_partial_arc)
                            {
                                continue;
                            }
                            let fb = get(face, "bbox");
                            let (Some(fx0), Some(fx1), Some(fy0), Some(fy1)) = (
                                _number(get(fb, "x_min")),
                                _number(get(fb, "x_max")),
                                _number(get(fb, "y_min")),
                                _number(get(fb, "y_max")),
                            ) else {
                                continue;
                            };
                            let (lx0, lx1) = (fx0 - cx, fx1 - cx);
                            let (ly0, ly1) = (fy0 - cy, fy1 - cy);
                            if (lx1 - lx0) <= 0.05 || (ly1 - ly0) <= 0.05 {
                                continue;
                            }
                            let protrudes = lx0 < ux0 - 0.25
                                || lx1 > ux1 + 0.25
                                || ly0 < uy0 - 0.25
                                || ly1 > uy1 + 0.25;
                            if !protrudes {
                                continue;
                            }
                            // For protruding Z-axis cylinders/cones (e.g. R10 rounded outer corners
                            // below a 1 mm perimeter chamfer), use the exact circular sector clipped
                            // to the face's XY bbox so rounded corners keep their true radius
                            // instead of getting squared off or clipped to the inset chamfer loop.
                            let mut added_arc = false;
                            if is_z_revolved {
                                let center = get(face, "center");
                                if let (Some(acx), Some(acy)) = (
                                    _number(get(center, "x")),
                                    _number(get(center, "y")),
                                ) {
                                    let lcx = acx - cx;
                                    let lcy = acy - cy;
                                    let analytic_r = _number(get(get(face, "analytic_geometry"), "radius_mm"))
                                        .or_else(|| _number(get(face, "diameter")).map(|d| d * 0.5));
                                    let bbox_r = (lx0 - lcx)
                                        .abs()
                                        .max((lx1 - lcx).abs())
                                        .max((ly0 - lcy).abs())
                                        .max((ly1 - lcy).abs());
                                    let r = analytic_r.map_or(bbox_r, |ar| ar.max(bbox_r));
                                    if r > 0.1 {
                                        if let (Ok(pt), Ok(clip)) = (
                                            Geometry::point(lcx, lcy),
                                            shapely::box_(lx0 - 0.05, ly0 - 0.05, lx1 + 0.05, ly1 + 0.05, true),
                                        ) {
                                            if let Ok(disk) = pt.buffer(r, 32, Cap::Round, Join::Round, 5.0) {
                                                if let Ok(sector) = disk.intersection(&clip) {
                                                    if sector.area().unwrap_or(0.0) > 1e-6 {
                                                        extras.push(sector);
                                                        added_arc = true;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                            if !added_arc {
                                if let Ok(rect) = shapely::box_(lx0, ly0, lx1, ly1, true) {
                                    extras.push(rect);
                                }
                            }
                        }
                        if !extras.is_empty() {
                            geoms.extend(extras);
                            if let Ok(merged) = shapely::unary_union(&geoms) {
                                union = merged;
                                augmented_with_protruding = true;
                            }
                        }
                    }
                }
            }
        }
        let union = union
            .buffer(0.01, 16, Cap::Round, Join::Round, 5.0)?
            .buffer(-0.01, 16, Cap::Round, Join::Round, 5.0)?;
        if union.geom_type() != "Polygon" {
            return Ok(None);
        }
        let union_area = union.area()?;
        if !augmented_with_protruding {
            for (_, shape) in &shapes {
                if shape.area()? >= union_area * (1.0 - 1e-3) {
                    return Ok(None);
                }
            }
        }
        let coords = union.exterior_coords()?;
        let mut points: Vec<(f64, f64)> = Vec::new();
        for (x, y) in coords.iter().take(coords.len().saturating_sub(1)) {
            if points.is_empty() || py_dist2(points[points.len() - 1], (*x, *y)) > OUTLINE_POINT_MM {
                points.push((*x, *y));
            }
        }
        if points.len() >= 2 && py_dist2(points[0], points[points.len() - 1]) <= OUTLINE_POINT_MM {
            points.pop();
        }
        let points: Vec<Value> = points.iter().map(|(x, y)| json!([fv(py_round(*x, 4)), fv(py_round(*y, 4))])).collect();
        let (minx, miny, maxx, maxy) = union.bounds()?;
        Ok(Some(json!({
            "id": "profile-silhouette", "type": "outer_profile", "side": "+Z", "source_region_id": null,
            "source_region_ids": shapes.iter().map(|(item, _)| get(item, "source_region_id").clone()).collect::<Vec<_>>(),
            "profile": {"type": "polygon", "points": points, "segments": []},
            "area": fv(py_round(union_area, 4)), "length": fv(py_round(maxx - minx, 4)), "width": fv(py_round(maxy - miny, 4)),
            "confidence": "inferred",
            "coverage_note": "The outline joins the outlines of several faces across Z. The requested tolerance needs verification.",
        })))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._cylindrical_grooves @ eaeca46c76dc
    /// ``skip``: Python default None.
    pub fn _cylindrical_grooves(&self, faces: &[Value], skip: Option<&IndexSet<String>>) -> ScResult<Vec<Value>> {
        let mut candidates: Vec<Value> = Vec::new();
        for face in faces {
            // A groove is concave: the material is outside the arc. A convex face is an edge round
            // or an outside profile; a concave quarter cylinder is a corner fillet that the cutter
            // radius makes; the halves of one bore are a hole (PT-000796, #563).
            if !py_eq(get(face, "type"), &json!("cylinder"))
                || !py_eq(get(face, "material_side"), &json!("internal"))
                || skip.is_some_and(|names| names.contains(&py_str(get(face, "id"))))
            {
                continue;
            }
            let diameter = _number(get(face, "diameter")).filter(|v| *v != 0.0).unwrap_or(0.0);
            let length = _number(get(face, "length")).filter(|v| *v != 0.0).unwrap_or(0.0);
            let angular_span = _number(get(face, "angular_span_deg"));
            let Some(angular_span) = angular_span.filter(|_| diameter > 0.0 && length > 0.0) else { continue };
            if angular_span >= 333.0 || angular_span < MIN_GROOVE_SPAN_DEG
                || crate::sheet_feature_classification::closed_cylinder_faces(face, faces)?.is_some()
            {
                continue;
            }
            candidates.push(json!({
                "id": format!("groove-{}", py_str(get(face, "id"))),
                "type": "semi_cylindrical_groove",
                "source_face_id": get(face, "id").clone(),
                "source_face_ids": [get(face, "id").clone()],
                "diameter": fv(py_round(diameter, 3)),
                "radius": fv(py_round(diameter / 2.0, 3)),
                "length": fv(py_round(length, 3)),
                "axis": get(face, "axis").clone(),
                "axis_name": get(face, "axis_name").clone(),
                "side": get(face, "side").clone(),
                "center": get(face, "center").clone(),
                "angular_span_deg": fv(py_round(angular_span, 3)),
                "bbox": get(face, "bbox").clone(),
                "confidence": if (135.0..=225.0).contains(&angular_span) { "exact" } else { "inferred" },
            }));
        }
        Ok(self._group_cylindrical_grooves(&candidates))
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._group_cylindrical_grooves @ 3ed2526d1d93
    pub fn _group_cylindrical_grooves(&self, grooves: &[Value]) -> Vec<Value> {
        let mut groups: Vec<Vec<&Value>> = Vec::new();
        for groove in grooves {
            let mut placed = false;
            for group in groups.iter_mut() {
                if self._same_physical_groove(group[0], groove) {
                    group.push(groove);
                    placed = true;
                    break;
                }
            }
            if !placed {
                groups.push(vec![groove]);
            }
        }

        let mut grouped: Vec<Value> = Vec::new();
        for (index, group) in groups.iter().enumerate() {
            let span = |item: &Value| _number(get(item, "angular_span_deg")).filter(|v| *v != 0.0).unwrap_or(0.0);
            let mut representative = group[0];
            for item in &group[1..] {
                if span(item) > span(representative) {
                    representative = item;
                }
            }
            let mut source_face_ids: Vec<String> = Vec::new();
            for item in group {
                let listed = get(item, "source_face_ids");
                let values: Vec<Value> =
                    if truthy(listed) { as_list(listed).to_vec() } else { vec![get(item, "source_face_id").clone()] };
                for value in values {
                    if truthy(&value) {
                        source_face_ids.push(py_str(&value));
                    }
                }
            }
            let mut unique: Vec<String> = source_face_ids.clone();
            unique.sort();
            unique.dedup();
            let confidence = if group.iter().any(|item| py_eq(get(item, "confidence"), &json!("exact"))) {
                json!("exact")
            } else {
                as_dict(representative).and_then(|map| map.get("confidence")).cloned().unwrap_or_else(|| json!("inferred"))
            };
            let mut entry = representative.clone();
            entry["id"] = json!(format!("groove-group-{}", index + 1));
            entry["source_face_ids"] = json!(unique);
            entry["grouped_face_count"] = json!(source_face_ids.len() as i64);
            entry["confidence"] = confidence;
            grouped.push(entry);
        }
        grouped
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._same_physical_groove @ f951e9dc25e2
    pub fn _same_physical_groove(&self, first: &Value, second: &Value) -> bool {
        let first_axis = py_str(or(get(first, "axis_name"), &json!("")));
        let second_axis = py_str(or(get(second, "axis_name"), &json!("")));
        if first_axis != second_axis {
            return false;
        }
        let number = |v: &Value| _number(v).filter(|value| *value != 0.0).unwrap_or(0.0);
        if (number(get(first, "diameter")) - number(get(second, "diameter"))).abs() > 0.25 {
            return false;
        }
        let first_center = if is_dict(get(first, "center")) { get(first, "center") } else { &NONE };
        let second_center = if is_dict(get(second, "center")) { get(second, "center") } else { &NONE };
        let axes = match first_axis.as_str() {
            "x" => ["y", "z"],
            "y" => ["x", "z"],
            _ => ["x", "y"],
        };
        for axis in axes {
            if (number(get(first_center, axis)) - number(get(second_center, axis))).abs() > 0.35 {
                return false;
            }
        }
        let first_interval = self._axis_interval(first, &first_axis);
        let second_interval = self._axis_interval(second, &first_axis);
        if let (Some(a), Some(b)) = (first_interval, second_interval) {
            let gap = py_max2(a.0, b.0) - py_min2(a.1, b.1);
            if gap > 0.35 {
                return false;
            }
        }
        true
    }

    // py: backend/app/services/brep_feature_extractor.py::BrepFeatureExtractor._axis_interval @ c615e964f67f
    pub fn _axis_interval(&self, feature: &Value, axis: &str) -> Option<(f64, f64)> {
        let bbox = if is_dict(get(feature, "bbox")) { get(feature, "bbox") } else { &NONE };
        let start = _number(get(bbox, &format!("{axis}_min")));
        let end = _number(get(bbox, &format!("{axis}_max")));
        if let (Some(start), Some(end)) = (start, end) {
            return Some((py_min2(start, end), py_max2(start, end)));
        }
        let center = if is_dict(get(feature, "center")) { get(feature, "center") } else { &NONE };
        let center_value = _number(get(center, axis))?;
        let length = _number(get(feature, "length"))?;
        let half = py_max2(length, 0.0) / 2.0;
        Some((center_value - half, center_value + half))
    }
}
