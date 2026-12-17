//! 1:1 Rust port of `backend/app/services/milling_surface_extraction.py` (369 lines, 12 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! `CqShape` / `CqFace` stand for the cadquery `Shape` / `Face` of the Python code. Their OCCT reads are methods:
//! with the feature `occt` they are the sc-occ calls of cadquery (`occt_impl`), without it an error "OCCT is not in this build".
//! `CqFace::normal_at` needs sc-occ calls that sc-occ lacks (requests-w5.md). Every rule after the read is ported.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::{Arc, OnceLock};

pub type Vec3 = [f64; 3];

/// The cadquery `Shape` of a part (the one solid of its STEP file).
#[derive(Clone, Default)]
pub struct CqShape {
    #[cfg(feature = "solidcore")]
    pub wrapped: Option<d2cnc_cad::sc_occ::TopoDS::TopoDS_Shape>,
    /// `shape._boundary_mesh` (``boundary_mesh``).
    pub boundary_mesh_cache: Arc<OnceLock<(Vec<Vec3>, Vec<[usize; 3]>)>>,
}

/// The cadquery `Face` of a shape.
#[derive(Clone, Default)]
pub struct CqFace {
    #[cfg(feature = "solidcore")]
    pub wrapped: Option<d2cnc_cad::sc_occ::TopoDS::TopoDS_Face>,
}

impl std::fmt::Debug for CqFace {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("CqFace")
    }
}

impl std::fmt::Debug for CqShape {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("CqShape")
    }
}

/// One edge of the outer wire of a face, as the dome and cone checks read it.
#[derive(Clone, Debug)]
pub struct CqEdgeInfo {
    /// `BRep_Tool.Degenerated_s(edge)`.
    pub degenerated: bool,
    /// `BRep_Tool.IsClosed_s(edge, face)`.
    pub closed_on_face: bool,
    /// `edge.geomType()`.
    pub geom_type: String,
    /// `edge._geomAdaptor().Circle()`: location, axis direction, radius (a circle edge only).
    pub circle: Option<(Vec3, Vec3, f64)>,
    /// `curve.FirstParameter()`, `curve.LastParameter()`.
    pub first: f64,
    pub last: f64,
}

impl CqShape {
    /// Zero-copy construction directly from a cached Layer 2 [`d2cnc_mfg_model::MfgPartModel`].
    pub fn from_mfg_model(model: &d2cnc_mfg_model::MfgPartModel) -> ScResult<Self> {
        #[cfg(feature = "solidcore")]
        return Ok(CqShape {
            wrapped: Some(crate::mfg_model_bridge::shape_from_mfg_model(model)),
            ..Default::default()
        });
        #[cfg(not(feature = "solidcore"))]
        {
            let _ = model;
            Err(ScError::runtime_error("OCCT is not in this build: CqShape::from_mfg_model"))
        }
    }
    /// `shape.Faces()`.
    pub fn faces(&self) -> ScResult<Vec<CqFace>> {
        #[cfg(feature = "solidcore")]
        return occt_impl::faces(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: cadquery Shape.Faces() (TopExp_Explorer TopAbs_FACE, unique faces in order)"));
    }
    /// `len(shape.Solids())`.
    pub fn solids_count(&self) -> ScResult<usize> {
        #[cfg(feature = "solidcore")]
        return occt_impl::solids_count(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: cadquery Shape.Solids()"));
    }
    /// `shape.BoundingBox()` (cadquery `BoundBox._fromTopoDS`, `optimal=True`: `BRepBndLib.AddOptimal_s(shape, box)`):
    /// (xmin, ymin, zmin, xmax, ymax, zmax).
    pub fn bounding_box(&self) -> ScResult<[f64; 6]> {
        #[cfg(feature = "solidcore")]
        return occt_impl::bounding_box(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: cadquery Shape.BoundingBox() (BRepBndLib.AddOptimal_s)"));
    }
    /// `shape.BoundingBox()`: (xlen, ylen, zlen) of cadquery's box (BRepBndLib.Add with triangulation, then the
    /// optimal box when the tolerance is set; cadquery `BoundBox._fromTopoDS`).
    pub fn bounding_box_lengths(&self) -> ScResult<Vec3> {
        #[cfg(feature = "solidcore")]
        return occt_impl::bounding_box_lengths(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: cadquery Shape.BoundingBox() xlen, ylen, zlen"));
    }
    /// `Bnd_Box` + `BRepBndLib.Add_s(shape, box, False)`: (CornerMin, CornerMax) (milling_surface_finish._bounds).
    pub fn fast_box(&self) -> ScResult<(Vec3, Vec3)> {
        #[cfg(feature = "solidcore")]
        return occt_impl::fast_box(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: Bnd_Box with BRepBndLib.Add_s(shape, box, useTriangulation=False)"));
    }
    /// `BRepMesh_IncrementalMesh(shape, deflection, False, angle, True)`.
    pub fn mesh(&self, deflection: f64, angle: f64) -> ScResult<()> {
        #[cfg(feature = "solidcore")]
        return occt_impl::mesh(self, deflection, angle);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRepMesh_IncrementalMesh(shape, deflection, False, angle, True)"));
    }
}

impl CqFace {
    /// `face.geomType()` (cadquery names: PLANE, CYLINDER, CONE, SPHERE, TORUS, BSPLINE, ...).
    pub fn geom_type(&self) -> ScResult<String> {
        #[cfg(feature = "solidcore")]
        return occt_impl::face_geom_type(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: cadquery Face.geomType()"));
    }
    /// `BRepAdaptor_Surface(face).Sphere().Radius()`.
    pub fn sphere_radius(&self) -> ScResult<f64> {
        #[cfg(feature = "solidcore")]
        return occt_impl::sphere_radius(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRepAdaptor_Surface(face).Sphere().Radius()"));
    }
    /// `BRepAdaptor_Surface(face).Torus()`: (MajorRadius, MinorRadius).
    pub fn torus_radii(&self) -> ScResult<(f64, f64)> {
        #[cfg(feature = "solidcore")]
        return occt_impl::torus_radii(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRepAdaptor_Surface(face).Torus() radii"));
    }
    /// `BRepAdaptor_Surface(face).Torus().Axis()`: (Location, Direction).
    pub fn torus_axis(&self) -> ScResult<(Vec3, Vec3)> {
        #[cfg(feature = "solidcore")]
        return occt_impl::torus_axis(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRepAdaptor_Surface(face).Torus().Axis()"));
    }
    /// `face._geomAdaptor().Sphere()`: (centre, radius).
    pub fn geom_sphere(&self) -> ScResult<(Vec3, f64)> {
        #[cfg(feature = "solidcore")]
        return occt_impl::geom_sphere(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: face._geomAdaptor().Sphere() location and radius"));
    }
    /// `face._geomAdaptor().Cone()`: (location, axis direction).
    pub fn geom_cone(&self) -> ScResult<(Vec3, Vec3)> {
        #[cfg(feature = "solidcore")]
        return occt_impl::geom_cone(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: face._geomAdaptor().Cone() location and axis direction"));
    }
    /// `BRepAdaptor_Surface(face).Direction()` when `GetType() == GeomAbs_SurfaceOfExtrusion`.
    pub fn extrusion_direction(&self) -> ScResult<Option<Vec3>> {
        #[cfg(feature = "solidcore")]
        return occt_impl::extrusion_direction(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRepAdaptor_Surface(face).Direction()"));
    }
    /// `face.wrapped.Orientation() == TopAbs_REVERSED`.
    pub fn reversed(&self) -> ScResult<bool> {
        #[cfg(feature = "solidcore")]
        return occt_impl::reversed(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: TopoDS_Face.Orientation() == TopAbs_REVERSED"));
    }
    /// The edges of `face.outerWire()`.
    pub fn outer_wire_edges(&self) -> ScResult<Vec<CqEdgeInfo>> {
        #[cfg(feature = "solidcore")]
        return occt_impl::outer_wire_edges(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: face.outerWire().Edges() with Degenerated, IsClosed, geomType, Circle, parameters"));
    }
    /// `len(face.Wires())`.
    pub fn wire_count(&self) -> ScResult<usize> {
        #[cfg(feature = "solidcore")]
        return occt_impl::wire_count(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: len(face.Wires())"));
    }
    /// `BRepTools.UVBounds_s(face)`: (u0, u1, v0, v1).
    pub fn uv_bounds(&self) -> ScResult<(f64, f64, f64, f64)> {
        #[cfg(feature = "solidcore")]
        return occt_impl::uv_bounds(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRepTools.UVBounds_s(face)"));
    }
    /// `face._geomAdaptor().Value(u, v)`.
    pub fn surface_value(&self, u: f64, v: f64) -> ScResult<Vec3> {
        #[cfg(feature = "solidcore")]
        return occt_impl::surface_value(self, u, v);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: face._geomAdaptor().Value(u, v)"));
    }
    /// `face.normalAt(point)` (cadquery: the projection of the point on the surface, then the face normal).
    pub fn normal_at(&self, point: Vec3) -> ScResult<Vec3> {
        #[cfg(feature = "solidcore")]
        return occt_impl::normal_at(self, point);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: GeomAPI_ProjectPointOnSurf and BRepGProp_Face for cadquery Face.normalAt(Vector)"))
    }
    /// Evaluate the 3D point and oriented outward unit normal directly at face parameters `(u, v)`
    /// via `BRepGProp_Face::Normal`, avoiding `GeomAPI_ProjectPointOnSurf` UV-projection drift on
    /// located/trimmed analytic surfaces (d2o#2338).
    pub fn normal_at_uv(&self, u: f64, v: f64) -> ScResult<(Vec3, Vec3)> {
        #[cfg(feature = "solidcore")]
        return occt_impl::normal_at_uv(self, u, v);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRepGProp_Face::Normal(u, v)"));
    }
    /// `BRep_Tool.Triangulation_s(face, location)`: the nodes moved by the location and the triangles (from 1).
    pub fn triangulation(&self) -> ScResult<Option<(Vec<Vec3>, Vec<(i64, i64, i64)>)>> {
        #[cfg(feature = "solidcore")]
        return occt_impl::triangulation(self);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: BRep_Tool.Triangulation_s(face, location), nodes Transformed(location), triangles"));
    }
}

/// A Python rotation (three rows of three numbers) as `machining_frame` rows: `gp_Trsf.SetValues(*rotation[0], 0.0,
/// *rotation[1], 0.0, *rotation[2], 0.0)` (a row that is no 3 numbers is the TypeError of the call).
pub fn rotation_rows(rotation: &Value) -> ScResult<crate::machining_frame::Rows> {
    let rows = as_list(rotation);
    let mut found = [[0.0; 3]; 3];
    for index in 0..3 {
        let row = rows.get(index).ok_or_else(|| ScError::index_error("list index out of range"))?;
        let items = as_list(row);
        if items.len() != 3 {
            return Err(ScError::type_error("gp_Trsf.SetValues() takes 12 numbers"));
        }
        for (column, item) in items.iter().enumerate() {
            found[index][column] = py_float(item)?;
        }
    }
    Ok(found)
}

pub const MESH_SHARE: f64 = 1e-4;
pub const MESH_ANGLE: f64 = 0.1;
pub const PROFILE_TOLERANCE: f64 = 1e-4;

fn dot3(a: &Vec3, b: &Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn value_error(message: &str) -> ScError {
    ScError::value_error(message)
}

// py: backend/app/services/milling_surface_extraction.py::boundary_mesh @ 59b8a3caa3f2
pub fn boundary_mesh(shape: &CqShape) -> ScResult<(Vec<Vec3>, Vec<[usize; 3]>)> {
    if let Some(cached) = shape.boundary_mesh_cache.get() {
        return Ok(cached.clone());
    }
    let bounds = shape.bounding_box_lengths()?;
    let diagonal = (bounds[0] * bounds[0] + bounds[1] * bounds[1] + bounds[2] * bounds[2]).sqrt();
    let product = MESH_SHARE * diagonal;
    let deflection = if product > 1e-3 { product } else { 1e-3 };
    shape.mesh(deflection, MESH_ANGLE)?;
    let (mut points, mut corners, mut offset) = (Vec::new(), Vec::new(), 0usize);
    for face in shape.faces()? {
        let (nodes, triangles) = match face.triangulation()? {
            Some(found) => found,
            None => {
                return Err(value_error(
                    "The surface mesh is unavailable. Its machining region requires engineering review.",
                ))
            }
        };
        let count = nodes.len();
        points.extend(nodes);
        for (first, second, third) in triangles {
            corners.push([
                (first + offset as i64 - 1) as usize,
                (second + offset as i64 - 1) as usize,
                (third + offset as i64 - 1) as usize,
            ]);
        }
        offset += count;
    }
    let mesh = (points, corners);
    let _ = shape.boundary_mesh_cache.set(mesh.clone());
    Ok(mesh)
}

// py: backend/app/services/milling_surface_extraction.py::_profile_points @ 3401d79c2847
pub fn _profile_points(points: &[Vec3], corners: &[[usize; 3]], base_z: f64) -> Vec<Vec3> {
    let level = base_z + PROFILE_TOLERANCE;
    let mut found: Vec<Vec3> = points.iter().filter(|p| p[2] > level).copied().collect();
    for (first, second) in [(0usize, 1usize), (1, 2), (2, 0)] {
        for corner in corners {
            let (start, end) = (points[corner[first]], points[corner[second]]);
            if (start[2] > level) == (end[2] > level) {
                continue;
            }
            let share = (level - start[2]) / (end[2] - start[2]);
            found.push([
                start[0] + (end[0] - start[0]) * share,
                start[1] + (end[1] - start[1]) * share,
                start[2] + (end[2] - start[2]) * share,
            ]);
        }
    }
    found
}

/// A cadquery `Plane` as (origin, xDir, yDir, zDir).
pub type Frame = [Vec3; 4];

// py: backend/app/services/milling_surface_extraction.py::_raised_outside @ 1b7947102058
pub fn _raised_outside(
    shape: &CqShape,
    base_z: f64,
    center_xy: (f64, f64),
    inside: &dyn Fn(&[f64], &[f64]) -> Vec<bool>,
    frame: Option<&Frame>,
) -> ScResult<bool> {
    let (mut points, corners) = boundary_mesh(shape)?;
    if let Some(frame) = frame {
        let origin = frame[0];
        points = points
            .iter()
            .map(|p| {
                let d = [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
                // A row of `(points - origin) @ axes.T` (`sc_np::Array2::matvec`).
                crate::milling_ball_path::mat_vec(&[frame[1], frame[2], frame[3]], &d)
            })
            .collect();
    }
    let points = _profile_points(&points, &corners, base_z);
    if points.is_empty() {
        return Ok(false);
    }
    // `np.hypot`: numpy uses the C library hypot, the same as `f64::hypot` (not `py_hypot`).
    #[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
    let radial: Vec<f64> = points.iter().map(|p| (p[0] - center_xy.0).hypot(p[1] - center_xy.1)).collect();
    let heights: Vec<f64> = points.iter().map(|p| p[2]).collect();
    Ok(!inside(&radial, &heights).iter().all(|x| *x))
}

// py: backend/app/services/milling_surface_extraction.py::_dome_profile @ 0908de28d91d
pub fn _dome_profile(center_z: f64, radius: f64) -> impl Fn(&[f64], &[f64]) -> Vec<bool> {
    move |radial: &[f64], z: &[f64]| {
        let limit = (radius + PROFILE_TOLERANCE) * (radius + PROFILE_TOLERANCE);
        radial.iter().zip(z).map(|(r, z)| r * r + (z - center_z) * (z - center_z) <= limit).collect()
    }
}

// py: backend/app/services/milling_surface_extraction.py::_cone_profile @ 6e8f277ef3e3
pub fn _cone_profile(base_z: f64, base_radius: f64, top_z: f64, top_radius: f64) -> impl Fn(&[f64], &[f64]) -> Vec<bool> {
    move |radial: &[f64], z: &[f64]| {
        radial
            .iter()
            .zip(z)
            .map(|(r, z)| {
                let raw = (z - base_z) / (top_z - base_z);
                let share = if raw.is_nan() { raw } else { raw.max(0.0).min(1.0) };
                (*z <= top_z + PROFILE_TOLERANCE)
                    && (*r <= base_radius + (top_radius - base_radius) * share + PROFILE_TOLERANCE)
            })
            .collect()
    }
}

fn xyz(point: &Vec3) -> Value {
    json!({"x": num_f(point[0]), "y": num_f(point[1]), "z": num_f(point[2])})
}

fn feature_base(id: String, source: &str) -> JsonMap<String, Value> {
    let mut base = JsonMap::new();
    base.insert("id".into(), Value::String(id));
    base.insert("schema_version".into(), json!("milling_surface/v1"));
    base.insert("coordinate_system".into(), json!("cad_mm"));
    base.insert("extent".into(), json!("whole_top"));
    base.insert("face_selector".into(), json!(">Z"));
    base.insert("confidence".into(), json!("exact"));
    base.insert("source".into(), json!(source));
    base
}

// py: backend/app/services/milling_surface_extraction.py::spherical_cap_features @ 3629de116b9b
pub fn spherical_cap_features(shape: &CqShape) -> ScResult<Vec<Value>> {
    let mut features = Vec::new();
    for (index, face) in shape.faces()?.iter().enumerate() {
        let index = index + 1;
        if face.geom_type()? != "SPHERE" {
            continue;
        }
        let mut base = feature_base(format!("spherical-surface-F{index}"), "step_spherical_cap");
        let result: ScResult<()> = (|| {
            if face.reversed()? {
                return Err(value_error(
                    "The spherical surface is concave. Its cutting strategy requires engineering review.",
                ));
            }
            let (center, radius) = face.geom_sphere()?;
            base.insert("axis_reference".into(), json!({"center": xyz(&center), "axis": null}));
            let mut circles: Vec<(f64, f64)> = Vec::new();
            let mut span = 0.0;
            for edge in face.outer_wire_edges()? {
                if edge.degenerated || edge.closed_on_face {
                    continue;
                }
                if edge.geom_type != "CIRCLE" {
                    return Err(value_error(
                        "The spherical surface has a trimmed boundary. Its machining region requires engineering review.",
                    ));
                }
                let (location, axis, circle_radius) =
                    edge.circle.ok_or_else(|| value_error("no circle"))?;
                if axis[2].abs() < 1.0 - 1e-8
                    || (location[0] - center[0]).abs() > 1e-5
                    || (location[1] - center[1]).abs() > 1e-5
                {
                    return Err(value_error("The spherical boundary does not match the positive Z setup."));
                }
                circles.push((location[2], circle_radius));
                span += (edge.last - edge.first).abs();
            }
            if circles.is_empty()
                || (span - 2.0 * std::f64::consts::PI).abs() > 1e-5
                || circles
                    .iter()
                    .any(|(z, r)| (z - circles[0].0).abs() > 1e-5 || (r - circles[0].1).abs() > 1e-5)
            {
                return Err(value_error(
                    "The complete spherical base circle is not verified. Its machining region requires engineering review.",
                ));
            }
            let (base_z, base_radius) = circles[0];
            let apex = center[2] + radius;
            let height = apex - base_z;
            if height <= 0.0 || height > base_radius || base_z < center[2] - 1e-5 {
                return Err(value_error(
                    "The spherical surface has an overhang. Its access and setup require engineering review.",
                ));
            }
            // All material above the base plane must be in the sphere: a 2D (r, z) test of the boundary points.
            let inside = _dome_profile(center[2], radius);
            if _raised_outside(shape, base_z, (center[0], center[1]), &inside, None)? {
                return Err(value_error(
                    "Other raised material requires a separate machining region. The whole-top dome strategy needs engineering review.",
                ));
            }
            base.insert("type".into(), json!("dome"));
            base.insert("radius_mm".into(), num_f(base_radius));
            base.insert("height_mm".into(), num_f(height));
            base.insert("apex_z_mm".into(), num_f(apex));
            base.insert("cx_mm".into(), num_f(center[0]));
            base.insert("cy_mm".into(), num_f(center[1]));
            Ok(())
        })();
        if let Err(error) = result {
            base.insert("type".into(), json!("surface_unavailable"));
            base.insert("unavailable_reason".into(), json!(error.message()));
        }
        features.push(Value::Object(base));
    }
    Ok(features)
}

// py: backend/app/services/milling_surface_extraction.py::conical_frustum_features @ 0882890724ad
pub fn conical_frustum_features(shape: &CqShape) -> ScResult<Vec<Value>> {
    let keys = ["x", "y", "z"];
    let mut features = Vec::new();
    for (index, face) in shape.faces()?.iter().enumerate() {
        let index = index + 1;
        if face.geom_type()? != "CONE" {
            continue;
        }
        let mut feature = feature_base(format!("conical-surface-F{index}"), "step_conical_frustum");
        // Ok(true): the feature goes to the list; Ok(false): `continue` (an inward cone).
        let result: ScResult<bool> = (|| {
            let (center, direction) = face.geom_cone()?;
            // The axis of the cone: a cone on the turning axis of a turn and mill part is a turned surface.
            feature.insert("axis_reference".into(), json!({"center": xyz(&center), "axis": xyz(&direction)}));
            let (u0, u1, v0, v1) = face.uv_bounds()?;
            let (point, normal) = face.normal_at_uv((u0 + u1) / 2.0, (v0 + v1) / 2.0)?;
            let axis = direction;
            let offset = [point[0] - center[0], point[1] - center[1], point[2] - center[2]];
            let along = dot3(&offset, &axis);
            let radial = [offset[0] - axis[0] * along, offset[1] - axis[1] * along, offset[2] - axis[2] * along];
            let dot = dot3(&normal, &radial);
            if dot < 0.0 {
                // A countersink or tapered bore is not an external loft.
                return Ok(false);
            }
            if !dot.is_finite() || dot <= 1e-10 {
                return Err(value_error(
                    "The conical surface orientation is unavailable. Its machining region requires engineering review.",
                ));
            }
            feature.insert("surface_role".into(), json!("external"));
            let components = direction;
            let mut axial = 0usize;
            for k in 1..3 {
                if components[k].abs() > components[axial].abs() {
                    axial = k;
                }
            }
            let tangent: Vec<usize> = (0..3).filter(|k| *k != axial).collect();
            if components[axial].abs() < 1.0 - 1e-8 || tangent.iter().any(|k| components[*k].abs() > 1e-8) {
                return Err(value_error(
                    "The conical surface does not match a cardinal setup face. Its setup requires engineering review.",
                ));
            }
            let center_point = center;
            if face.wire_count()? != 1 {
                return Err(value_error(
                    "The conical surface has additional boundaries. Its machining region requires engineering review.",
                ));
            }
            let mut circles: Vec<[f64; 3]> = Vec::new();
            for edge in face.outer_wire_edges()? {
                if edge.degenerated || edge.closed_on_face {
                    continue;
                }
                if edge.geom_type != "CIRCLE" {
                    return Err(value_error(
                        "The conical surface has a trimmed boundary. Its machining region requires engineering review.",
                    ));
                }
                let (location, circle_axis, circle_radius) = edge.circle.ok_or_else(|| value_error("no circle"))?;
                if circle_axis[axial].abs() < 1.0 - 1e-8
                    || tangent.iter().any(|k| circle_axis[*k].abs() > 1e-8)
                    || tangent.iter().any(|k| (location[*k] - center_point[*k]).abs() > 1e-5)
                {
                    return Err(value_error("The conical boundary does not match the selected cardinal setup."));
                }
                let span = (edge.last - edge.first).abs();
                let coordinate = location[axial];
                match circles
                    .iter_mut()
                    .find(|item| (item[0] - coordinate).abs() <= 1e-5 && (item[1] - circle_radius).abs() <= 1e-5)
                {
                    None => circles.push([coordinate, circle_radius, span]),
                    Some(group) => group[2] += span,
                }
            }
            if circles.len() != 2 || circles.iter().any(|item| (item[2] - 2.0 * std::f64::consts::PI).abs() > 1e-5) {
                return Err(value_error(
                    "The conical surface requires two complete circular boundaries. Its machining region requires engineering review.",
                ));
            }
            let sorted = py_sorted_by_key(circles.clone(), |item| PyFloat(-item[1]), false);
            let (base_coordinate, base_radius) = (sorted[0][0], sorted[0][1]);
            let (top_coordinate, top_radius) = (sorted[1][0], sorted[1][1]);
            if base_radius.min(top_radius) <= 0.0 || (top_coordinate - base_coordinate).abs() <= 1e-8 {
                return Err(value_error(
                    "The conical surface has invalid section dimensions. Its machining region requires engineering review.",
                ));
            }
            let selector =
                format!("{}{}", if top_coordinate > base_coordinate { ">" } else { "<" }, keys[axial].to_uppercase());
            let (origin, x_dir, y_dir, z_dir) = crate::milling_setup_frame::setup_plane(&selector)?;
            let plane: Frame = [origin, x_dir, y_dir, z_dir];
            let mut base_point = center_point;
            base_point[axial] = base_coordinate;
            let mut top_point = center_point;
            top_point[axial] = top_coordinate;
            let local = |p: &Vec3| -> Vec3 {
                let d = [p[0] - plane[0][0], p[1] - plane[0][1], p[2] - plane[0][2]];
                [dot3(&d, &plane[1]), dot3(&d, &plane[2]), dot3(&d, &plane[3])]
            };
            let local_center = local(&base_point);
            let base_z = local_center[2];
            let top_z = local(&top_point)[2];
            // All material above the base plane must be in the frustum: a 2D (r, z) test of the boundary points.
            let inside = _cone_profile(base_z, base_radius, top_z, top_radius);
            if _raised_outside(shape, base_z, (local_center[0], local_center[1]), &inside, Some(&plane))? {
                return Err(value_error(
                    "Other material creates an overhang or a separate machining region. The complete face loft strategy requires engineering review.",
                ));
            }
            feature.insert("type".into(), json!("loft"));
            feature.insert("face_selector".into(), json!(selector));
            feature.insert("extent".into(), json!(if selector == ">Z" { "whole_top" } else { "whole_face" }));
            feature.insert(
                "cone_reference".into(),
                json!({"center": xyz(&center), "axis": xyz(&direction),
                       "major_diameter": num_f(2.0 * base_radius), "depth": num_f(top_z - base_z)}),
            );
            let profiles: Vec<Value> = [(base_point, base_radius), (top_point, top_radius)]
                .iter()
                .map(|(point, radius)| {
                    let mut profile = JsonMap::new();
                    profile.insert("type".into(), json!("circle"));
                    profile.insert("diameter_mm".into(), num_f(2.0 * radius));
                    if selector == ">Z" {
                        profile.insert("z_mm".into(), num_f(point[2]));
                        profile.insert("cx_mm".into(), num_f(point[0]));
                        profile.insert("cy_mm".into(), num_f(point[1]));
                    } else {
                        profile.insert("center_mm".into(), xyz(point));
                    }
                    Value::Object(profile)
                })
                .collect();
            feature.insert("profiles".into(), Value::Array(profiles));
            Ok(true)
        })();
        match result {
            Ok(false) => continue,
            Ok(true) => {}
            Err(error) => {
                feature.insert("type".into(), json!("surface_unavailable"));
                feature.insert("unavailable_reason".into(), json!(error.message()));
            }
        }
        features.push(Value::Object(feature));
    }
    Ok(features)
}

// py: backend/app/services/milling_surface_extraction.py::external_cone_record @ 95b1b6adbdd8
pub fn external_cone_record(record: &Value, surfaces: &[Value]) -> bool {
    if !is_dict(record) || get(record, "source") != &json!("conical_surface") {
        return false;
    }
    let keys = ["x", "y", "z"];
    let index = |v: &Value, key: &str| -> ScResult<Value> {
        match v {
            Value::Object(map) => map.get(key).cloned().ok_or_else(|| ScError::key_error(py_repr(&json!(key)))),
            _ => Err(ScError::type_error("object is not subscriptable")),
        }
    };
    let result: ScResult<bool> = (|| {
        let center = index(record, "center")?;
        let axis = index(record, "axis")?;
        let mut vector = [0.0; 3];
        for (i, key) in keys.iter().enumerate() {
            vector[i] = py_float(&index(&axis, key)?)?;
        }
        let norm = (0.0 + vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt();
        if !norm.is_finite() || norm <= 0.0 {
            return Ok(false);
        }
        for surface in surfaces {
            let reference = get(surface, "cone_reference");
            if !truthy(reference) {
                continue;
            }
            let reference_axis = index(reference, "axis")?;
            let mut total = 0.0;
            for (i, key) in keys.iter().enumerate() {
                total += vector[i] * py_float(&index(&reference_axis, key)?)?;
            }
            let aligned = total.abs() / norm;
            if aligned >= 1.0 - 1e-8 {
                let reference_center = index(reference, "center")?;
                let mut same = true;
                for key in keys {
                    if (py_float(&index(&center, key)?)? - py_float(&index(&reference_center, key)?)?).abs() > 1e-5 {
                        same = false;
                        break;
                    }
                }
                if same
                    && (py_float(&index(record, "major_diameter")?)?
                        - py_float(&index(reference, "major_diameter")?)?)
                        .abs()
                        <= 0.001
                    && (py_float(&index(record, "depth")?)? - py_float(&index(reference, "depth")?)?).abs() <= 0.001
                {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    })();
    match result {
        Ok(found) => found,
        // (KeyError, TypeError, ValueError, OverflowError)
        Err(_) => false,
    }
}

// py: backend/app/services/milling_surface_extraction.py::surface_candidates_present @ c18d0acb7c41
pub fn surface_candidates_present(geometry: &Value) -> bool {
    let derived = get(geometry, "derived_features");
    let empty = json!({});
    let derived = if is_dict(derived) { derived } else { &empty };
    ["spherical_face_count", "conical_face_count"]
        .iter()
        .any(|key| truthy(get(geometry, key)) || truthy(get(derived, key)))
}

const _SHAPES_SIZE: usize = 2;
thread_local! {
    /// The Python module cache `_SHAPES` (one process, one thread): one cache for each thread, so no OCCT shape
    /// crosses threads (`TopoDS_Shape` holds a raw pointer and is not `Send`).
    static _SHAPES: RefCell<IndexMap<Vec<String>, (CqShape, String)>> = RefCell::new(IndexMap::new());
}

/// Drop any thread-local `CqShape` (and lazy boundary meshes) cached on the current thread so idle
/// `spawn_blocking` threads never retain shapes across background jobs.
pub fn clear_kept_shapes_cache() {
    _SHAPES.with(|cell| cell.borrow_mut().clear());
}

// py: backend/app/services/milling_surface_extraction.py::_kept_shape @ 956ed53dc8fa
pub fn _kept_shape(source: &[String]) -> Option<(CqShape, String)> {
    _SHAPES.with(|cell| {
        let mut shapes = cell.borrow_mut();
        let key = source.to_vec();
        if let Some(found) = shapes.shift_remove(&key) {
            shapes.insert(key, found.clone());
            return Some(found);
        }
        None
    })
}

/// Keep a shape read by Python (`registered_part_shape` reads the private store): `_SHAPES[source] = found`.
pub fn keep_shape(source: &[String], found: (CqShape, String)) {
    _SHAPES.with(|cell| {
        let mut shapes = cell.borrow_mut();
        shapes.insert(source.to_vec(), found);
        if shapes.len() > _SHAPES_SIZE {
            shapes.shift_remove_index(0);
        }
    })
}

/// The two file reads of `registered_part_shape`, which Python gives (values only).
#[derive(Clone)]
pub struct StepReads {
    /// `private_storage.get_private_artifact(key, local_root=storage_root)`: `(key, storage_root)` -> the bytes. An
    /// error is one of `PRIVATE_STORAGE_ERRORS` (the shape is None).
    pub private_artifact: Rc<dyn Fn(&str, &str) -> ScResult<Vec<u8>>>,
    /// `part_step_downloads.part_step_contents({"file_key", "step_sha256"}, str(node_id))` -> the bytes of the part's
    /// own STEP export. An error is any exception (the shape is None).
    pub part_step_contents: Rc<dyn Fn(&Value, &str) -> ScResult<Vec<u8>>>,
}

thread_local! {
    /// The reads of the running entry call (`milling_program.build_program` sets them from `BuildProgramArgs`). The
    /// plan builder (A) calls `registered_part_shape` with no reads argument, as Python calls the module functions.
    static STEP_READS: RefCell<Option<StepReads>> = RefCell::new(None);
}

/// Run `body` with `reads` as the reads of `registered_part_shape`; the reads before it come back after it.
pub fn with_step_reads<T>(reads: Option<StepReads>, body: impl FnOnce() -> T) -> T {
    struct Restore(Option<StepReads>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let previous = self.0.take();
            STEP_READS.with(|cell| *cell.borrow_mut() = previous);
        }
    }
    let previous = STEP_READS.with(|cell| std::mem::replace(&mut *cell.borrow_mut(), reads));
    let _restore = Restore(previous);
    body()
}

/// Best-effort read of an isolated single-part STEP export for an assembly node via the active
/// thread-local `StepReads::part_step_contents`. Returns `None` if no `StepReads` is installed or
/// the isolated part export is unavailable.
pub fn try_part_step_contents(geometry: &Value, node_id: &str) -> Option<Vec<u8>> {
    let reads = STEP_READS.with(|cell| cell.borrow().clone())?;
    let file_key = get(geometry, "file_key");
    if !truthy(file_key) {
        return None;
    }
    let facts = json!({
        "file_key": file_key.clone(),
        "step_sha256": get(geometry, "step_sha256").clone(),
    });
    (reads.part_step_contents)(&facts, node_id).ok().filter(|b| !b.is_empty())
}

/// `PurePosixPath(key).parts`: the parts of a POSIX path ("/" is a part of an absolute path; "" and "." are no part).
fn posix_parts(key: &str) -> Vec<String> {
    let mut parts = vec![];
    if key.starts_with('/') {
        parts.push("/".to_string());
    }
    parts.extend(key.split('/').filter(|part| !part.is_empty() && *part != ".").map(str::to_string));
    parts
}

/// `PurePosixPath(key).suffix`: the last dot part of the name ("" for a name that starts or ends with the dot).
fn posix_suffix(key: &str) -> String {
    let name = posix_parts(key).into_iter().filter(|part| part != "/").last().unwrap_or_default();
    match name.rfind('.') {
        Some(index) if index > 0 && index < name.len() - 1 => name[index..].to_string(),
        _ => String::new(),
    }
}

// py: backend/app/services/milling_surface_extraction.py::registered_part_shape @ 7fdff798d17d
/// (the part's one solid read from its registered STEP file, a key of that source), or None. The last few shapes
/// stay in memory: the price and the review of one part build its plan several times.
/// The two file reads are the closures of `StepReads` (`with_step_reads`); with no reads set, a read is a panic.
pub fn registered_part_shape(geometry: &Value, storage_root: &str, node_id: Option<&str>) -> Option<(CqShape, String)> {
    let reads = STEP_READS.with(|cell| cell.borrow().clone());
    let reads = || reads.clone().expect("registered_part_shape: no StepReads (Python gives the file reads)");
    let node = node_id.filter(|node| !node.is_empty());
    // A whole assembly cannot supply another part's surface geometry.
    let first = |a: &str, b: &str| -> Value {
        let value = get(geometry, a);
        if truthy(value) { value.clone() } else { get(geometry, b).clone() }
    };
    let mut key = if node.is_some() { get(geometry, "node_step_file_key").clone() } else { first("file_key", "storage_key") };
    let mut contents: Option<Vec<u8>> = None;
    let mut source: Option<Vec<String>> = None;
    if !truthy(&key) {
        if let Some(node) = node {
            // The only part of a single-part file has no separate node STEP file.
            if !crate::step_sorter_parts::is_multi_part(geometry) {
                key = first("file_key", "storage_key");
            } else if truthy(get(geometry, "file_key")) {
                let found = vec![
                    "part".to_string(),
                    py_str(get(geometry, "file_key")),
                    py_str(get(geometry, "step_sha256")),
                    node.to_string(),
                ];
                if let Some(kept) = _kept_shape(&found) {
                    return Some(kept);
                }
                source = Some(found);
                // A part of an assembly: the exact export of that part, the one that the classifier and the lathe CAM
                // read (d2o#1313). Without it every cone of the part was an unresolved surface.
                let facts = json!({"file_key": get(geometry, "file_key").clone(), "step_sha256": get(geometry, "step_sha256").clone()});
                match (reads().part_step_contents)(&facts, node) {
                    Ok(bytes) => contents = Some(bytes),
                    // a missing or changed source keeps the unresolved surface
                    Err(_) => return None,
                }
                key = json!("part.step");
            }
        }
    }
    if !truthy(&key) {
        return None;
    }
    let key = py_str(&key);
    let parts = posix_parts(&key);
    let suffix = posix_suffix(&key).to_lowercase();
    if key.starts_with('/')
        || key.contains('\\')
        || key.contains(':')
        || parts.iter().any(|part| part == "..")
        || !(suffix == ".step" || suffix == ".stp")
    {
        return None;
    }
    let source = source.unwrap_or_else(|| vec!["file".to_string(), key.clone(), py_str(get(geometry, "step_sha256"))]);
    if let Some(kept) = _kept_shape(&source) {
        return Some(kept);
    }
    // The STEP file is in the private store (R2 in production, `storage_root` without R2).
    let contents = match contents {
        Some(contents) => contents,
        None => match (reads().private_artifact)(&key, storage_root) {
            Ok(bytes) => bytes,
            // PRIVATE_STORAGE_ERRORS
            Err(_) => return None,
        },
    };
    // `importers.importStep(path).val()`; an unreadable source has no surface geometry.
    let shape = match import_step(&contents, &suffix) {
        Ok(shape) => shape,
        Err(_) => return None,
    };
    match shape.solids_count() {
        Ok(1) => {}
        _ => return None,
    }
    let found = (shape, source.join("|"));
    keep_shape(&source, found.clone());
    Some(found)
}

/// cadquery `importers.importStep(path).val()`: the first shape of the STEP reader (one shape for each root).
fn import_step(contents: &[u8], suffix: &str) -> ScResult<CqShape> {
    #[cfg(feature = "solidcore")]
    return occt_impl::import_step(contents, suffix);
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: cadquery importers.importStep(path).val() (STEPControl_Reader)"));
}

// py: backend/app/services/milling_surface_extraction.py::registered_surface_features @ fae91763fe2f
pub fn registered_surface_features(geometry: &Value, storage_root: &str, node_id: Option<&str>) -> Vec<Value> {
    let derived = get(geometry, "derived_features");
    let empty = json!({});
    let derived = if is_dict(derived) { derived } else { &empty };
    let missing: Vec<Value> = ["spherical", "conical"]
        .iter()
        .filter(|kind| {
            let key = format!("{kind}_face_count");
            truthy(get(geometry, &key)) || truthy(get(derived, &key))
        })
        .map(|kind| {
            json!({"id": format!("unresolved-{kind}-surface"), "schema_version": "milling_surface/v1",
                   "type": "surface_unavailable", "confidence": "inferred",
                   "unavailable_reason": format!("The {kind} surface parameters are unavailable. D2O must prepare the machining geometry for this surface.")})
        })
        .collect();
    let expected = !missing.is_empty();
    let found = match registered_part_shape(geometry, storage_root, node_id) {
        Some(found) => found,
        None => return if expected { missing } else { vec![] },
    };
    let result: ScResult<Vec<Value>> = (|| {
        let mut shape = found.0.clone();
        if truthy(get(geometry, "machining_frame")) {
            // The plan, the stock and the setups use the machining frame (#683): the domes and cones too (#1622).
            shape = crate::machining_frame::rotated_shape(&shape, &rotation_rows(get(geometry, "machining_frame"))?)?;
        }
        let mut features = spherical_cap_features(&shape)?;
        features.extend(conical_frustum_features(&shape)?);
        Ok(features)
    })();
    match result {
        Ok(features) => features,
        Err(_) => {
            if expected {
                missing
            } else {
                vec![]
            }
        }
    }
}

/// The OCCT reads of `CqShape` and `CqFace`: the sc-occ calls that cadquery and OCP make (feature `occt`).
#[cfg(feature = "solidcore")]
pub mod occt_impl {
    use super::{CqEdgeInfo, CqFace, CqShape, Vec3};
    use crate::shared::prelude::*;
    use d2cnc_cad::sc_occ as so;
    use so::BRep::BRep_Tool;
    use so::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
    use so::BRepBndLib::brepbndlib;
    use so::BRepMesh::BRepMesh_IncrementalMesh;
    use so::BRepTools::breptools;
    use so::Bnd::Bnd_Box;
    use so::GeomAbs::{GeomAbs_CurveType, GeomAbs_SurfaceType};
    use so::TopAbs::{TopAbs_Orientation, TopAbs_ShapeEnum};
    use so::TopExp::topexp;
    use so::TopLoc::TopLoc_Location;
    use so::TopTools::TopTools_IndexedMapOfShape;
    use so::TopoDS::TopoDS_Shape;
    use so::gp::{gp_Dir, gp_Pnt};

    /// An OCCT error (OCP raises `Standard_Failure`).
    pub fn occ<T>(result: so::OccResult<T>) -> ScResult<T> {
        result.map_err(|so::OccError::Runtime(message)| ScError::custom("Standard_Failure", message))
    }

    /// cadquery `shapetype`: a null shape is a ValueError.
    pub fn wrapped(shape: &Option<TopoDS_Shape>) -> ScResult<&TopoDS_Shape> {
        match shape {
            Some(found) if !found.IsNull() => Ok(found),
            _ => Err(ScError::value_error("Null TopoDS_Shape object")),
        }
    }

    pub fn pnt(point: &gp_Pnt) -> Vec3 {
        [point.X(), point.Y(), point.Z()]
    }

    pub fn dir(direction: &gp_Dir) -> Vec3 {
        [direction.X(), direction.Y(), direction.Z()]
    }

    /// cadquery `Shape._entities(kind)`: `TopExp.MapShapes_s` into a `TopTools_IndexedMapOfShape` (unique, map order).
    pub fn entities(shape: &TopoDS_Shape, kind: TopAbs_ShapeEnum) -> ScResult<Vec<TopoDS_Shape>> {
        let mut map = TopTools_IndexedMapOfShape::new();
        occ(topexp::MapShapes(shape, kind, &mut map))?;
        (1..=map.Extent()).map(|index| occ(map.FindKey(index))).collect()
    }

    /// cadquery `geom_LUT_FACE`.
    pub fn surface_name(kind: GeomAbs_SurfaceType) -> &'static str {
        match kind {
            GeomAbs_SurfaceType::GeomAbs_Plane => "PLANE",
            GeomAbs_SurfaceType::GeomAbs_Cylinder => "CYLINDER",
            GeomAbs_SurfaceType::GeomAbs_Cone => "CONE",
            GeomAbs_SurfaceType::GeomAbs_Sphere => "SPHERE",
            GeomAbs_SurfaceType::GeomAbs_Torus => "TORUS",
            GeomAbs_SurfaceType::GeomAbs_BezierSurface => "BEZIER",
            GeomAbs_SurfaceType::GeomAbs_BSplineSurface => "BSPLINE",
            GeomAbs_SurfaceType::GeomAbs_SurfaceOfRevolution => "REVOLUTION",
            GeomAbs_SurfaceType::GeomAbs_SurfaceOfExtrusion => "EXTRUSION",
            GeomAbs_SurfaceType::GeomAbs_OffsetSurface => "OFFSET",
            GeomAbs_SurfaceType::GeomAbs_OtherSurface => "OTHER",
        }
    }

    /// cadquery `geom_LUT_EDGE`.
    pub fn curve_name(kind: GeomAbs_CurveType) -> &'static str {
        match kind {
            GeomAbs_CurveType::GeomAbs_Line => "LINE",
            GeomAbs_CurveType::GeomAbs_Circle => "CIRCLE",
            GeomAbs_CurveType::GeomAbs_Ellipse => "ELLIPSE",
            GeomAbs_CurveType::GeomAbs_Hyperbola => "HYPERBOLA",
            GeomAbs_CurveType::GeomAbs_Parabola => "PARABOLA",
            GeomAbs_CurveType::GeomAbs_BezierCurve => "BEZIER",
            GeomAbs_CurveType::GeomAbs_BSplineCurve => "BSPLINE",
            GeomAbs_CurveType::GeomAbs_OffsetCurve => "OFFSET",
            GeomAbs_CurveType::GeomAbs_OtherCurve => "OTHER",
        }
    }

    /// cadquery `Face.geomType()` of a face shape.
    pub fn face_type(face: &TopoDS_Shape) -> ScResult<String> {
        Ok(surface_name(occ(BRepAdaptor_Surface::new(face))?.GetType()).to_string())
    }

    /// cadquery `BoundBox._fromTopoDS(shape, optimal=True)`: `BRepBndLib.AddOptimal_s(shape, box)` (triangulation
    /// on, shape tolerance off), then `box.Get()`.
    pub fn shape_box(shape: &TopoDS_Shape) -> ScResult<[f64; 6]> {
        let mut found = Bnd_Box::new();
        occ(brepbndlib::AddOptimal(shape, &mut found))?;
        let (xmin, ymin, zmin, xmax, ymax, zmax) = occ(found.Get())?;
        Ok([xmin, ymin, zmin, xmax, ymax, zmax])
    }

    /// `BRepTools.OuterWire_s(face)`.
    pub fn outer_wire(face: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
        occ(breptools::OuterWire(face))
    }

    /// `BRep_Tool.Triangulation_s(face, location)` with the nodes moved by `location.Transformation()` and the
    /// triangles (`Triangle(i).Get()`, from 1); None when the face has no triangulation.
    pub fn face_triangulation(face: &TopoDS_Shape) -> ScResult<Option<(Vec<Vec3>, Vec<(i64, i64, i64)>)>> {
        let mut location = TopLoc_Location::new();
        let Some(mesh) = occ(BRep_Tool::Triangulation(face, &mut location))? else {
            return Ok(None);
        };
        let moved = location.Transformation();
        let mut nodes = Vec::with_capacity(mesh.NbNodes().max(0) as usize);
        for index in 1..=mesh.NbNodes() {
            nodes.push(pnt(&occ(mesh.Node(index))?.Transformed(&moved)));
        }
        let mut triangles = Vec::with_capacity(mesh.NbTriangles().max(0) as usize);
        for index in 1..=mesh.NbTriangles() {
            let (a, b, c) = occ(mesh.Triangle(index))?;
            triangles.push((a as i64, b as i64, c as i64));
        }
        Ok(Some((nodes, triangles)))
    }

    pub fn faces(shape: &CqShape) -> ScResult<Vec<CqFace>> {
        Ok(entities(wrapped(&shape.wrapped)?, TopAbs_ShapeEnum::TopAbs_FACE)?
            .into_iter()
            .map(|face| CqFace { wrapped: Some(face) })
            .collect())
    }

    pub fn solids_count(shape: &CqShape) -> ScResult<usize> {
        Ok(entities(wrapped(&shape.wrapped)?, TopAbs_ShapeEnum::TopAbs_SOLID)?.len())
    }

    pub fn bounding_box(shape: &CqShape) -> ScResult<[f64; 6]> {
        shape_box(wrapped(&shape.wrapped)?)
    }

    /// cadquery `importers.importStep(path).val()`: `Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")`,
    /// `STEPControl_Reader::ReadBytes` (not `IFSelect_RetDone`: ValueError), each root transferred, then the first
    /// shape (`Shape.cast` keeps the shape; no shape: IndexError). Parsed strictly in memory without temp files.
    pub fn import_step(contents: &[u8], _suffix: &str) -> ScResult<CqShape> {
        // Zero-copy Layer 2 fast path: reuse DocumentCache + MfgModelCache without re-parsing STEP!
        if let Some((shape, _model)) = crate::mfg_model_bridge::try_shape_from_step_bytes_zero_copy(contents, None) {
            if !shape.IsNull() {
                return Ok(CqShape { wrapped: Some(shape), ..Default::default() });
            }
        }
        use so::IFSelect::IFSelect_RetDone;
        use so::Interface::Interface_Static;
        use so::STEPControl::STEPControl_Reader;
        occ(Interface_Static::SetCVal("xstep.cascade.unit", "MM"))?;
        let mut reader = STEPControl_Reader::new();
        if occ(reader.ReadBytes(contents))? != IFSelect_RetDone {
            return Err(ScError::value_error("STEP File could not be loaded"));
        }
        occ(reader.TransferRoots())?;
        if reader.NbShapes() < 1 {
            return Err(ScError::index_error("list index out of range"));
        }
        let shape = occ(reader.Shape(1))?;
        Ok(CqShape { wrapped: Some(shape), ..Default::default() })
    }

    /// `BoundBox.xlen`, `.ylen`, `.zlen`: `xmax - xmin` and so on.
    pub fn bounding_box_lengths(shape: &CqShape) -> ScResult<Vec3> {
        let [xmin, ymin, zmin, xmax, ymax, zmax] = bounding_box(shape)?;
        Ok([xmax - xmin, ymax - ymin, zmax - zmin])
    }

    /// `Bnd_Box()`, `BRepBndLib.Add_s(shape, box, False)`: (CornerMin, CornerMax) (`Get` gives the same corners).
    pub fn fast_box(shape: &CqShape) -> ScResult<(Vec3, Vec3)> {
        let mut found = Bnd_Box::new();
        occ(brepbndlib::Add_with(wrapped(&shape.wrapped)?, &mut found, false))?;
        let (xmin, ymin, zmin, xmax, ymax, zmax) = occ(found.Get())?;
        Ok(([xmin, ymin, zmin], [xmax, ymax, zmax]))
    }

    /// `BRepMesh_IncrementalMesh(shape, deflection, False, angle, True)` (the constructor meshes the shape).
    pub fn mesh(shape: &CqShape, deflection: f64, angle: f64) -> ScResult<()> {
        occ(BRepMesh_IncrementalMesh::new(wrapped(&shape.wrapped)?, deflection, false, angle, true))?;
        Ok(())
    }

    pub fn face_geom_type(face: &CqFace) -> ScResult<String> {
        face_type(wrapped(&face.wrapped)?)
    }

    pub fn sphere_radius(face: &CqFace) -> ScResult<f64> {
        Ok(occ(occ(BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?.Sphere())?.Radius())
    }

    pub fn torus_radii(face: &CqFace) -> ScResult<(f64, f64)> {
        let torus = occ(occ(BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?.Torus())?;
        Ok((torus.MajorRadius(), torus.MinorRadius()))
    }

    pub fn torus_axis(face: &CqFace) -> ScResult<(Vec3, Vec3)> {
        let torus = occ(occ(BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?.Torus())?;
        let axis = torus.Axis();
        Ok((pnt(&axis.Location()), dir(&axis.Direction())))
    }

    /// `face._geomAdaptor().Sphere()` (`BRep_Tool.Surface_s(face)`, the surface with the face location): the
    /// adaptor of the face gives the same located sphere.
    pub fn geom_sphere(face: &CqFace) -> ScResult<(Vec3, f64)> {
        let sphere = occ(occ(BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?.Sphere())?;
        Ok((pnt(&sphere.Location()), sphere.Radius()))
    }

    /// `face._geomAdaptor().Cone()`: (Location, Axis().Direction()), the same located cone as `geom_sphere`.
    pub fn geom_cone(face: &CqFace) -> ScResult<(Vec3, Vec3)> {
        let cone = occ(occ(BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?.Cone())?;
        Ok((pnt(&cone.Location()), dir(&cone.Axis().Direction())))
    }

    /// `BRepAdaptor_Surface(face).Direction()` when `GetType() == GeomAbs_SurfaceOfExtrusion`.
    pub fn extrusion_direction(face: &CqFace) -> ScResult<Option<Vec3>> {
        let adaptor = occ(BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?;
        if adaptor.GetType() == GeomAbs_SurfaceType::GeomAbs_SurfaceOfExtrusion {
            Ok(Some(dir(&occ(adaptor.Direction())?)))
        } else {
            Ok(None)
        }
    }

    pub fn reversed(face: &CqFace) -> ScResult<bool> {
        Ok(wrapped(&face.wrapped)?.Orientation() == TopAbs_Orientation::TopAbs_REVERSED)
    }

    /// `face.outerWire().Edges()` (cadquery leaves out the degenerated edges) and what the checks read of each.
    pub fn outer_wire_edges(face: &CqFace) -> ScResult<Vec<CqEdgeInfo>> {
        let shape = wrapped(&face.wrapped)?;
        let wire = outer_wire(shape)?;
        let mut found = vec![];
        for edge in entities(&wire, TopAbs_ShapeEnum::TopAbs_EDGE)? {
            let degenerated = occ(BRep_Tool::Degenerated(&edge))?;
            if degenerated {
                continue;
            }
            let curve = occ(BRepAdaptor_Curve::new(&edge))?;
            let kind = curve.GetType();
            let circle = if kind == GeomAbs_CurveType::GeomAbs_Circle {
                let circle = occ(curve.Circle())?;
                Some((pnt(&circle.Location()), dir(&circle.Axis().Direction()), circle.Radius()))
            } else {
                None
            };
            found.push(CqEdgeInfo {
                degenerated,
                closed_on_face: occ(BRep_Tool::IsClosed(&edge, shape))?,
                geom_type: curve_name(kind).to_string(),
                circle,
                first: curve.FirstParameter(),
                last: curve.LastParameter(),
            });
        }
        Ok(found)
    }

    pub fn wire_count(face: &CqFace) -> ScResult<usize> {
        Ok(entities(wrapped(&face.wrapped)?, TopAbs_ShapeEnum::TopAbs_WIRE)?.len())
    }

    pub fn uv_bounds(face: &CqFace) -> ScResult<(f64, f64, f64, f64)> {
        occ(breptools::UVBounds(wrapped(&face.wrapped)?))
    }

    /// `face._geomAdaptor().Value(u, v)`: evaluate in the same `BRepAdaptor_Surface` UV space as `uv_bounds()`.
    pub fn surface_value(face: &CqFace, u: f64, v: f64) -> ScResult<Vec3> {
        let adaptor = occ(BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?;
        Ok(pnt(&occ(adaptor.Value(u, v))?))
    }

    pub fn triangulation(face: &CqFace) -> ScResult<Option<(Vec<Vec3>, Vec<(i64, i64, i64)>)>> {
        face_triangulation(wrapped(&face.wrapped)?)
    }

    /// cadquery `Face.normalAt(locationVector)`: `GeomAPI_ProjectPointOnSurf(point, face._geomAdaptor())`,
    /// `LowerDistanceParameters()`, then `BRepGProp_Face(face).Normal(u, v, p, vn)` and `Vector(vn).normalized()`
    /// (`gp_Vec.Normalized()`: an OCCT error for a zero vector).
    pub fn normal_at(face: &CqFace, point: Vec3) -> ScResult<Vec3> {
        use so::BRepGProp::BRepGProp_Face;
        use so::GeomAPI::GeomAPI_ProjectPointOnSurf;
        use so::gp::gp_Vec;
        let shape = wrapped(&face.wrapped)?;
        let surface = occ(BRep_Tool::Surface(shape))?;
        let projector = occ(GeomAPI_ProjectPointOnSurf::new(&gp_Pnt::new(point[0], point[1], point[2]), &surface))?;
        let (u, v) = occ(projector.LowerDistanceParameters())?;
        let (mut found, mut normal) = (gp_Pnt::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0));
        occ(occ(BRepGProp_Face::new(shape))?.Normal(u, v, &mut found, &mut normal))?;
        occ(normal.Normalize())?;
        Ok([normal.X(), normal.Y(), normal.Z()])
    }

    pub fn normal_at_uv(face: &CqFace, u: f64, v: f64) -> ScResult<(Vec3, Vec3)> {
        use so::BRepGProp::BRepGProp_Face;
        use so::gp::gp_Vec;
        let shape = wrapped(&face.wrapped)?;
        let (mut found, mut normal) = (gp_Pnt::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0));
        occ(occ(BRepGProp_Face::new(shape))?.Normal(u, v, &mut found, &mut normal))?;
        occ(normal.Normalize())?;
        Ok((pnt(&found), [normal.X(), normal.Y(), normal.Z()]))
    }
}
