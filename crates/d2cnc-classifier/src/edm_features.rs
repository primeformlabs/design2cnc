//! EDM features: the work of a part that milling and turning cannot do (step-classifier#91, d2o#802).

use std::collections::{BTreeSet, VecDeque};
use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE};
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::TopTools_IndexedDataMapOfShapeListOfShape;
use sc_occ::TopoDS::topods;
use sc_py::{
    py_format, py_max_by_key, py_min_by_key, py_mod_f64, py_round, py_round0, py_sorted_by_key,
    py_sum_f64, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::mesh2d::{part_mesh, PartMesh};
use crate::models::{EdgeFeature, FaceFeature, StepGeometry};
use crate::rest_material::{detect_rest_levels, rest_places, REST_VERSION};
use crate::spin_test::_angular_repeat_count;

pub const CAPABILITY: &str = "edm_features_v1";
pub const EDM_FEATURES_VERSION: &str = "edm_features/v5";
pub const BLOCK_VERSION: i64 = 1;

// Geometric tolerances of the B-rep (not machine or tool values).
const _ANGLE_TOLERANCE: f64 = 1e-4;
const _CONCAVE_MIN_DEG: f64 = 180.5;
const _FLAT_CORNER_DEG: f64 = 170.0;
const _SPAN_TOLERANCE: f64 = 1e-2;
const _MATCH_MM: f64 = 0.01;

pub const WIRE_EDM: &str = "wire_edm";
pub const SINKER_EDM: &str = "sinker_edm";
pub const SINKER_MOULD_CAVITY_KIND: &str = "deep_mould_cavity";
pub const SINKER_BLIND_UNDERCUT_KIND: &str = "blind_undercut";
pub const SINKER_OVERFLOW_GROOVE_KIND: &str = "narrow_overflow_groove";

pub const END_MILL: &str = "end_mill";
pub const BALL_END_MILL: &str = "ball_end_mill";
pub const DRILL: &str = "drill_bit";

const CONDUCTIVE_FAMILIES: &[&str] = &[
    "steel",
    "mild_steel",
    "carbon_steel",
    "alloy_steel",
    "mould_steel",
    "mold_steel",
    "stainless",
    "stainless_steel",
    "aluminum",
    "aluminium",
    "magnesium",
    "brass",
    "copper",
    "bronze",
    "tool_steel",
    "spring_steel",
    "titanium",
    "gi",
    "galvanized",
    "galvanized_steel",
    "cast_iron",
    "nickel",
    "inconel",
    "zinc",
];

const NON_CONDUCTIVE_TOKENS: &[&str] = &[
    "plastic",
    "plastics",
    "polymer",
    "composite",
    "ceramic",
    "wood",
    "rubber",
    "elastomer",
    "silicone",
    "glass",
    "fiberglass",
    "resin",
    "epoxy",
    "carbon_fiber",
    "fr4",
    "fr_4",
    "g10",
    "g_10",
    "ptfe",
    "teflon",
    "pom",
    "delrin",
    "acetal",
    "nylon",
    "pa6",
    "pa66",
    "pa12",
    "abs",
    "pla",
    "petg",
    "pc",
    "polycarbonate",
    "peek",
    "pei",
    "ultem",
    "pmma",
    "acrylic",
    "pvc",
    "pp",
    "pe",
    "hdpe",
    "ldpe",
    "uhmw",
    "uhmwpe",
    "pps",
    "pbt",
    "pet",
    "ps",
    "hips",
    "tpu",
    "bakelite",
    "phenolic",
    "garolite",
];

const CONDUCTIVE_GRADE_PREFIXES: &[&str] = &[
    "1.2316",
    "1.2344",
    "1.2738",
    "1.2083",
    "1.2379",
    "1.2510",
    "p20",
    "h13",
    "d2",
    "s7",
    "o1",
    "a2",
    "m2",
    "nak80",
    "stavax",
    "ss304",
    "ss316",
    "304",
    "316",
    "420",
    "410",
    "17_4",
    "1045",
    "1018",
    "4140",
    "4340",
    "en8",
    "en19",
    "en24",
    "a36",
    "s235",
    "s355",
    "al6061",
    "al7075",
    "6061",
    "7075",
    "5052",
    "2024",
    "c360",
    "c110",
    "cw614",
    "ti_6al",
    "grade_5",
    "inconel",
];

fn normalize_material_token(raw: &str) -> String {
    raw.trim()
        .to_ascii_lowercase()
        .replace('-', "_")
        .replace(' ', "_")
}

fn matches_non_conductive(token: &str) -> bool {
    if token.is_empty() {
        return false;
    }
    NON_CONDUCTIVE_TOKENS.iter().any(|&nc| {
        token == nc
            || token.starts_with(&format!("{nc}_"))
            || token.starts_with(&format!("{nc}("))
            || token.contains(&format!("_{nc}_"))
            || token.ends_with(&format!("_{nc}"))
    })
}

fn matches_conductive_grade(token: &str) -> bool {
    if token.is_empty() {
        return false;
    }
    CONDUCTIVE_GRADE_PREFIXES.iter().any(|&g| {
        token == g
            || token.starts_with(&format!("{g}_"))
            || token.starts_with(&format!("{g}("))
            || token.starts_with(g)
    })
}

/// Whether a material is electrically conductive (eligible for Wire/Sinker EDM).
/// Returns `true` when both family and grade are absent/empty (geometry-only classification
/// prior to material selection), and strictly `false` for non-conductive plastics/composites
/// (`FR-4`, `PTFE`, `POM`, `Nylon`, etc.).
pub fn is_conductive_material(
    material_family: Option<&str>,
    material_grade: Option<&str>,
) -> bool {
    let fam = material_family.map(normalize_material_token).unwrap_or_default();
    let grade = material_grade.map(normalize_material_token).unwrap_or_default();
    if matches_non_conductive(&fam) || matches_non_conductive(&grade) {
        return false;
    }
    if fam.is_empty() && grade.is_empty() {
        return true;
    }
    if !fam.is_empty() && CONDUCTIVE_FAMILIES.contains(&fam.as_str()) {
        return true;
    }
    if !grade.is_empty()
        && (CONDUCTIVE_FAMILIES.contains(&grade.as_str()) || matches_conductive_grade(&grade))
    {
        return true;
    }
    false
}

/// Extract optional material family & grade from a classification or feature map and test conductivity.
pub fn classification_is_conductive(classification: &JsonMap<String, Value>) -> bool {
    let mat_obj = classification.get("material").and_then(|v| v.as_object());
    let family = classification
        .get("material_family")
        .and_then(|v| v.as_str())
        .or_else(|| mat_obj.and_then(|m| m.get("family")).and_then(|v| v.as_str()))
        .or_else(|| {
            mat_obj
                .and_then(|m| m.get("material_family"))
                .and_then(|v| v.as_str())
        });
    let grade = classification
        .get("material_grade")
        .and_then(|v| v.as_str())
        .or_else(|| mat_obj.and_then(|m| m.get("grade")).and_then(|v| v.as_str()))
        .or_else(|| {
            mat_obj
                .and_then(|m| m.get("material_grade"))
                .and_then(|v| v.as_str())
        });
    is_conductive_material(family, grade)
}
pub const EXTERNAL_GEAR_TOOLS: &[&str] = &["hob", "gear_form_cutter", "gear_shaper_cutter"];
pub const INTERNAL_GEAR_TOOLS: &[&str] = &[
    "spline_broach",
    "gear_shaper_cutter",
    "internal_gear_broach",
];
pub const KEYWAY_TOOLS: &[&str] = &["keyway_broach", "slotting_tool"];
const _MIN_FACE_WIDTH_MODULES: f64 = 0.25;
pub const GAP_KINDS: &[&str] = &["narrow_slot", "deep_rib_slot", "keyway"];

#[derive(Debug, Clone)]
pub struct CornerRecord {
    pub kind: String,
    pub axis: (f64, f64, f64),
    pub radius: f64,
    pub length: f64,
    pub point: (f64, f64, f64),
    pub empty_point: (f64, f64, f64),
    pub empty_angle_deg: f64,
    pub face_ids: Vec<i64>,
    pub edge_ids: Vec<i64>,
    pub normals: Option<[(f64, f64, f64); 2]>,
    pub floor_option: Option<JsonMap<String, Value>>,
    pub open_along_axis: bool,
}

pub type CylKey = ([i64; 3], [i64; 3], i64);
pub type AxisKey = ([i64; 3], [i64; 3]);

// ---------------------------------------------------------------------------
// Vector helpers

// py: classifier/edm_features.py::_dot @ adb6cae8d702
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    py_sum_f64([a.0 * b.0, a.1 * b.1, a.2 * b.2], 0.0)
}

// py: classifier/edm_features.py::_sub @ 2a8b0a6a2c7c
pub fn _sub(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}

// py: classifier/edm_features.py::_add @ 366a17dcea6f
pub fn _add(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (a.0 + b.0, a.1 + b.1, a.2 + b.2)
}

// py: classifier/edm_features.py::_scale @ 5a0381acb138
pub fn _scale(a: (f64, f64, f64), k: f64) -> (f64, f64, f64) {
    (a.0 * k, a.1 * k, a.2 * k)
}

// py: classifier/edm_features.py::_cross @ 937628759970
pub fn _cross(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

// py: classifier/edm_features.py::_norm @ 4ef135a2a816
pub fn _norm(a: (f64, f64, f64)) -> f64 {
    _dot(a, a).sqrt()
}

// py: classifier/edm_features.py::_unit @ d2c706d12f06
pub fn _unit(a: (f64, f64, f64)) -> Option<(f64, f64, f64)> {
    let length = _norm(a);
    if length > 1e-12 {
        Some((a.0 / length, a.1 / length, a.2 / length))
    } else {
        None
    }
}

// py: classifier/edm_features.py::_canonical @ 0acb4a1b69fb
pub fn _canonical(direction: (f64, f64, f64)) -> (f64, f64, f64) {
    for value in [direction.0, direction.1, direction.2] {
        if value.abs() > 1e-9 {
            let sign = if value < 0.0 { -1.0 } else { 1.0 };
            return (
                py_round(sign * direction.0, 9) + 0.0,
                py_round(sign * direction.1, 9) + 0.0,
                py_round(sign * direction.2, 9) + 0.0,
            );
        }
    }
    direction
}

// py: classifier/edm_features.py::_parallel @ 4771ddd295a2
pub fn _parallel(a: (f64, f64, f64), b: (f64, f64, f64)) -> bool {
    _norm(_cross(a, b)) <= _ANGLE_TOLERANCE
}

// py: classifier/edm_features.py::_basis @ 7198052d8a72
pub fn _basis(direction: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64)) {
    let reference = py_min_by_key([(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)], |&v| {
        PyFloat(_dot(v, direction).abs())
    })
    .unwrap();
    let u = _unit(_cross(direction, reference)).unwrap_or((1.0, 0.0, 0.0));
    let v = _cross(direction, u);
    (u, v)
}

// py: classifier/edm_features.py::_r @ b57ea2c7b9e7
pub fn _r(value: Option<f64>, digits: i32) -> Option<f64> {
    value.map(|v| py_round(v, digits))
}

fn r_json(value: Option<f64>, digits: i32) -> Value {
    match _r(value, digits) {
        Some(v) => serde_json::json!(v),
        None => Value::Null,
    }
}

fn dir_key_bits(d: (f64, f64, f64)) -> [u64; 3] {
    let norm = |x: f64| {
        if x == 0.0 {
            0.0_f64.to_bits()
        } else {
            x.to_bits()
        }
    };
    [norm(d.0), norm(d.1), norm(d.2)]
}

// ---------------------------------------------------------------------------
// Sections, rays and the material test: 2D arithmetic on one boundary mesh (classifier.mesh2d)

pub struct _Shape<'a> {
    pub geometry: &'a StepGeometry,
    _edges: Mutex<Option<TopTools_IndexedDataMapOfShapeListOfShape>>,
    _meshes: Mutex<IndexMap<bool, Arc<PartMesh>>>,
    _sections: Mutex<IndexMap<([i64; 3], i64), Vec<(i64, Vec<(f64, f64, f64)>)>>>,
    /// The first error of `mesh`. Python raises it out of `detect_edm_geometry` (no try in the callers);
    /// the Option callers here drop it, so `detect_edm_geometry` returns it at the end.
    mesh_error: Mutex<Option<ScError>>,
}

impl<'a> _Shape<'a> {
    // py: classifier/edm_features.py::_Shape.__init__ @ e47d9a549c8f
    pub fn __init__(geometry: &'a StepGeometry) -> Self {
        Self {
            geometry,
            _edges: Mutex::new(None),
            _meshes: Mutex::new(IndexMap::new()),
            _sections: Mutex::new(IndexMap::new()),
            mesh_error: Mutex::new(None),
        }
    }

    // py: classifier/edm_features.py::_Shape.mesh @ e94498e61992
    pub fn mesh(&self, fine: bool) -> ScResult<Arc<PartMesh>> {
        let mut guard = self._meshes.lock().unwrap();
        if let Some(m) = guard.get(&fine) {
            return Ok(Arc::clone(m));
        }
        let Some(m) = part_mesh(self.geometry, fine) else {
            let exc = ScError::RuntimeError("The part has no boundary mesh.".to_string());
            let mut first = self.mesh_error.lock().unwrap();
            if first.is_none() {
                *first = Some(exc.clone());
            }
            return Err(exc);
        };
        guard.insert(fine, Arc::clone(&m));
        Ok(m)
    }

    // py: classifier/edm_features.py::_Shape.edge_points @ ca9c9acf6744
    pub fn edge_points(&self, edge_index: i64, count: usize) -> Vec<(f64, f64, f64)> {
        let mut guard = self._edges.lock().unwrap();
        if guard.is_none() {
            if let Some(shape) = self.geometry.shape_ref() {
                let mut map = TopTools_IndexedDataMapOfShapeListOfShape::new();
                if topexp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, &mut map).is_ok()
                {
                    *guard = Some(map);
                }
            }
        }
        let Some(ref edges) = *guard else {
            return Vec::new();
        };
        let Ok(edge_shape) = edges.FindKey((edge_index + 1) as i32) else {
            return Vec::new();
        };
        let Ok(occ_edge) = topods::Edge(&edge_shape) else {
            return Vec::new();
        };
        let Ok(curve) = BRepAdaptor_Curve::new(&occ_edge) else {
            return Vec::new();
        };
        let first = curve.FirstParameter();
        let last = curve.LastParameter();
        let denom = (count.saturating_sub(1)).max(1) as f64;
        let mut points = Vec::with_capacity(count);
        for step in 0..count {
            let u = first + (last - first) * (step as f64) / denom;
            if let Ok(value) = curve.Value(u) {
                points.push((value.X(), value.Y(), value.Z()));
            }
        }
        points
    }

    // py: classifier/edm_features.py::_Shape.in_material @ b32f02ec9357
    pub fn in_material(&self, point: (f64, f64, f64)) -> Option<bool> {
        let m = self.mesh(false).ok()?;
        Some(m.inside([point.0, point.1, point.2]))
    }

    // py: classifier/edm_features.py::_Shape.ray_hit @ d4a275468924
    pub fn ray_hit(&self, origin: (f64, f64, f64), direction: (f64, f64, f64)) -> Option<f64> {
        let m = self.mesh(false).ok()?;
        m.ray_hit(
            [origin.0, origin.1, origin.2],
            [direction.0, direction.1, direction.2],
        )
    }

    // py: classifier/edm_features.py::_Shape.section @ 21f2d558cf5b
    pub fn section(
        &self,
        point: (f64, f64, f64),
        direction: (f64, f64, f64),
        face_ids: &BTreeSet<i64>,
    ) -> Vec<(i64, Vec<(f64, f64, f64)>)> {
        let step = (_tolerance(self.geometry) * 10.0).max(1e-6);
        let key = (
            [
                py_round0(py_round(direction.0, 6) * 1e6).unwrap_or(0),
                py_round0(py_round(direction.1, 6) * 1e6).unwrap_or(0),
                py_round0(py_round(direction.2, 6) * 1e6).unwrap_or(0),
            ],
            py_round0(_dot(point, direction) / step).unwrap_or(0),
        );
        let mut guard = self._sections.lock().unwrap();
        if !guard.contains_key(&key) {
            let sec = self._section(point, direction);
            guard.insert(key, sec);
        }
        guard[&key]
            .iter()
            .filter(|(fid, _)| face_ids.contains(fid))
            .cloned()
            .collect()
    }

    // py: classifier/edm_features.py::_Shape._section @ 2247d007edbe
    pub fn _section(
        &self,
        point: (f64, f64, f64),
        direction: (f64, f64, f64),
    ) -> Vec<(i64, Vec<(f64, f64, f64)>)> {
        match self.mesh(true) {
            Ok(m) => m.section_polylines(
                [point.0, point.1, point.2],
                [direction.0, direction.1, direction.2],
            ),
            Err(_) => Vec::new(),
        }
    }

    // py: classifier/edm_features.py::_Shape.outward_normal @ 290c48b2c0a9
    pub fn outward_normal(
        &self,
        face_index: i64,
        point: (f64, f64, f64),
    ) -> Option<(f64, f64, f64)> {
        let face = &self.geometry.face_features[face_index as usize];
        if face.surface_type == "plane" {
            if let Some(n) = face.oriented_normal {
                return Some(n);
            }
        }
        if face.surface_type == "cylinder" {
            if let (Some(ao), Some(ad), Some(concave)) =
                (face.axis_origin, face.axis_direction, face.concave)
            {
                if let Some(axis) = _unit(ad) {
                    let offset = _sub(point, ao);
                    if let Some(radial) = _unit(_sub(offset, _scale(axis, _dot(offset, axis)))) {
                        return Some(if concave {
                            _scale(radial, -1.0)
                        } else {
                            radial
                        });
                    }
                }
            }
        }
        self.mesh(false)
            .ok()?
            .face_normal(face_index, [point.0, point.1, point.2])
    }
}

// py: classifier/edm_features.py::_diagonal @ df0015d3db94
pub fn _diagonal(geometry: &StepGeometry) -> f64 {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return 1.0;
    };
    _norm(_sub(bmax, bmin))
}

// py: classifier/edm_features.py::_tolerance @ 81aaa01a6a66
pub fn _tolerance(geometry: &StepGeometry) -> f64 {
    (_diagonal(geometry) * 1e-6).max(1e-8)
}

// py: classifier/edm_features.py::_probe_step @ af2a9fe9f32a
pub fn _probe_step(geometry: &StepGeometry) -> f64 {
    (_diagonal(geometry) * 1e-4).max(1e-4)
}

// ---------------------------------------------------------------------------
// Corners

// py: classifier/edm_features.py::_face_points @ 13648e23cf81
pub fn _face_points(geometry: &StepGeometry, face_ids: &[i64]) -> Vec<(f64, f64, f64)> {
    let mut out = Vec::new();
    for &face_id in face_ids {
        if let Some(edge_ids) = geometry.face_edges.get(&face_id) {
            for &edge in edge_ids {
                for &vertex in &geometry.edge_features[edge as usize].vertex_ids {
                    if let Some(&pt) = geometry.vertex_points.get(&vertex) {
                        out.push(pt);
                    }
                }
            }
        }
    }
    out
}

// py: classifier/edm_features.py::_extent @ fa23b86044d3
pub fn _extent(points: &[(f64, f64, f64)], direction: (f64, f64, f64)) -> Option<(f64, f64)> {
    if points.is_empty() {
        return None;
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &pt in points {
        let v = _dot(pt, direction);
        lo = lo.min(v);
        hi = hi.max(v);
    }
    Some((lo, hi))
}

// py: classifier/edm_features.py::_line_direction @ c5c5e9f3c271
pub fn _line_direction(geometry: &StepGeometry, edge: &EdgeFeature) -> Option<(f64, f64, f64)> {
    if edge.curve_type != "line" || edge.vertex_ids.len() != 2 {
        return None;
    }
    let first = geometry.vertex_points.get(&edge.vertex_ids[0]).copied()?;
    let second = geometry.vertex_points.get(&edge.vertex_ids[1]).copied()?;
    _unit(_sub(second, first))
}

// py: classifier/edm_features.py::_full_hole_keys @ 526f0665d9ac
pub fn _full_hole_keys(geometry: &StepGeometry, tolerance: f64) -> BTreeSet<CylKey> {
    let mut spans: IndexMap<CylKey, f64> = IndexMap::new();
    for face in &geometry.face_features {
        if face.surface_type == "cylinder"
            && face.concave == Some(true)
            && face.axis_direction.is_some()
            && face.axis_origin.is_some()
            && face.radius.is_some_and(|r| r != 0.0)
        {
            *spans.entry(_cylinder_key(face, tolerance)).or_insert(0.0) +=
                face.angular_span.unwrap_or(0.0);
        }
    }
    spans
        .into_iter()
        .filter(|&(_, span)| span >= 2.0 * PI - _SPAN_TOLERANCE)
        .map(|(k, _)| k)
        .collect()
}

// py: classifier/edm_features.py::_cylinder_key @ 05005c836528
pub fn _cylinder_key(face: &FaceFeature, tolerance: f64) -> CylKey {
    let direction = _canonical(face.axis_direction.unwrap_or((0.0, 0.0, 1.0)));
    let origin = face.axis_origin.unwrap_or((0.0, 0.0, 0.0));
    let along = _dot(origin, direction);
    let foot = _sub(origin, _scale(direction, along));
    let step = (tolerance * 100.0).max(1e-6);
    (
        [
            py_round0(py_round(direction.0, 6) * 1e6).unwrap_or(0),
            py_round0(py_round(direction.1, 6) * 1e6).unwrap_or(0),
            py_round0(py_round(direction.2, 6) * 1e6).unwrap_or(0),
        ],
        [
            py_round0(foot.0 / step).unwrap_or(0),
            py_round0(foot.1 / step).unwrap_or(0),
            py_round0(foot.2 / step).unwrap_or(0),
        ],
        py_round0(face.radius.unwrap_or(0.0) / step).unwrap_or(0),
    )
}

// py: classifier/edm_features.py::_corners @ fab726d51446
pub fn _corners(geometry: &StepGeometry, shape: &_Shape) -> Vec<CornerRecord> {
    let tolerance = _tolerance(geometry);
    let probe = _probe_step(geometry);
    let mut corners: Vec<CornerRecord> = Vec::new();
    for edge in &geometry.edge_features {
        let Some(dihedral_deg) = edge.dihedral_deg else {
            continue;
        };
        if edge.convexity.as_deref() != Some("concave")
            || dihedral_deg < _CONCAVE_MIN_DEG
            || 360.0 - dihedral_deg >= _FLAT_CORNER_DEG
            || edge.face_ids.len() != 2
        {
            continue;
        }
        let Some(direction) = _line_direction(geometry, edge) else {
            continue;
        };
        let Some(n0) = shape.outward_normal(edge.face_ids[0], edge.center) else {
            continue;
        };
        let Some(n1) = shape.outward_normal(edge.face_ids[1], edge.center) else {
            continue;
        };
        let Some(bisector) = _unit(_add(n0, n1)) else {
            continue;
        };
        corners.push(CornerRecord {
            kind: "edge".to_string(),
            axis: _canonical(direction),
            radius: 0.0,
            length: edge.length,
            point: edge.center,
            empty_point: _add(edge.center, _scale(bisector, probe)),
            empty_angle_deg: 360.0 - dihedral_deg,
            face_ids: edge.face_ids.clone(),
            edge_ids: vec![edge.index],
            normals: Some([n0, n1]),
            floor_option: None,
            open_along_axis: false,
        });
    }
    let full_holes = _full_hole_keys(geometry, tolerance);
    for face in &geometry.face_features {
        let Some(ad) = face.axis_direction else {
            continue;
        };
        let Some(ao) = face.axis_origin else {
            continue;
        };
        let Some(radius) = face.radius.filter(|&r| r != 0.0) else {
            continue;
        };
        if face.surface_type != "cylinder"
            || face.concave != Some(true)
            || face.angular_span.unwrap_or(0.0) > PI + _SPAN_TOLERANCE
            || full_holes.contains(&_cylinder_key(face, tolerance))
        {
            continue;
        }
        let direction = _canonical(ad);
        let points = _face_points(geometry, &[face.index]);
        let Some(span) = _extent(&points, direction) else {
            continue;
        };
        let along = _dot(_sub(face.center, ao), direction);
        let axis_point = _add(ao, _scale(direction, along));
        let empty_point = _add(axis_point, _scale(_sub(face.center, axis_point), 0.5));
        let edge_ids: Vec<i64> = geometry
            .face_edges
            .get(&face.index)
            .map(|ids| {
                ids.iter()
                    .copied()
                    .filter(|&e| {
                        _line_direction(geometry, &geometry.edge_features[e as usize])
                            .is_some_and(|line| _parallel(line, direction))
                    })
                    .collect()
            })
            .unwrap_or_default();
        corners.push(CornerRecord {
            kind: "fillet".to_string(),
            axis: direction,
            radius,
            length: span.1 - span.0,
            point: face.center,
            empty_point,
            empty_angle_deg: (180.0 - face.angular_span.unwrap_or(0.0).to_degrees()).max(0.0),
            face_ids: vec![face.index],
            edge_ids,
            normals: None,
            floor_option: None,
            open_along_axis: false,
        });
    }
    corners
}

// py: classifier/edm_features.py::_floor_option @ ae6d1ec7c075
pub fn _floor_option(
    geometry: &StepGeometry,
    shape: &_Shape,
    corner: &CornerRecord,
) -> Option<JsonMap<String, Value>> {
    if corner.kind != "edge" {
        return None;
    }
    let normals = corner.normals?;
    if corner
        .face_ids
        .iter()
        .any(|&fid| geometry.face_features[fid as usize].surface_type != "plane")
    {
        return None;
    }
    let [first, second] = normals;
    if _dot(first, second).abs() > _ANGLE_TOLERANCE * 10.0 {
        return None;
    }
    let mut options: Vec<(f64, i64, Option<f64>)> = Vec::new();
    for (floor_index, wall_index) in [(0usize, 1usize), (1usize, 0usize)] {
        let floor_normal = normals[floor_index];
        if shape.ray_hit(corner.empty_point, floor_normal).is_some() {
            continue;
        }
        let wall_normal = normals[wall_index];
        let wall_points = _face_points(geometry, &[corner.face_ids[wall_index]]);
        let base = _dot(corner.point, floor_normal);
        let depth = wall_points
            .iter()
            .map(|&pt| _dot(pt, floor_normal) - base)
            .reduce(f64::max)
            .unwrap_or(0.0)
            .max(0.0);
        let width = shape.ray_hit(corner.empty_point, wall_normal);
        options.push((depth, corner.face_ids[floor_index], width));
    }
    let (depth, floor_face_id, width) = py_min_by_key(options, |&(depth, _, _)| PyFloat(depth))?;
    let mut out = JsonMap::new();
    out.insert("floor_face_id".to_string(), Value::from(floor_face_id));
    out.insert("depth_mm".to_string(), serde_json::json!(depth));
    out.insert(
        "width_mm".to_string(),
        match width {
            Some(w) => serde_json::json!(w),
            None => Value::Null,
        },
    );
    Some(out)
}

// ---------------------------------------------------------------------------
// Profiles

// py: classifier/edm_features.py::_band_member @ 36b0ce4b3daa
pub fn _band_member(
    geometry: &StepGeometry,
    face: &FaceFeature,
    direction: (f64, f64, f64),
) -> bool {
    if face.surface_type == "plane" {
        return face
            .normal
            .is_some_and(|n| _dot(n, direction).abs() <= _ANGLE_TOLERANCE);
    }
    if face.surface_type == "cylinder" {
        return face
            .axis_direction
            .is_some_and(|ad| _parallel(ad, direction));
    }
    if matches!(
        face.surface_type.as_str(),
        "other" | "bspline" | "extrusion"
    ) {
        let count = geometry
            .face_edges
            .get(&face.index)
            .map(|ids| {
                ids.iter()
                    .filter(|&&e| {
                        _line_direction(geometry, &geometry.edge_features[e as usize])
                            .is_some_and(|line| _parallel(line, direction))
                    })
                    .count()
            })
            .unwrap_or(0);
        return count >= 2;
    }
    false
}

// py: classifier/edm_features.py::_band_edges @ a2f2aa339b10
pub fn _band_edges<'a>(
    geometry: &'a StepGeometry,
    direction: (f64, f64, f64),
    members: &BTreeSet<i64>,
) -> Vec<&'a EdgeFeature> {
    let mut out = Vec::new();
    for edge in &geometry.edge_features {
        if edge.face_ids.len() != 2 || !edge.face_ids.iter().all(|f| members.contains(f)) {
            continue;
        }
        if let Some(line) = _line_direction(geometry, edge) {
            if _parallel(line, direction) {
                out.push(edge);
            }
        }
    }
    out
}

// py: classifier/edm_features.py::_components @ 001fa2ff684e
pub fn _components(
    nodes: &BTreeSet<i64>,
    links: &IndexMap<i64, BTreeSet<i64>>,
) -> Vec<BTreeSet<i64>> {
    let mut remaining = nodes.clone();
    let mut result: Vec<BTreeSet<i64>> = Vec::new();
    while let Some(&start) = remaining.iter().next() {
        let mut queue = VecDeque::new();
        queue.push_back(start);
        let mut component: BTreeSet<i64> = BTreeSet::new();
        while let Some(current) = queue.pop_front() {
            if !component.insert(current) {
                continue;
            }
            if let Some(nbrs) = links.get(&current) {
                for &n in nbrs {
                    if nodes.contains(&n) && !component.contains(&n) {
                        queue.push_back(n);
                    }
                }
            }
        }
        for &n in &component {
            remaining.remove(&n);
        }
        result.push(component);
    }
    result
}

// py: classifier/edm_features.py::_chain @ 15b74a7002b1
pub fn _chain(polylines: &[Vec<(f64, f64, f64)>], tolerance: f64) -> Vec<Vec<(f64, f64, f64)>> {
    let mut pieces: Vec<Vec<(f64, f64, f64)>> = polylines
        .iter()
        .filter(|line| line.len() >= 2)
        .cloned()
        .collect();
    let mut chains: Vec<Vec<(f64, f64, f64)>> = Vec::new();
    while !pieces.is_empty() {
        let mut chain = pieces.remove(0);
        let mut grown = true;
        while grown {
            grown = false;
            for index in 0..pieces.len() {
                let first_c = chain[0];
                let last_c = *chain.last().unwrap();
                let first_p = pieces[index][0];
                let last_p = *pieces[index].last().unwrap();
                if _norm(_sub(last_c, first_p)) <= tolerance {
                    let piece = pieces.remove(index);
                    chain.extend_from_slice(&piece[1..]);
                    grown = true;
                    break;
                } else if _norm(_sub(last_c, last_p)) <= tolerance {
                    let piece = pieces.remove(index);
                    for &pt in piece[..piece.len() - 1].iter().rev() {
                        chain.push(pt);
                    }
                    grown = true;
                    break;
                } else if _norm(_sub(first_c, last_p)) <= tolerance {
                    let mut piece = pieces.remove(index);
                    piece.pop();
                    piece.extend(chain);
                    chain = piece;
                    grown = true;
                    break;
                } else if _norm(_sub(first_c, first_p)) <= tolerance {
                    let piece = pieces.remove(index);
                    let mut prefix: Vec<(f64, f64, f64)> =
                        piece[1..].iter().rev().copied().collect();
                    prefix.extend(chain);
                    chain = prefix;
                    grown = true;
                    break;
                }
            }
        }
        chains.push(chain);
    }
    chains
}

// py: classifier/edm_features.py::_closed @ 1df2fe7c475d
pub fn _closed(chain: &[(f64, f64, f64)], tolerance: f64) -> bool {
    chain.len() >= 4 && _norm(_sub(chain[0], *chain.last().unwrap())) <= tolerance
}

// py: classifier/edm_features.py::_to_2d @ 72be1d1c0117
pub fn _to_2d(
    points: &[(f64, f64, f64)],
    origin: (f64, f64, f64),
    u: (f64, f64, f64),
    v: (f64, f64, f64),
) -> Vec<(f64, f64)> {
    points
        .iter()
        .map(|&pt| {
            let rel = _sub(pt, origin);
            (_dot(rel, u), _dot(rel, v))
        })
        .collect()
}

// py: classifier/edm_features.py::_inside @ bb014863c788
pub fn _inside(point: (f64, f64), polygon: &[(f64, f64)]) -> bool {
    let (x, y) = point;
    let mut inside = false;
    let n = polygon.len();
    for i in 0..n {
        let (x1, y1) = polygon[i];
        let (x2, y2) = polygon[(i + 1) % n];
        if (y1 > y) != (y2 > y) && x < (x2 - x1) * (y - y1) / (y2 - y1) + x1 {
            inside = !inside;
        }
    }
    inside
}

// py: classifier/edm_features.py::_area @ 9979307a588f
pub fn _area(polygon: &[(f64, f64)]) -> f64 {
    let n = polygon.len();
    if n < 3 {
        return 0.0;
    }
    py_sum_f64(
        (0..n).map(|i| {
            let (x1, y1) = polygon[i];
            let (x2, y2) = polygon[(i + 1) % n];
            x1 * y2 - x2 * y1
        }),
        0.0,
    )
    .abs()
        / 2.0
}

// py: classifier/edm_features.py::_inscribed_circle @ 9682c47f4c8e
pub fn _inscribed_circle(polygon: &[(f64, f64)]) -> Option<((f64, f64), f64)> {
    let n = polygon.len();
    if n < 3 {
        return None;
    }
    let mut first = Vec::with_capacity(n);
    let mut second = Vec::with_capacity(n);
    let mut edge = Vec::with_capacity(n);
    let mut length = Vec::with_capacity(n);
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for i in 0..n {
        let p0 = polygon[i];
        let p1 = polygon[(i + 1) % n];
        first.push(p0);
        second.push(p1);
        let e = (p1.0 - p0.0, p1.1 - p0.1);
        edge.push(e);
        length.push((e.0 * e.0 + e.1 * e.1).max(1e-300));
        low[0] = low[0].min(p0.0);
        low[1] = low[1].min(p0.1);
        high[0] = high[0].max(p0.0);
        high[1] = high[1].max(p0.1);
    }
    let mut cell = (high[0] - low[0]).max(high[1] - low[1]) / 24.0;
    if cell <= 0.0 {
        return None;
    }
    let measure_one = |px: f64, py: f64| -> f64 {
        let mut crossings: usize = 0;
        let mut min_dist = f64::INFINITY;
        for i in 0..n {
            let f = first[i];
            let s = second[i];
            let e = edge[i];
            if (f.1 > py) != (s.1 > py) {
                let denom = if e.1 == 0.0 { 1e-300 } else { e.1 };
                if px < e.0 * (py - f.1) / denom + f.0 {
                    crossings += 1;
                }
            }
            let t = (((px - f.0) * e.0 + (py - f.1) * e.1) / length[i]).clamp(0.0, 1.0);
            let d = sc_np::np_hypot_scalar(px - f.0 - t * e.0, py - f.1 - t * e.1);
            if d < min_dist {
                min_dist = d;
            }
        }
        if crossings % 2 == 1 {
            min_dist
        } else {
            -1.0
        }
    };

    let cx = ((high[0] - low[0]) / cell) as usize + 1;
    let cy = ((high[1] - low[1]) / cell) as usize + 1;
    let mut candidates: Vec<(f64, f64)> = Vec::with_capacity(cx * cy);
    for ix in 0..cx {
        for iy in 0..cy {
            candidates.push((
                low[0] + (ix as f64 + 0.5) * cell,
                low[1] + (iy as f64 + 0.5) * cell,
            ));
        }
    }
    let mut best: Option<(f64, f64)> = None;
    let mut best_distance: f64 = -1.0;
    for _ in 0..8 {
        let mut best_idx = 0usize;
        let mut best_val = f64::NEG_INFINITY;
        for (idx, &(px, py)) in candidates.iter().enumerate() {
            let d = measure_one(px, py);
            if d > best_val {
                best_val = d;
                best_idx = idx;
            }
        }
        if best_val > best_distance {
            best = Some(candidates[best_idx]);
            best_distance = best_val;
        }
        let b = best?;
        cell /= 3.0;
        let mut next = Vec::with_capacity(49);
        for ox in -3..=3 {
            for oy in -3..=3 {
                next.push((b.0 + (ox as f64) * cell, b.1 + (oy as f64) * cell));
            }
        }
        candidates = next;
    }
    Some((best?, best_distance))
}

// py: classifier/edm_features.py::_facing_width @ c0444c4e0506
pub fn _facing_width(
    geometry: &StepGeometry,
    face_ids: &BTreeSet<i64>,
    direction: (f64, f64, f64),
    tolerance: f64,
    radial: Option<(f64, f64, f64)>,
) -> Option<(f64, i64, i64, Option<(f64, f64, f64)>)> {
    let planes: Vec<&FaceFeature> = face_ids
        .iter()
        .map(|&fid| &geometry.face_features[fid as usize])
        .filter(|f| {
            f.surface_type == "plane"
                && f.oriented_normal.is_some_and(|n| {
                    radial.is_none_or(|r| _dot(n, r).abs() < 1.0 - _ANGLE_TOLERANCE)
                })
        })
        .collect();
    let mut best: Option<(f64, i64, i64, Option<(f64, f64, f64)>)> = None;
    for (index, &first) in planes.iter().enumerate() {
        let fn0 = first.oriented_normal.unwrap();
        for &second in &planes[index + 1..] {
            let fn1 = second.oriented_normal.unwrap();
            if _dot(fn0, fn1) > -1.0 + _ANGLE_TOLERANCE {
                continue;
            }
            let gap = _dot(_sub(second.center, first.center), fn0);
            if gap <= tolerance {
                continue;
            }
            let across = _unit(_cross(fn0, direction));
            let first_points = _face_points(geometry, &[first.index]);
            let second_points = _face_points(geometry, &[second.index]);
            let mut overlaps = true;
            for axis_opt in [Some(direction), across] {
                let Some(ax) = axis_opt else {
                    continue;
                };
                let (Some(a), Some(b)) = (_extent(&first_points, ax), _extent(&second_points, ax))
                else {
                    overlaps = false;
                    continue;
                };
                if a.1.min(b.1) - a.0.max(b.0) <= tolerance {
                    overlaps = false;
                }
            }
            if overlaps && best.as_ref().is_none_or(|cur| gap < cur.0) {
                best = Some((gap, first.index, second.index, across));
            }
        }
    }
    best
}

// py: classifier/edm_features.py::_profile_record @ 2f94887e4a80
pub fn _profile_record(
    geometry: &StepGeometry,
    shape: &_Shape,
    number: usize,
    direction: (f64, f64, f64),
    faces: &BTreeSet<i64>,
    corners: &mut [CornerRecord],
    closed_loop: bool,
    polygon_data: &JsonMap<String, Value>,
    tolerance: f64,
) -> JsonMap<String, Value> {
    let stations: Vec<f64> = corners.iter().map(|c| _dot(c.point, direction)).collect();
    let low = stations
        .iter()
        .zip(corners.iter())
        .map(|(&s, c)| s - c.length / 2.0)
        .fold(f64::INFINITY, f64::min);
    let high = stations
        .iter()
        .zip(corners.iter())
        .map(|(&s, c)| s + c.length / 2.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut probe_point = corners[0].empty_point;
    let middle = (low + high) / 2.0;
    probe_point = _add(
        probe_point,
        _scale(direction, middle - _dot(probe_point, direction)),
    );
    let open_plus = shape.ray_hit(probe_point, direction).is_none();
    let open_minus = shape
        .ray_hit(probe_point, _scale(direction, -1.0))
        .is_none();
    let axis = if open_minus && !open_plus {
        _scale(direction, -1.0)
    } else {
        direction
    };
    let mut approaches: Vec<JsonMap<String, Value>> = Vec::new();
    if open_plus || open_minus {
        let mut ap = JsonMap::new();
        ap.insert(
            "direction".to_string(),
            serde_json::json!([
                py_round(axis.0, 6),
                py_round(axis.1, 6),
                py_round(axis.2, 6)
            ]),
        );
        ap.insert(
            "depth_mm".to_string(),
            serde_json::json!(py_round(high - low, 6)),
        );
        approaches.push(ap);
    }
    let bore_faces: Vec<&FaceFeature> = faces
        .iter()
        .map(|&fid| &geometry.face_features[fid as usize])
        .filter(|f| _is_bore(f))
        .collect();
    let touching: BTreeSet<i64> = geometry
        .face_adjacency
        .iter()
        .filter(|&&(a, b)| faces.contains(&a) != faces.contains(&b))
        .map(|&(a, b)| if faces.contains(&a) { b } else { a })
        .collect();
    let bore_walls: Vec<&FaceFeature> = if !bore_faces.is_empty() {
        bore_faces.clone()
    } else {
        touching
            .iter()
            .map(|&fid| &geometry.face_features[fid as usize])
            .filter(|f| {
                _is_bore(f)
                    && f.axis_direction.is_some_and(|ad| {
                        (_dot(ad, direction).abs() - 1.0).abs() < _ANGLE_TOLERANCE
                    })
            })
            .collect()
    };
    let radial = _bore_radial(geometry, faces, &bore_walls);
    let width = _facing_width(geometry, faces, direction, tolerance, radial);
    if let Some((w_gap, f1_id, f2_id, Some(across))) = width {
        let first = &geometry.face_features[f1_id as usize];
        let second = &geometry.face_features[f2_id as usize];
        let mut middle_point = _add(
            first.center,
            _scale(first.oriented_normal.unwrap(), w_gap / 2.0),
        );
        middle_point = _add(
            middle_point,
            _scale(
                direction,
                (low + high) / 2.0 - _dot(middle_point, direction),
            ),
        );
        let wall_points = _face_points(geometry, &[first.index, second.index]);
        if let Some(span) = _extent(&wall_points, across) {
            for sign in [1.0, -1.0] {
                let way = _scale(across, sign);
                if shape.ray_hit(middle_point, way).is_none() {
                    let mut ap = JsonMap::new();
                    ap.insert(
                        "direction".to_string(),
                        serde_json::json!([
                            py_round(way.0, 6),
                            py_round(way.1, 6),
                            py_round(way.2, 6)
                        ]),
                    );
                    ap.insert(
                        "depth_mm".to_string(),
                        serde_json::json!(py_round(span.1 - span.0, 6)),
                    );
                    approaches.push(ap);
                }
            }
        }
    }
    for corner in corners.iter_mut() {
        corner.floor_option = _floor_option(geometry, shape, corner);
        corner.open_along_axis = open_plus || open_minus;
    }
    let edge_ids: Vec<i64> = corners
        .iter()
        .flat_map(|c| c.edge_ids.iter().copied())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let corner_json: Vec<Value> = corners
        .iter()
        .map(|corner| {
            let floor_opt_val = match &corner.floor_option {
                Some(fo) => {
                    let mut m = JsonMap::new();
                    for (k, v) in fo {
                        if let Some(f) = v.as_f64() {
                            if v.is_f64() {
                                m.insert(k.clone(), serde_json::json!(py_round(f, 6)));
                            } else {
                                m.insert(k.clone(), v.clone());
                            }
                        } else {
                            m.insert(k.clone(), v.clone());
                        }
                    }
                    Value::Object(m)
                }
                None => Value::Null,
            };
            let mut m = JsonMap::new();
            m.insert("type".to_string(), Value::String(corner.kind.clone()));
            m.insert("radius_mm".to_string(), r_json(Some(corner.radius), 6));
            m.insert("length_mm".to_string(), r_json(Some(corner.length), 6));
            m.insert(
                "empty_angle_deg".to_string(),
                r_json(Some(corner.empty_angle_deg), 3),
            );
            m.insert("face_ids".to_string(), serde_json::json!(corner.face_ids));
            m.insert("edge_ids".to_string(), serde_json::json!(corner.edge_ids));
            m.insert("floor_option".to_string(), floor_opt_val);
            Value::Object(m)
        })
        .collect();
    let min_corner_r = corners
        .iter()
        .map(|c| c.radius)
        .fold(f64::INFINITY, f64::min);
    let floor_corners_only = corners.iter().all(|c| c.floor_option.is_some());
    let sorted_faces: Vec<i64> = faces.iter().copied().collect();

    let mut record = JsonMap::new();
    record.insert(
        "profile_id".to_string(),
        Value::String(format!("profile:{number}")),
    );
    record.insert(
        "axis".to_string(),
        serde_json::json!([
            py_round(axis.0, 6),
            py_round(axis.1, 6),
            py_round(axis.2, 6)
        ]),
    );
    record.insert("through".to_string(), Value::Bool(open_plus && open_minus));
    record.insert(
        "open_along_axis".to_string(),
        Value::Bool(open_plus || open_minus),
    );
    record.insert("closed".to_string(), Value::Bool(closed_loop));
    record.insert("depth_mm".to_string(), r_json(Some(high - low), 6));
    record.insert("width_mm".to_string(), r_json(width.map(|w| w.0), 6));
    record.insert("approaches".to_string(), serde_json::json!(approaches));
    record.insert("face_ids".to_string(), serde_json::json!(sorted_faces));
    record.insert("edge_ids".to_string(), serde_json::json!(edge_ids));
    record.insert("corners".to_string(), Value::Array(corner_json));
    record.insert(
        "min_corner_radius_mm".to_string(),
        r_json(Some(min_corner_r), 6),
    );
    record.insert(
        "floor_corners_only".to_string(),
        Value::Bool(floor_corners_only),
    );
    for (k, v) in polygon_data {
        record.insert(k.clone(), v.clone());
    }
    let bores: Vec<f64> = bore_faces.iter().filter_map(|f| f.radius).collect();
    record.insert("bore".to_string(), Value::Bool(!bore_walls.is_empty()));
    if !bores.is_empty() && closed_loop {
        if let Some(area) = record.get("area_mm2").and_then(|v| v.as_f64()) {
            let max_r = bores.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            record.insert(
                "area_mm2".to_string(),
                r_json(Some((area - PI * max_r * max_r).max(0.0)), 6),
            );
        }
    }
    record
}

// py: classifier/edm_features.py::_bore_radial @ 9f5b3074809c
pub fn _bore_radial(
    geometry: &StepGeometry,
    faces: &BTreeSet<i64>,
    bore_faces: &[&FaceFeature],
) -> Option<(f64, f64, f64)> {
    let bore = py_max_by_key(bore_faces.iter().copied(), |face| {
        PyFloat(face.radius.unwrap_or(0.0))
    })?;
    let ad = bore.axis_direction?;
    let ao = bore.axis_origin?;
    let centres: Vec<(f64, f64, f64)> = faces
        .iter()
        .filter(|&&fid| fid != bore.index)
        .map(|&fid| geometry.face_features[fid as usize].center)
        .collect();
    if centres.is_empty() {
        return None;
    }
    let n = centres.len() as f64;
    let middle = (
        py_sum_f64(centres.iter().map(|c| c.0), 0.0) / n,
        py_sum_f64(centres.iter().map(|c| c.1), 0.0) / n,
        py_sum_f64(centres.iter().map(|c| c.2), 0.0) / n,
    );
    let offset = _sub(middle, ao);
    _unit(_sub(offset, _scale(ad, _dot(offset, ad))))
}

// py: classifier/edm_features.py::_is_bore @ 0ca4987a507f
pub fn _is_bore(face: &FaceFeature) -> bool {
    face.surface_type == "cylinder"
        && face.concave == Some(true)
        && face.angular_span.unwrap_or(0.0) > PI + _SPAN_TOLERANCE
}

// py: classifier/edm_features.py::_profiles @ 8a141ecd0af0
pub fn _profiles(
    geometry: &StepGeometry,
    shape: &_Shape,
    corners: &[CornerRecord],
) -> Vec<JsonMap<String, Value>> {
    let tolerance = _tolerance(geometry);
    let join = (tolerance * 100.0).max(1e-4);
    let mut by_axis: IndexMap<[u64; 3], ((f64, f64, f64), Vec<CornerRecord>)> = IndexMap::new();
    for corner in corners {
        let key = dir_key_bits(corner.axis);
        by_axis
            .entry(key)
            .or_insert_with(|| (corner.axis, Vec::new()))
            .1
            .push(corner.clone());
    }
    let mut profiles: Vec<JsonMap<String, Value>> = Vec::new();
    for (_, (direction, axis_corners)) in by_axis {
        let members: BTreeSet<i64> = geometry
            .face_features
            .iter()
            .filter(|face| _band_member(geometry, face, direction))
            .map(|face| face.index)
            .collect();
        let mut links: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
        let mut soft_links: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
        for edge in _band_edges(geometry, direction, &members) {
            let (first, second) = (edge.face_ids[0], edge.face_ids[1]);
            links.entry(first).or_default().insert(second);
            links.entry(second).or_default().insert(first);
            let is_soft = edge.convexity.as_deref() == Some("concave")
                || (edge.convexity.as_deref() != Some("convex")
                    && !edge
                        .face_ids
                        .iter()
                        .any(|&fid| geometry.face_features[fid as usize].concave == Some(false)));
            if is_soft {
                soft_links.entry(first).or_default().insert(second);
                soft_links.entry(second).or_default().insert(first);
            }
        }
        let corner_faces: BTreeSet<i64> = axis_corners
            .iter()
            .flat_map(|c| c.face_ids.iter().copied())
            .collect();
        let reachable_nodes: BTreeSet<i64> = members
            .intersection(&_reach(&corner_faces, &links))
            .copied()
            .collect();
        for component in _components(&reachable_nodes, &links) {
            let mut component_corners: Vec<CornerRecord> = axis_corners
                .iter()
                .filter(|c| c.face_ids.iter().any(|f| component.contains(f)))
                .cloned()
                .collect();
            if component_corners.is_empty() {
                continue;
            }
            let mut level_point = component_corners[0].point;
            let comp_vec: Vec<i64> = component.iter().copied().collect();
            let Some((low, high)) = _extent(&_face_points(geometry, &comp_vec), direction) else {
                continue;
            };
            let mut corner_low = f64::NEG_INFINITY;
            let mut corner_high = f64::INFINITY;
            for corner in &component_corners {
                if let Some((cl, ch)) =
                    _extent(&_face_points(geometry, &corner.face_ids), direction)
                {
                    corner_low = corner_low.max(cl);
                    corner_high = corner_high.min(ch);
                }
            }
            let level = if corner_high > corner_low {
                (corner_low + corner_high) / 2.0
            } else {
                (low + high) / 2.0
            };
            level_point = _add(
                level_point,
                _scale(direction, level - _dot(level_point, direction)),
            );
            let (u, v) = _basis(direction);
            let pieces = shape.section(level_point, direction, &component);
            let piece_lines: Vec<Vec<(f64, f64, f64)>> =
                pieces.iter().map(|(_, line)| line.clone()).collect();
            let loops: Vec<Vec<(f64, f64, f64)>> = _chain(&piece_lines, join)
                .into_iter()
                .filter(|ch| _closed(ch, join))
                .collect();
            let mut probe = component_corners[0].empty_point;
            probe = _add(probe, _scale(direction, level - _dot(probe, direction)));
            let probe_2d = _to_2d(&[probe], level_point, u, v)[0];
            let internal = loops
                .iter()
                .find(|lp| _inside(probe_2d, &_to_2d(lp, level_point, u, v)));
            if let Some(internal) = internal {
                let polygon = _to_2d(internal, level_point, u, v);
                let inscribed = _inscribed_circle(&polygon);
                let bore_faces: BTreeSet<i64> = component
                    .iter()
                    .copied()
                    .filter(|&fid| _is_bore(&geometry.face_features[fid as usize]))
                    .collect();
                let cut = if !bore_faces.is_empty() {
                    let mut segs = Vec::new();
                    for (fid, line) in &pieces {
                        if !bore_faces.contains(fid) {
                            for w in line.windows(2) {
                                segs.push(_norm(_sub(w[0], w[1])));
                            }
                        }
                    }
                    py_sum_f64(segs, 0.0)
                } else {
                    py_sum_f64(internal.windows(2).map(|w| _norm(_sub(w[0], w[1]))), 0.0)
                };
                let mut data = JsonMap::new();
                data.insert("cut_length_mm".to_string(), r_json(Some(cut), 6));
                data.insert("area_mm2".to_string(), r_json(Some(_area(&polygon)), 6));
                data.insert("contours".to_string(), Value::from(1));
                if let Some(((x, y), radius)) = inscribed {
                    let centre = _add(level_point, _add(_scale(u, x), _scale(v, y)));
                    let mut ic = JsonMap::new();
                    ic.insert(
                        "point".to_string(),
                        serde_json::json!([
                            py_round(centre.0, 6),
                            py_round(centre.1, 6),
                            py_round(centre.2, 6)
                        ]),
                    );
                    ic.insert("radius_mm".to_string(), r_json(Some(radius), 6));
                    data.insert("inscribed_circle".to_string(), Value::Object(ic));
                }
                let rec = _profile_record(
                    geometry,
                    shape,
                    profiles.len() + 1,
                    direction,
                    &component,
                    &mut component_corners,
                    true,
                    &data,
                    tolerance,
                );
                profiles.push(rec);
                continue;
            }
            let comp_corner_faces: BTreeSet<i64> =
                corner_faces.intersection(&component).copied().collect();
            let soft_nodes: BTreeSet<i64> = component
                .intersection(&_reach(&comp_corner_faces, &soft_links))
                .copied()
                .collect();
            for run in _components(&soft_nodes, &soft_links) {
                let mut run_corners: Vec<CornerRecord> = component_corners
                    .iter()
                    .filter(|c| c.face_ids.iter().all(|f| run.contains(f)))
                    .cloned()
                    .collect();
                if run_corners.is_empty() {
                    continue;
                }
                let lines: Vec<Vec<(f64, f64, f64)>> = shape
                    .section(level_point, direction, &run)
                    .into_iter()
                    .map(|(_, line)| line)
                    .collect();
                let chains = _chain(&lines, join);
                let length = py_sum_f64(
                    chains
                        .iter()
                        .flat_map(|ch| ch.windows(2).map(|w| _norm(_sub(w[0], w[1])))),
                    0.0,
                );
                let area = py_sum_f64(
                    chains
                        .iter()
                        .filter(|ch| ch.len() >= 3)
                        .map(|ch| _area(&_to_2d(ch, level_point, u, v))),
                    0.0,
                );
                let mut data = JsonMap::new();
                data.insert("cut_length_mm".to_string(), r_json(Some(length), 6));
                data.insert("area_mm2".to_string(), r_json(Some(area), 6));
                data.insert("contours".to_string(), Value::from(1));
                let rec = _profile_record(
                    geometry,
                    shape,
                    profiles.len() + 1,
                    direction,
                    &run,
                    &mut run_corners,
                    false,
                    &data,
                    tolerance,
                );
                profiles.push(rec);
            }
        }
    }
    profiles
}

// py: classifier/edm_features.py::_reach @ 87082abcdde9
pub fn _reach(start: &BTreeSet<i64>, links: &IndexMap<i64, BTreeSet<i64>>) -> BTreeSet<i64> {
    let mut seen: BTreeSet<i64> = BTreeSet::new();
    let mut queue: VecDeque<i64> = start.iter().copied().collect();
    while let Some(current) = queue.pop_front() {
        if !seen.insert(current) {
            continue;
        }
        if let Some(nbrs) = links.get(&current) {
            for &n in nbrs {
                if !seen.contains(&n) {
                    queue.push_back(n);
                }
            }
        }
    }
    seen
}

// ---------------------------------------------------------------------------
// Teeth

// py: classifier/edm_features.py::_radial @ 828309c7d961
pub fn _radial(point: (f64, f64, f64), origin: (f64, f64, f64), direction: (f64, f64, f64)) -> f64 {
    let offset = _sub(point, origin);
    _norm(_sub(offset, _scale(direction, _dot(offset, direction))))
}

// py: classifier/edm_features.py::_tooth_region @ 40261086d41b
pub fn _tooth_region(
    geometry: &StepGeometry,
    pattern: &JsonMap<String, Value>,
    direction: (f64, f64, f64),
) -> BTreeSet<i64> {
    let mut region: BTreeSet<i64> = pattern
        .get("face_ids")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_i64()).collect())
        .unwrap_or_default();
    let initial: Vec<i64> = region.iter().copied().collect();
    for face_id in initial {
        if let Some(edge_ids) = geometry.face_edges.get(&face_id) {
            for &edge_id in edge_ids {
                for &other in &geometry.edge_features[edge_id as usize].face_ids {
                    let face = &geometry.face_features[other as usize];
                    if face.surface_type == "plane"
                        && face
                            .normal
                            .is_some_and(|n| _dot(n, direction).abs() > 1.0 - _ANGLE_TOLERANCE)
                    {
                        continue;
                    }
                    if face.surface_type == "cylinder"
                        && face.angular_span.unwrap_or(0.0) >= 2.0 * PI - _SPAN_TOLERANCE
                    {
                        continue;
                    }
                    region.insert(other);
                }
            }
        }
    }
    region
}

fn json_t3(val: Option<&Value>) -> Option<(f64, f64, f64)> {
    let arr = val?.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?))
}

// py: classifier/edm_features.py::tooth_side @ 8de74a4f12ca
pub fn tooth_side(
    geometry: &StepGeometry,
    pattern: &JsonMap<String, Value>,
) -> Option<&'static str> {
    let origin = json_t3(pattern.get("axis_origin"))?;
    let direction = json_t3(pattern.get("axis_direction"))?;
    let has_faces = pattern
        .get("face_ids")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    if !has_faces {
        return None;
    }
    let region = _tooth_region(geometry, pattern, direction);
    let mut concave_r: Vec<f64> = Vec::new();
    let mut convex_r: Vec<f64> = Vec::new();
    let region_edges: BTreeSet<i64> = region
        .iter()
        .filter_map(|fid| geometry.face_edges.get(fid))
        .flat_map(|edges| edges.iter().copied())
        .collect();
    for edge_id in region_edges {
        let edge = &geometry.edge_features[edge_id as usize];
        if let Some(line) = _line_direction(geometry, edge) {
            if _parallel(line, direction) {
                match edge.convexity.as_deref() {
                    Some("concave") => concave_r.push(_radial(edge.center, origin, direction)),
                    Some("convex") => convex_r.push(_radial(edge.center, origin, direction)),
                    _ => {}
                }
            }
        }
    }
    if !concave_r.is_empty() && !convex_r.is_empty() {
        let concave = py_sum_f64(concave_r.iter().copied(), 0.0) / (concave_r.len() as f64);
        let convex = py_sum_f64(convex_r.iter().copied(), 0.0) / (convex_r.len() as f64);
        return Some(if concave < convex {
            "external"
        } else {
            "internal"
        });
    }
    let sides: BTreeSet<bool> = region
        .iter()
        .filter_map(|&fid| {
            let f = &geometry.face_features[fid as usize];
            if f.surface_type == "cylinder"
                && f.axis_direction.is_some_and(|ad| _parallel(ad, direction))
            {
                f.concave
            } else {
                None
            }
        })
        .collect();
    if sides.len() == 1 {
        let is_concave = *sides.iter().next().unwrap();
        return Some(if is_concave { "internal" } else { "external" });
    }
    None
}

// py: classifier/edm_features.py::_teeth_at_outside @ 4236164c4237
pub fn _teeth_at_outside(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    points: &[(f64, f64, f64)],
) -> bool {
    let tips = points
        .iter()
        .map(|&pt| _radial(pt, origin, direction))
        .reduce(f64::max);
    let largest = geometry
        .vertex_points
        .values()
        .map(|&pt| _radial(pt, origin, direction))
        .reduce(f64::max);
    match (tips, largest) {
        (Some(t), Some(l)) => t >= l - _tolerance(geometry) * 10.0,
        _ => false,
    }
}

// py: classifier/edm_features.py::_circle_fit @ bb4d7dfabdf7
pub fn _circle_fit(points: &[(f64, f64)]) -> Option<((f64, f64), f64)> {
    let n = points.len();
    if n < 3 {
        return None;
    }
    let nf = n as f64;
    let mx = py_sum_f64(points.iter().map(|p| p.0), 0.0) / nf;
    let my = py_sum_f64(points.iter().map(|p| p.1), 0.0) / nf;
    let suu = py_sum_f64(points.iter().map(|p| (p.0 - mx).powi(2)), 0.0);
    let svv = py_sum_f64(points.iter().map(|p| (p.1 - my).powi(2)), 0.0);
    let suv = py_sum_f64(points.iter().map(|p| (p.0 - mx) * (p.1 - my)), 0.0);
    let suuu = py_sum_f64(points.iter().map(|p| (p.0 - mx).powi(3)), 0.0);
    let svvv = py_sum_f64(points.iter().map(|p| (p.1 - my).powi(3)), 0.0);
    let suvv = py_sum_f64(points.iter().map(|p| (p.0 - mx) * (p.1 - my).powi(2)), 0.0);
    let svuu = py_sum_f64(points.iter().map(|p| (p.1 - my) * (p.0 - mx).powi(2)), 0.0);
    let determinant = suu * svv - suv * suv;
    if determinant.abs() <= 1e-18 {
        return None;
    }
    let a = (0.5 * (suuu + suvv) * svv - 0.5 * (svvv + svuu) * suv) / determinant;
    let b = (0.5 * (svvv + svuu) * suu - 0.5 * (suuu + suvv) * suv) / determinant;
    let centre = (a + mx, b + my);
    let radius = py_sum_f64(
        points
            .iter()
            .map(|p| sc_py::py_hypot(p.0 - centre.0, p.1 - centre.1)),
        0.0,
    ) / nf;
    Some((centre, radius))
}

// py: classifier/edm_features.py::_axis_key @ 2786587dd580
pub fn _axis_key(origin: (f64, f64, f64), direction: (f64, f64, f64)) -> AxisKey {
    let dir = _canonical(_unit(direction).unwrap_or(direction));
    let foot = _sub(origin, _scale(dir, _dot(origin, dir)));
    (
        [
            py_round0(py_round(dir.0, 6) * 1e6).unwrap_or(0),
            py_round0(py_round(dir.1, 6) * 1e6).unwrap_or(0),
            py_round0(py_round(dir.2, 6) * 1e6).unwrap_or(0),
        ],
        [
            py_round0(py_round(foot.0, 3) * 1e3).unwrap_or(0),
            py_round0(py_round(foot.1, 3) * 1e3).unwrap_or(0),
            py_round0(py_round(foot.2, 3) * 1e3).unwrap_or(0),
        ],
    )
}

// py: classifier/edm_features.py::_ring_patterns @ 829dfc819aed
pub fn _ring_patterns(
    geometry: &StepGeometry,
    known_axes: &mut BTreeSet<AxisKey>,
) -> Vec<JsonMap<String, Value>> {
    let diagonal = _diagonal(geometry);
    let tolerance = _tolerance(geometry);
    let area_tol = (diagonal * diagonal * 1e-6).max(1e-12);
    let mut groups: IndexMap<(String, i64, i64), Vec<&FaceFeature>> = IndexMap::new();
    for face in &geometry.face_features {
        if matches!(
            face.surface_type.as_str(),
            "other" | "bspline" | "extrusion"
        ) || (face.surface_type == "cylinder"
            && face.angular_span.unwrap_or(0.0) < PI - _SPAN_TOLERANCE)
        {
            let a_key = py_round0(face.area / area_tol).unwrap_or(0);
            let r_key = py_round0(py_round(face.radius.unwrap_or(0.0), 4) * 1e4).unwrap_or(0);
            groups
                .entry((face.surface_type.clone(), a_key, r_key))
                .or_default()
                .push(face);
        }
    }
    let mut patterns: Vec<JsonMap<String, Value>> = Vec::new();
    let two_pi = 2.0 * PI;
    for (_, members) in groups {
        if members.len() < 6 {
            continue;
        }
        let mut directions: Vec<(f64, f64, f64)> = Vec::new();
        for &face in &members {
            if let Some(edge_ids) = geometry.face_edges.get(&face.index) {
                for &edge in edge_ids {
                    if let Some(line) =
                        _line_direction(geometry, &geometry.edge_features[edge as usize])
                    {
                        directions.push(line);
                    }
                }
            }
        }
        if directions.is_empty() {
            continue;
        }
        let direction = _canonical(directions[0]);
        if directions
            .iter()
            .filter(|&&line| _parallel(line, direction))
            .count()
            < members.len()
        {
            continue;
        }
        let (u, v) = _basis(direction);
        let flat: Vec<(f64, f64)> = members
            .iter()
            .map(|f| (_dot(f.center, u), _dot(f.center, v)))
            .collect();
        let Some(((cx, cy), radius)) = _circle_fit(&flat) else {
            continue;
        };
        if radius <= tolerance * 100.0
            || flat
                .iter()
                .any(|&(x, y)| (sc_py::py_hypot(x - cx, y - cy) - radius).abs() > radius * 1e-3)
        {
            continue;
        }
        let angles: Vec<f64> = flat
            .iter()
            .map(|&(x, y)| py_mod_f64((y - cy).atan2(x - cx), two_pi).unwrap_or(0.0))
            .collect();
        let Some(count) = _angular_repeat_count(&angles) else {
            continue;
        };
        let level = py_sum_f64(members.iter().map(|f| _dot(f.center, direction)), 0.0)
            / (members.len() as f64);
        let origin = _add(_add(_scale(u, cx), _scale(v, cy)), _scale(direction, level));
        let key = _axis_key(origin, direction);
        if known_axes.contains(&key) {
            continue;
        }
        let mut member_ids: Vec<i64> = members.iter().map(|f| f.index).collect();
        member_ids.sort();
        let member_set: BTreeSet<i64> = member_ids.iter().copied().collect();
        if crate::spin_test::_is_closed_interior_cutout_ring(
            geometry,
            origin,
            direction,
            &member_set,
        ) {
            continue;
        }
        let span = _extent(&_face_points(geometry, &member_ids), direction);
        let mut m = JsonMap::new();
        m.insert(
            "id".to_string(),
            Value::String(format!("gear_teeth:{}", member_ids[0])),
        );
        m.insert("kind".to_string(), Value::String("gear_teeth".to_string()));
        m.insert("N".to_string(), Value::from(count));
        m.insert("face_ids".to_string(), serde_json::json!(member_ids));
        m.insert("axis_origin".to_string(), serde_json::json!(origin));
        m.insert("axis_direction".to_string(), serde_json::json!(direction));
        m.insert("pitch_diameter_estimate_mm".to_string(), Value::Null);
        m.insert(
            "face_width_mm".to_string(),
            r_json(span.map(|(lo, hi)| hi - lo), 6),
        );
        patterns.push(m);
        known_axes.insert(key);
    }
    patterns
}

// py: classifier/edm_features.py::_side_by_material @ 2a268ecf3513
pub fn _side_by_material(
    shape: &_Shape,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    points: &[(f64, f64, f64)],
    span: Option<(f64, f64)>,
) -> Option<&'static str> {
    let span = span?;
    if points.is_empty() {
        return None;
    }
    let mut radii: Vec<(f64, (f64, f64, f64))> = points
        .iter()
        .map(|&pt| (_radial(pt, origin, direction), pt))
        .collect();
    radii = py_sorted_by_key(radii, |item| PyFloat(item.0), false);
    let inner = radii[0].0;
    let outer = radii.last().unwrap().0;
    if outer - inner <= 1e-9 {
        return None;
    }
    let axis_point = _add(
        origin,
        _scale(direction, _dot(_sub(radii[0].1, origin), direction)),
    );
    let radial = _unit(_sub(radii[0].1, axis_point))?;
    let middle = (span.0 + span.1) / 2.0;
    let centre = _add(origin, _scale(direction, middle - _dot(origin, direction)));
    let probe = _add(centre, _scale(radial, inner - (outer - inner) * 0.1));
    let inside = shape.in_material(probe)?;
    Some(if inside { "external" } else { "internal" })
}

// py: classifier/edm_features.py::_teeth @ 18d659d5c6d3
pub fn _teeth(
    geometry: &StepGeometry,
    shape: &_Shape,
    spin_test: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let mut teeth: Vec<JsonMap<String, Value>> = Vec::new();
    let mut patterns: Vec<JsonMap<String, Value>> = spin_test
        .and_then(|st| st.get("manufacturing_features"))
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_object().cloned())
                .filter(|p| {
                    p.get("kind").and_then(|v| v.as_str()) == Some("gear_teeth")
                        && json_t3(p.get("axis_origin")).is_some()
                        && json_t3(p.get("axis_direction")).is_some()
                })
                .collect()
        })
        .unwrap_or_default();
    let mut known: BTreeSet<AxisKey> = patterns
        .iter()
        .filter_map(|p| {
            Some(_axis_key(
                json_t3(p.get("axis_origin"))?,
                json_t3(p.get("axis_direction"))?,
            ))
        })
        .collect();
    patterns.extend(_ring_patterns(geometry, &mut known));

    for pattern in patterns {
        if pattern.get("kind").and_then(|v| v.as_str()) != Some("gear_teeth") {
            continue;
        }
        let Some(raw_fids) = pattern
            .get("face_ids")
            .and_then(|v| v.as_array())
            .filter(|a| !a.is_empty())
        else {
            continue;
        };
        let Some(origin) = json_t3(pattern.get("axis_origin")) else {
            continue;
        };
        let Some(raw_dir) = json_t3(pattern.get("axis_direction")) else {
            continue;
        };
        let Some(direction) = _unit(raw_dir) else {
            continue;
        };
        let mut face_ids: Vec<i64> = raw_fids.iter().filter_map(|v| v.as_i64()).collect();
        face_ids.sort();
        let face_set: BTreeSet<i64> = face_ids.iter().copied().collect();
        if crate::spin_test::_is_closed_interior_cutout_ring(
            geometry,
            origin,
            direction,
            &face_set,
        ) {
            continue;
        }
        let span = _extent(&_face_points(geometry, &face_ids), direction);
        let region = _tooth_region(geometry, &pattern, direction);
        let region_vec: Vec<i64> = region.iter().copied().collect();
        let mut sampled: Vec<(f64, f64, f64)> = Vec::new();
        for &fid in &region_vec {
            if let Some(edge_ids) = geometry.face_edges.get(&fid) {
                for &edge in edge_ids {
                    sampled.extend(shape.edge_points(edge, 9));
                }
            }
        }
        if sampled.is_empty() {
            sampled = _face_points(geometry, &region_vec);
        }
        let points: Vec<(f64, f64, f64)> = sampled
            .into_iter()
            .filter(|&pt| {
                span.is_none_or(|(lo, hi)| {
                    let z = _dot(pt, direction);
                    z >= lo - 1e-6 && z <= hi + 1e-6
                })
            })
            .collect();
        let side: Option<String> = pattern
            .get("side")
            .and_then(|v| v.as_str())
            .map(str::to_string)
            .or_else(|| {
                if _teeth_at_outside(geometry, origin, direction, &points) {
                    Some("external".to_string())
                } else {
                    None
                }
            })
            .or_else(|| {
                _side_by_material(shape, origin, direction, &points, span).map(str::to_string)
            })
            .or_else(|| tooth_side(geometry, &pattern).map(str::to_string));

        let radii: Vec<f64> = points
            .iter()
            .map(|&pt| _radial(pt, origin, direction))
            .collect();
        let count = pattern.get("N").and_then(|v| v.as_i64()).unwrap_or(0);
        let diameter: Option<f64> = pattern
            .get("pitch_diameter_estimate_mm")
            .and_then(|v| v.as_f64())
            .filter(|&d| d != 0.0)
            .or_else(|| {
                if radii.is_empty() {
                    None
                } else {
                    let rmin = radii.iter().copied().fold(f64::INFINITY, f64::min);
                    let rmax = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                    _r(Some(rmin + rmax), 6)
                }
            });
        let mut through: Option<bool> = None;
        if !radii.is_empty() && span.is_some() && count > 0 {
            let (s0, s1) = span.unwrap();
            let middle = (s0 + s1) / 2.0;
            let centre = _add(origin, _scale(direction, middle - _dot(origin, direction)));
            let (u, v) = _basis(direction);
            let rmin = radii.iter().copied().fold(f64::INFINITY, f64::min);
            let rmax = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let ring = (rmin + rmax) / 2.0;
            let mut is_through = false;
            for k in 0..(4 * count) {
                let angle = (k as f64) * PI / (2.0 * count as f64);
                let probe = _add(
                    centre,
                    _add(_scale(u, ring * angle.cos()), _scale(v, ring * angle.sin())),
                );
                if shape.ray_hit(probe, direction).is_none()
                    && shape.ray_hit(probe, _scale(direction, -1.0)).is_none()
                {
                    is_through = true;
                    break;
                }
            }
            through = Some(is_through);
        }
        let (root, tip) = if radii.is_empty() {
            (None, None)
        } else {
            let rmin = radii.iter().copied().fold(f64::INFINITY, f64::min);
            let rmax = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if side.as_deref() == Some("internal") {
                (Some(rmax), Some(rmin))
            } else {
                (Some(rmin), Some(rmax))
            }
        };
        let face_width = pattern.get("face_width_mm").and_then(|v| v.as_f64());
        if let (Some(fw), Some(diam)) = (face_width, diameter) {
            if fw != 0.0
                && diam != 0.0
                && count > 0
                && fw < _MIN_FACE_WIDTH_MODULES * diam / (count as f64)
            {
                continue;
            }
        }
        let region_edges: Vec<i64> = region
            .iter()
            .filter_map(|fid| geometry.face_edges.get(fid))
            .flat_map(|edges| edges.iter().copied())
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let mut item = JsonMap::new();
        item.insert(
            "pattern_id".to_string(),
            pattern.get("id").cloned().unwrap_or(Value::Null),
        );
        item.insert(
            "side".to_string(),
            match side {
                Some(s) => Value::String(s),
                None => Value::Null,
            },
        );
        item.insert("count".to_string(), Value::from(count));
        item.insert(
            "pitch_diameter_estimate_mm".to_string(),
            match diameter {
                Some(d) => serde_json::json!(d),
                None => Value::Null,
            },
        );
        item.insert(
            "module_estimate_mm".to_string(),
            if let Some(d) = diameter.filter(|&d| d != 0.0 && count > 0) {
                r_json(Some(d / (count as f64)), 6)
            } else {
                Value::Null
            },
        );
        item.insert(
            "face_width_mm".to_string(),
            pattern.get("face_width_mm").cloned().unwrap_or(Value::Null),
        );
        item.insert("root_radius_mm".to_string(), r_json(root, 6));
        item.insert("tip_radius_mm".to_string(), r_json(tip, 6));
        item.insert(
            "axis".to_string(),
            serde_json::json!([
                py_round(direction.0, 6),
                py_round(direction.1, 6),
                py_round(direction.2, 6)
            ]),
        );
        item.insert(
            "axis_origin".to_string(),
            serde_json::json!([
                py_round(origin.0, 6),
                py_round(origin.1, 6),
                py_round(origin.2, 6)
            ]),
        );
        item.insert(
            "through".to_string(),
            match through {
                Some(b) => Value::Bool(b),
                None => Value::Null,
            },
        );
        item.insert("face_ids".to_string(), serde_json::json!(region_vec));
        item.insert("edge_ids".to_string(), serde_json::json!(region_edges));
        teeth.push(item);
    }
    teeth
}

// ---------------------------------------------------------------------------
// Stage 1: geometry

// py: classifier/edm_features.py::detect_edm_geometry @ 5b08232b663e
pub fn detect_edm_geometry(
    geometry: &StepGeometry,
    spin_test: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let shape = _Shape::__init__(geometry);
    let teeth = _teeth(geometry, &shape, spin_test);
    let tooth_faces: BTreeSet<i64> = teeth
        .iter()
        .filter_map(|item| item.get("face_ids").and_then(|v| v.as_array()))
        .flat_map(|arr| arr.iter().filter_map(|v| v.as_i64()))
        .collect();
    let corners: Vec<CornerRecord> = _corners(geometry, &shape)
        .into_iter()
        .filter(|corner| !corner.face_ids.iter().any(|f| tooth_faces.contains(f)))
        .collect();
    let mut profiles = if corners.is_empty() {
        Vec::new()
    } else {
        _profiles(geometry, &shape, &corners)
    };
    // py: `shape.mesh()` raises RuntimeError in _teeth, _corners or _profiles (no try there).
    if let Some(exc) = shape.mesh_error.lock().unwrap().take() {
        return Err(exc);
    }
    let tol = _tolerance(geometry);
    let full_holes = _full_hole_keys(geometry, tol);
    let hole_faces: BTreeSet<i64> = geometry
        .face_features
        .iter()
        .filter(|face| {
            face.surface_type == "cylinder"
                && face.concave == Some(true)
                && face.axis_direction.is_some()
                && face.axis_origin.is_some()
                && face.radius.is_some_and(|r| r != 0.0)
                && full_holes.contains(&_cylinder_key(face, tol))
        })
        .map(|face| face.index)
        .collect();
    let rest = detect_rest_levels(geometry, &corners, &hole_faces);
    let mould_cavities = _mould_cavities(geometry, &shape);
    for profile in &mut profiles {
        let p_faces: BTreeSet<i64> = profile
            .get("face_ids")
            .and_then(|v| v.as_array())
            .map(|arr| arr.iter().filter_map(|v| v.as_i64()).collect())
            .unwrap_or_default();
        let is_teeth = !tooth_faces.is_disjoint(&p_faces);
        let is_bore = profile
            .get("bore")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let is_through = profile
            .get("through")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let width_mm = profile.get("width_mm").and_then(|v| v.as_f64());
        let min_corner_r = profile
            .get("min_corner_radius_mm")
            .and_then(|v| v.as_f64())
            .filter(|r| r.is_finite() && *r > 1e-6);
        let has_width = width_mm.is_some();
        // A blind obround/rounded slot whose semicircular ends have radius ~= width/2 (d2o#2318,
        // e.g. PT-013009 backing_bar 3.0 mm wide x 0.976 mm deep blind slot with R1.5 ends) is a
        // millable blind slot, NOT an internal bore keyway.
        let is_rounded_blind_slot = !is_through
            && min_corner_r.is_some_and(|r| width_mm.is_some_and(|w| 2.0 * r >= w - 0.05));
        profile.insert("teeth".to_string(), Value::Bool(is_teeth));
        profile.insert(
            "keyway".to_string(),
            Value::Bool(is_bore && has_width && !is_teeth && !is_rounded_blind_slot),
        );
    }
    let mut out = JsonMap::new();
    out.insert(
        "version".to_string(),
        Value::String(EDM_FEATURES_VERSION.to_string()),
    );
    out.insert("profiles".to_string(), serde_json::json!(profiles));
    out.insert("teeth".to_string(), serde_json::json!(teeth));
    out.insert("rest".to_string(), Value::Object(rest));
    out.insert("mould_cavities".to_string(), serde_json::json!(mould_cavities));
    Ok(out)
}

// ---------------------------------------------------------------------------
// Stage 2: the verdict against the owned cutters

// py: classifier/edm_features.py::_number @ 4111f7b42aba
pub fn _number(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    if v.is_boolean() {
        return None;
    }
    let number = match v {
        Value::Number(n) => n.as_f64()?,
        Value::String(s) => s.trim().parse::<f64>().ok()?,
        _ => return None,
    };
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

// py: classifier/edm_features.py::parse_owned_cutters @ 385a99900aa3
pub fn parse_owned_cutters(raw: Option<&Value>) -> ScResult<Option<Vec<JsonMap<String, Value>>>> {
    let Some(raw_val) = raw else {
        return Ok(None);
    };
    if raw_val.is_null() {
        return Ok(None);
    }
    let parsed_storage: Value;
    let list_val: &Value = if let Some(s) = raw_val.as_str() {
        parsed_storage = serde_json::from_str(s).map_err(|_| {
            ScError::ValueError("owned_milling_cutters must be a JSON list".to_string())
        })?;
        &parsed_storage
    } else {
        raw_val
    };
    let Some(items) = list_val.as_array() else {
        return Err(ScError::ValueError(
            "owned_milling_cutters must be a JSON list".to_string(),
        ));
    };
    let mut cutters = Vec::new();
    for item_val in items {
        let Some(item) = item_val.as_object() else {
            continue;
        };
        let mut category = item
            .get("category")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_string();
        if category == "indexable_end_mill" {
            category = END_MILL.to_string();
        }
        let diameter_mm = _number(item.get("diameter_mm"));
        if (category == END_MILL || category == BALL_END_MILL || category == DRILL)
            && diameter_mm.is_none()
        {
            continue;
        }
        let mut cutter = JsonMap::new();
        cutter.insert(
            "id".to_string(),
            item.get("id").cloned().unwrap_or(Value::Null),
        );
        cutter.insert("category".to_string(), Value::String(category));
        cutter.insert(
            "name".to_string(),
            item.get("name").cloned().unwrap_or(Value::Null),
        );
        cutter.insert(
            "diameter_mm".to_string(),
            match diameter_mm {
                Some(v) => serde_json::json!(v),
                None => Value::Null,
            },
        );
        cutter.insert(
            "reach_mm".to_string(),
            match _number(item.get("reach_mm")) {
                Some(v) => serde_json::json!(v),
                None => Value::Null,
            },
        );
        cutter.insert(
            "width_mm".to_string(),
            match _number(item.get("width_mm")) {
                Some(v) => serde_json::json!(v),
                None => Value::Null,
            },
        );
        cutter.insert(
            "module_mm".to_string(),
            match _number(item.get("module_mm")) {
                Some(v) => serde_json::json!(v),
                None => Value::Null,
            },
        );
        cutter.insert(
            "max_hardness_hrc".to_string(),
            match _number(item.get("max_hardness_hrc")) {
                Some(v) => serde_json::json!(v),
                None => Value::Null,
            },
        );
        cutters.push(cutter);
    }
    Ok(Some(cutters))
}

// py: classifier/edm_features.py::_tool @ fbf401007277
pub fn _tool(cutter: Option<&JsonMap<String, Value>>) -> Value {
    let Some(c) = cutter else {
        return Value::Null;
    };
    let mut out = JsonMap::new();
    out.insert(
        "id".to_string(),
        c.get("id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "kind".to_string(),
        c.get("category").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "diameter_mm".to_string(),
        c.get("diameter_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "reach_mm".to_string(),
        c.get("reach_mm").cloned().unwrap_or(Value::Null),
    );
    if let Some(w) = c
        .get("width_mm")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
    {
        out.insert("width_mm".to_string(), serde_json::json!(w));
    }
    if let Some(m) = c
        .get("module_mm")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
    {
        out.insert("module_mm".to_string(), serde_json::json!(m));
    }
    Value::Object(out)
}

// py: classifier/edm_features.py::_usable @ 09862c79f1e2
pub fn _usable(
    cutters: &[JsonMap<String, Value>],
    hardness_hrc: Option<f64>,
) -> Vec<JsonMap<String, Value>> {
    cutters
        .iter()
        .filter(|cutter| {
            let Some(h) = hardness_hrc else {
                return true;
            };
            let Some(max_h) = cutter.get("max_hardness_hrc").and_then(|v| v.as_f64()) else {
                return true;
            };
            max_h >= h
        })
        .cloned()
        .collect()
}

// py: classifier/edm_features.py::_reaches @ 7f93f52528c8
pub fn _reaches(cutter: &JsonMap<String, Value>, depth: Option<f64>) -> bool {
    let Some(depth) = depth else {
        return true;
    };
    let Some(reach) = cutter.get("reach_mm").and_then(|v| v.as_f64()) else {
        return true;
    };
    reach >= depth - 1e-6
}

fn cutter_diam(c: &JsonMap<String, Value>) -> f64 {
    c.get("diameter_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
}

// py: classifier/edm_features.py::_profile_verdict @ 6b98f855e667
pub fn _profile_verdict(
    profile: &JsonMap<String, Value>,
    mills: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let width = profile.get("width_mm").and_then(|v| v.as_f64());
    let fitting: Vec<&JsonMap<String, Value>> = mills
        .iter()
        .filter(|mill| width.is_none_or(|w| cutter_diam(mill) <= w + 1e-6))
        .collect();
    if let Some(w) = width {
        if fitting.is_empty() {
            let smallest = py_min_by_key(mills.iter(), |m| PyFloat(cutter_diam(m)));
            let mut out = JsonMap::new();
            out.insert(
                "rule".to_string(),
                Value::String("slot_width_below_tool".to_string()),
            );
            out.insert("value".to_string(), serde_json::json!(w));
            out.insert(
                "limit".to_string(),
                smallest
                    .and_then(|s| s.get("diameter_mm").cloned())
                    .unwrap_or(Value::Null),
            );
            out.insert("tool".to_string(), _tool(smallest));
            return Some(out);
        }
    }
    let approaches = profile
        .get("approaches")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let closed = profile
        .get("closed")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let slot_like = closed || width.is_some();
    if slot_like && approaches.is_empty() && !_floor_reached(profile) {
        let mut out = JsonMap::new();
        out.insert(
            "rule".to_string(),
            Value::String("no_tool_access".to_string()),
        );
        out.insert("value".to_string(), Value::Null);
        out.insert("limit".to_string(), Value::Null);
        out.insert("tool".to_string(), Value::Null);
        return Some(out);
    }
    let depth = if slot_like {
        approaches
            .iter()
            .filter_map(|a| a.get("depth_mm").and_then(|v| v.as_f64()))
            .reduce(f64::min)
    } else {
        None
    };
    if let Some(d) = depth {
        if !fitting.iter().any(|mill| _reaches(mill, Some(d))) {
            let longest = py_max_by_key(fitting.iter().copied(), |m| {
                PyFloat(m.get("reach_mm").and_then(|v| v.as_f64()).unwrap_or(0.0))
            });
            let mut out = JsonMap::new();
            out.insert(
                "rule".to_string(),
                Value::String("depth_beyond_reach".to_string()),
            );
            out.insert("value".to_string(), serde_json::json!(d));
            out.insert(
                "limit".to_string(),
                longest
                    .and_then(|l| l.get("reach_mm").cloned())
                    .unwrap_or(Value::Null),
            );
            out.insert("tool".to_string(), _tool(longest));
            return Some(out);
        }
    }
    let open_along_axis = profile
        .get("open_along_axis")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let corners_arr = profile
        .get("corners")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let mut failing: Vec<JsonMap<String, Value>> = Vec::new();
    for corner_val in corners_arr {
        let Some(corner) = corner_val.as_object() else {
            continue;
        };
        if let Some(option) = corner.get("floor_option").and_then(|v| v.as_object()) {
            let opt_depth = option.get("depth_mm").and_then(|v| v.as_f64());
            let opt_width = option.get("width_mm").and_then(|v| v.as_f64());
            if mills.iter().any(|mill| {
                _reaches(mill, opt_depth)
                    && opt_width.is_none_or(|ow| cutter_diam(mill) <= ow + 1e-6)
            }) {
                continue;
            }
        }
        let reach = corner.get("length_mm").and_then(|v| v.as_f64());
        let c_rad = corner
            .get("radius_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        if open_along_axis
            && fitting
                .iter()
                .any(|mill| cutter_diam(mill) / 2.0 <= c_rad + 1e-6 && _reaches(mill, reach))
        {
            continue;
        }
        failing.push(corner.clone());
    }
    if failing.is_empty() {
        return None;
    }
    let corner = py_min_by_key(failing, |item| {
        PyFloat(
            item.get("radius_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0),
        )
    })
    .unwrap();
    let candidates: Vec<&JsonMap<String, Value>> = if open_along_axis {
        let c_len = corner.get("length_mm").and_then(|v| v.as_f64());
        fitting
            .iter()
            .copied()
            .filter(|mill| _reaches(mill, c_len))
            .collect()
    } else if !slot_like {
        fitting
    } else {
        Vec::new()
    };
    let smallest = py_min_by_key(candidates, |m| PyFloat(cutter_diam(m)));
    let mut out = JsonMap::new();
    out.insert(
        "rule".to_string(),
        Value::String("corner_radius_below_tool".to_string()),
    );
    out.insert(
        "value".to_string(),
        corner.get("radius_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "limit".to_string(),
        r_json(smallest.map(|s| cutter_diam(s) / 2.0), 6),
    );
    out.insert("tool".to_string(), _tool(smallest));
    out.insert("corner".to_string(), Value::Object(corner));
    Some(out)
}

// py: classifier/edm_features.py::_floor_reached @ 48dd6a16002c
pub fn _floor_reached(profile: &JsonMap<String, Value>) -> bool {
    let Some(corners) = profile
        .get("corners")
        .and_then(|v| v.as_array())
        .filter(|a| !a.is_empty())
    else {
        return false;
    };
    corners.iter().all(|c| {
        c.as_object()
            .and_then(|m| m.get("floor_option"))
            .is_some_and(|v| !v.is_null())
    })
}

// py: classifier/edm_features.py::_certain_verdict @ f944a977c955
pub fn _certain_verdict(profile: &JsonMap<String, Value>) -> Option<JsonMap<String, Value>> {
    let closed = profile
        .get("closed")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let slot_like = closed || profile.get("width_mm").is_some_and(|v| !v.is_null());
    let has_approaches = profile
        .get("approaches")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    if slot_like && !has_approaches && !_floor_reached(profile) {
        let mut out = JsonMap::new();
        out.insert(
            "rule".to_string(),
            Value::String("no_tool_access".to_string()),
        );
        out.insert("value".to_string(), Value::Null);
        out.insert("limit".to_string(), Value::Null);
        out.insert("tool".to_string(), Value::Null);
        return Some(out);
    }
    if let Some(corners) = profile.get("corners").and_then(|v| v.as_array()) {
        for corner_val in corners {
            let Some(corner) = corner_val.as_object() else {
                continue;
            };
            let r = corner
                .get("radius_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(1.0);
            let no_floor = corner.get("floor_option").is_none_or(|v| v.is_null());
            if r <= 1e-9 && no_floor {
                let mut out = JsonMap::new();
                out.insert(
                    "rule".to_string(),
                    Value::String("corner_radius_below_tool".to_string()),
                );
                out.insert("value".to_string(), serde_json::json!(0.0));
                out.insert("limit".to_string(), Value::Null);
                out.insert("tool".to_string(), Value::Null);
                out.insert("corner".to_string(), Value::Object(corner.clone()));
                return Some(out);
            }
        }
    }
    None
}

// py: classifier/edm_features.py::_corner_leftover @ b9ce794062fa
pub fn _corner_leftover(corner: &JsonMap<String, Value>, tool_radius: Option<f64>) -> (f64, f64) {
    let deg = corner
        .get("empty_angle_deg")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
        .unwrap_or(90.0);
    let angle = deg.to_radians();
    let Some(tool_radius) = tool_radius else {
        return (0.0, 0.0);
    };
    if angle <= 0.0 || angle >= PI {
        return (0.0, 0.0);
    }
    let cot = 1.0 / (angle / 2.0).tan();
    let area = |radius: f64| -> f64 { radius * radius * (cot - (PI - angle) / 2.0) };
    let radius = corner
        .get("radius_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    if tool_radius <= radius {
        return (0.0, 0.0);
    }
    (
        (area(tool_radius) - area(radius)).max(0.0),
        2.0 * (tool_radius - radius) * cot,
    )
}

// py: classifier/edm_features.py::_kind @ c6da3978ab7c
pub fn _kind(profile: &JsonMap<String, Value>, rule: &str) -> &'static str {
    if profile
        .get("keyway")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
    {
        return "keyway";
    }
    let closed = profile
        .get("closed")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let through = profile
        .get("through")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    if matches!(
        rule,
        "slot_width_below_tool" | "depth_beyond_reach" | "no_tool_access"
    ) {
        if !through
            && rule == "slot_width_below_tool"
            && profile
                .get("width_mm")
                .and_then(|v| v.as_f64())
                .is_some_and(|w| w > 0.0 && w < 1.0)
        {
            return SINKER_OVERFLOW_GROOVE_KIND;
        }
        return if closed && !through {
            "deep_rib_slot"
        } else {
            "narrow_slot"
        };
    }
    if closed && through {
        return "non_round_through_hole";
    }
    "sharp_internal_corner"
}

// py: classifier/edm_features.py::_start_hole @ f18d5ec9b216
pub fn _start_hole(
    _profile_like: &JsonMap<String, Value>,
    drills: Option<&[JsonMap<String, Value>]>,
    family: Option<&str>,
    spin_axis: Option<((f64, f64, f64), (f64, f64, f64))>,
    point: Option<(f64, f64, f64)>,
    max_diameter: Option<f64>,
    length: Option<f64>,
    axis: (f64, f64, f64),
) -> JsonMap<String, Value> {
    let mut made_by = "cnc_milling";
    if matches!(family, Some("turning" | "turn_mill")) {
        if let (Some((origin, direction)), Some(pt)) = (spin_axis, point) {
            let offset = _sub(pt, origin);
            let radial = _norm(_sub(offset, _scale(direction, _dot(offset, direction))));
            if radial <= max_diameter.unwrap_or(0.0).max(1e-6) * 1e-3 + 1e-6
                && _parallel(direction, axis)
            {
                made_by = "cnc_turning";
            }
        }
    }
    let mut diameter_val = Value::Null;
    let mut tool_val = Value::Null;
    if let (Some(drills), Some(max_d)) = (drills, max_diameter.filter(|&d| d != 0.0)) {
        let fitting: Vec<&JsonMap<String, Value>> = drills
            .iter()
            .filter(|drill| cutter_diam(drill) < max_d - 1e-6 && _reaches(drill, length))
            .collect();
        if let Some(drill) = py_max_by_key(fitting, |item| PyFloat(cutter_diam(item))) {
            diameter_val = drill.get("diameter_mm").cloned().unwrap_or(Value::Null);
            tool_val = _tool(Some(drill));
        }
    }
    let mut hole = JsonMap::new();
    hole.insert("needed".to_string(), Value::Bool(true));
    hole.insert("diameter_mm".to_string(), diameter_val);
    hole.insert("max_diameter_mm".to_string(), r_json(max_diameter, 6));
    hole.insert(
        "point".to_string(),
        match point {
            Some((x, y, z)) => serde_json::json!([x, y, z]),
            None => Value::Null,
        },
    );
    hole.insert(
        "axis".to_string(),
        serde_json::json!([axis.0, axis.1, axis.2]),
    );
    hole.insert(
        "length_mm".to_string(),
        match length {
            Some(l) => serde_json::json!(l),
            None => Value::Null,
        },
    );
    hole.insert("made_by".to_string(), Value::String(made_by.to_string()));
    hole.insert("tool".to_string(), tool_val);
    hole
}

// py: classifier/edm_features.py::edm_features_block @ c38582129a1a
pub fn edm_features_block(
    classification: &JsonMap<String, Value>,
    cutters: Option<&[JsonMap<String, Value>]>,
    hardness_hrc: Option<f64>,
) -> Option<JsonMap<String, Value>> {
    let geometry = classification
        .get("edm_geometry")
        .and_then(|v| v.as_object())?;
    if geometry.get("version").and_then(|v| v.as_str()) != Some(EDM_FEATURES_VERSION) {
        return None;
    }
    if !classification_is_conductive(classification) {
        let mut out = JsonMap::new();
        out.insert("version".to_string(), Value::from(BLOCK_VERSION));
        out.insert("cutters_checked".to_string(), Value::Bool(cutters.is_some()));
        out.insert(
            "hardness_hrc".to_string(),
            match hardness_hrc {
                Some(h) => serde_json::json!(h),
                None => Value::Null,
            },
        );
        out.insert("features".to_string(), serde_json::json!(Vec::<Value>::new()));
        out.insert("measures".to_string(), serde_json::json!(Vec::<Value>::new()));
        return Some(out);
    }
    let family = classification.get("family").and_then(|v| v.as_str());
    let usable = cutters.map(|cs| _usable(cs, hardness_hrc));
    let mills: Vec<JsonMap<String, Value>> = usable
        .as_ref()
        .map(|u| {
            u.iter()
                .filter(|c| c.get("category").and_then(|v| v.as_str()) == Some(END_MILL))
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    let balls: Vec<JsonMap<String, Value>> = usable
        .as_ref()
        .map(|u| {
            u.iter()
                .filter(|c| c.get("category").and_then(|v| v.as_str()) == Some(BALL_END_MILL))
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    let drills: Option<Vec<JsonMap<String, Value>>> = usable.as_ref().map(|u| {
        u.iter()
            .filter(|c| c.get("category").and_then(|v| v.as_str()) == Some(DRILL))
            .cloned()
            .collect()
    });
    let spin_axis = _spin_axis(classification);
    let mut features: Vec<JsonMap<String, Value>> = Vec::new();
    let mut measures: Vec<JsonMap<String, Value>> = Vec::new();
    let profiles_arr = geometry
        .get("profiles")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let teeth_arr = geometry
        .get("teeth")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();

    for profile_val in &profiles_arr {
        let Some(profile) = profile_val.as_object() else {
            continue;
        };
        if profile
            .get("teeth")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            continue;
        }
        let is_keyway = profile
            .get("keyway")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let mut verdict = if is_keyway {
            _keyway_verdict(profile, usable.as_deref())
        } else if usable.is_some() {
            _profile_verdict(profile, &mills)
        } else {
            _certain_verdict(profile)
        };
        if is_keyway
            && usable.is_none()
            && verdict
                .as_ref()
                .and_then(|v| v.get("rule"))
                .and_then(|v| v.as_str())
                != Some("blind_keyway")
        {
            verdict = None;
        }
        let mut meas = JsonMap::new();
        for key in [
            "profile_id",
            "axis",
            "through",
            "closed",
            "depth_mm",
            "width_mm",
            "min_corner_radius_mm",
            "cut_length_mm",
            "face_ids",
        ] {
            meas.insert(
                key.to_string(),
                profile.get(key).cloned().unwrap_or(Value::Null),
            );
        }
        measures.push(meas);
        if let Some(ref v) = verdict {
            features.push(_profile_feature(
                profile,
                v,
                &mills,
                drills.as_deref(),
                family,
                spin_axis,
            ));
        }
    }
    for item_val in &teeth_arr {
        let Some(item) = item_val.as_object() else {
            continue;
        };
        let verdict = _teeth_verdict(item, usable.as_deref(), classification);
        let mut meas = JsonMap::new();
        meas.insert(
            "teeth_id".to_string(),
            item.get("pattern_id").cloned().unwrap_or(Value::Null),
        );
        for key in [
            "side",
            "count",
            "module_estimate_mm",
            "through",
            "face_width_mm",
        ] {
            meas.insert(
                key.to_string(),
                item.get(key).cloned().unwrap_or(Value::Null),
            );
        }
        measures.push(meas);
        if let Some(ref v) = verdict {
            features.push(_teeth_feature(item, v));
        }
    }
    let mould_cavities_arr = geometry
        .get("mould_cavities")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    for cavity_val in &mould_cavities_arr {
        let Some(cavity) = cavity_val.as_object() else {
            continue;
        };
        if let Some(verdict) = _mould_cavity_verdict(cavity, &mills, &balls, usable.is_some()) {
            features.push(_mould_cavity_feature(cavity, &verdict));
        }
    }
    features = _merge_overlaps(features);
    if usable.is_some() {
        let gap_feats = _gap_features(
            geometry.get("rest").and_then(|v| v.as_object()),
            &profiles_arr,
            &teeth_arr,
            &mills,
            &features,
        );
        features.extend(gap_feats);
    }
    for (idx, feature) in features.iter_mut().enumerate() {
        feature.insert(
            "feature_id".to_string(),
            Value::String(format!("edm-{}", idx + 1)),
        );
        feature.shift_remove("_floor_corners_only");
    }
    let mut out = JsonMap::new();
    out.insert("version".to_string(), Value::from(BLOCK_VERSION));
    out.insert("cutters_checked".to_string(), Value::Bool(usable.is_some()));
    out.insert(
        "hardness_hrc".to_string(),
        match hardness_hrc {
            Some(h) => serde_json::json!(h),
            None => Value::Null,
        },
    );
    out.insert("features".to_string(), serde_json::json!(features));
    out.insert("measures".to_string(), serde_json::json!(measures));
    Some(out)
}

// py: classifier/edm_features.py::_gap_features @ 2987ecf1fb7f
pub fn _gap_features(
    rest: Option<&JsonMap<String, Value>>,
    profiles: &[Value],
    teeth: &[Value],
    mills: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let Some(rest) = rest else {
        return Vec::new();
    };
    if rest.get("version").and_then(|v| v.as_str()) != Some(REST_VERSION) {
        return Vec::new();
    }
    let mut known: BTreeSet<i64> = BTreeSet::new();
    for feature in features {
        if let Some(kind) = feature.get("kind").and_then(|v| v.as_str()) {
            if GAP_KINDS.contains(&kind) {
                if let Some(fids) = feature.get("face_ids").and_then(|v| v.as_array()) {
                    for f in fids {
                        if let Some(id) = f.as_i64() {
                            known.insert(id);
                        }
                    }
                }
            }
        }
    }
    for item in teeth {
        if let Some(fids) = item.get("face_ids").and_then(|v| v.as_array()) {
            for f in fids {
                if let Some(id) = f.as_i64() {
                    known.insert(id);
                }
            }
        }
    }
    for profile in profiles {
        if profile
            .get("keyway")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            if let Some(fids) = profile.get("face_ids").and_then(|v| v.as_array()) {
                for f in fids {
                    if let Some(id) = f.as_i64() {
                        known.insert(id);
                    }
                }
            }
        }
    }
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let sorted_mills = py_sorted_by_key(mills.to_vec(), |item| PyFloat(cutter_diam(item)), false);
    let levels = rest
        .get("levels")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    for level_val in &levels {
        let Some(level) = level_val.as_object() else {
            continue;
        };
        let heights: Vec<f64> = level
            .get("wall_heights")
            .and_then(|v| v.as_object())
            .map(|m| m.values().filter_map(|v| v.as_f64()).collect())
            .unwrap_or_default();
        let min_h = heights.iter().copied().reduce(f64::min);
        let max_h = heights.iter().copied().reduce(f64::max);
        let mut places: Vec<(usize, usize, JsonMap<String, Value>)> = Vec::new();
        for (mill_idx, mill) in sorted_mills.iter().enumerate() {
            if let Some(mh) = min_h {
                if !_reaches(mill, Some(mh)) {
                    continue;
                }
            }
            let smaller: BTreeSet<i64> = places
                .iter()
                .filter_map(|(_, _, p)| p.get("wall_face_ids").and_then(|v| v.as_array()))
                .flat_map(|arr| arr.iter().filter_map(|v| v.as_i64()))
                .collect();
            for (idx, place) in rest_places(level, cutter_diam(mill) / 2.0)
                .into_iter()
                .enumerate()
            {
                let number = idx + 1;
                let p_depth = place.get("depth_mm").and_then(|v| v.as_f64());
                let first_idx = sorted_mills.iter().position(|item| _reaches(item, p_depth));
                let p_faces: BTreeSet<i64> = place
                    .get("wall_face_ids")
                    .and_then(|v| v.as_array())
                    .map(|arr| arr.iter().filter_map(|v| v.as_i64()).collect())
                    .unwrap_or_default();
                if first_idx == Some(mill_idx) && smaller.is_disjoint(&p_faces) {
                    places.push((number, mill_idx, place));
                }
            }
            if max_h.is_none_or(|mh| _reaches(mill, Some(mh))) {
                break;
            }
        }
        for (number, mill_idx, place) in places {
            let mill = &sorted_mills[mill_idx];
            let p_faces: BTreeSet<i64> = place
                .get("wall_face_ids")
                .and_then(|v| v.as_array())
                .map(|arr| arr.iter().filter_map(|v| v.as_i64()).collect())
                .unwrap_or_default();
            if !known.is_disjoint(&p_faces) {
                continue;
            }
            let area = place
                .get("area_mm2")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let height = place
                .get("depth_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let cut_len = place
                .get("cut_length_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let axis_arr: Vec<f64> = level
                .get("axis")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|x| x.as_f64()).collect())
                .unwrap_or_default();
            let axis_rounded: Vec<f64> = axis_arr.iter().map(|&x| py_round(x, 6)).collect();
            let axis_str: String = axis_arr
                .iter()
                .map(|&x| py_format("g", x).unwrap_or_else(|_| format!("{x}")))
                .collect::<Vec<_>>()
                .join("/");
            let lvl_mm = level
                .get("level_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let lvl_str = py_format("g", lvl_mm).unwrap_or_else(|_| format!("{lvl_mm}"));
            let diam_str = py_format("g", cutter_diam(mill))
                .unwrap_or_else(|_| format!("{}", cutter_diam(mill)));

            let mut start_hole = JsonMap::new();
            start_hole.insert("needed".to_string(), Value::Bool(false));
            let mut binding = JsonMap::new();
            binding.insert(
                "rule".to_string(),
                Value::String("gap_width_below_tool".to_string()),
            );
            binding.insert(
                "value".to_string(),
                place.get("width_mm").cloned().unwrap_or(Value::Null),
            );
            binding.insert(
                "limit".to_string(),
                mill.get("diameter_mm").cloned().unwrap_or(Value::Null),
            );
            binding.insert("tool".to_string(), _tool(Some(mill)));

            let mut feat = JsonMap::new();
            feat.insert("feature_id".to_string(), Value::Null);
            feat.insert("kind".to_string(), Value::String("narrow_gap".to_string()));
            feat.insert("method".to_string(), Value::String(SINKER_EDM.to_string()));
            feat.insert("through".to_string(), Value::Bool(false));
            feat.insert("axis".to_string(), serde_json::json!(axis_rounded));
            feat.insert("depth_mm".to_string(), r_json(Some(height), 6));
            feat.insert("cut_length_mm".to_string(), serde_json::json!(0.0));
            feat.insert("contours".to_string(), Value::from(1));
            feat.insert(
                "burn_volume_mm3".to_string(),
                r_json(Some(area * height), 3),
            );
            feat.insert(
                "burn_area_mm2".to_string(),
                r_json(Some(cut_len * height + area), 3),
            );
            feat.insert("min_corner_radius_mm".to_string(), Value::Null);
            feat.insert(
                "width_mm".to_string(),
                place.get("width_mm").cloned().unwrap_or(Value::Null),
            );
            feat.insert("area_mm2".to_string(), serde_json::json!(area));
            feat.insert("start_hole".to_string(), Value::Object(start_hole));
            feat.insert("binding_limit".to_string(), Value::Object(binding));
            feat.insert("milling_option".to_string(), Value::Null);
            feat.insert(
                "face_ids".to_string(),
                place
                    .get("wall_face_ids")
                    .cloned()
                    .unwrap_or(Value::Array(Vec::new())),
            );
            feat.insert("edge_ids".to_string(), Value::Array(Vec::new()));
            feat.insert(
                "source".to_string(),
                Value::String(format!("rest:{axis_str}:{lvl_str}:d{diam_str}:{number}")),
            );
            out.push(feat);
        }
    }
    out
}

// py: classifier/edm_features.py::_spin_axis @ 97320539f262
pub fn _spin_axis(
    classification: &JsonMap<String, Value>,
) -> Option<((f64, f64, f64), (f64, f64, f64))> {
    let spin = classification
        .get("spin_test")
        .and_then(|v| v.as_object())?;
    let axis = spin.get("best_axis").and_then(|v| v.as_object())?;
    let origin = json_t3(axis.get("origin"))?;
    let direction = json_t3(axis.get("direction"))?;
    Some((origin, direction))
}

// py: classifier/edm_features.py::_keyway_verdict @ 82c97ee32067
pub fn _keyway_verdict(
    profile: &JsonMap<String, Value>,
    usable: Option<&[JsonMap<String, Value>]>,
) -> Option<JsonMap<String, Value>> {
    if !profile
        .get("through")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
    {
        // A blind slot/bore profile with rounded corners (`min_corner_radius_mm > 0`, e.g.
        // PT-013009 backing_bar 0.976 mm deep x 3.0 mm wide blind slot with R1.5 ends, d2o#2318)
        // must be checked for end-mill machinability rather than unconditionally tagged
        // `blind_keyway` -> Sinker EDM. Keep `blind_keyway` strictly for sharp-cornered or
        // otherwise unmillable internal blind bore keyways.
        let min_corner_r = profile
            .get("min_corner_radius_mm")
            .and_then(|v| v.as_f64())
            .filter(|r| r.is_finite() && *r > 1e-6);
        let open_along = profile
            .get("open_along_axis")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        if let Some(min_r) = min_corner_r {
            if open_along {
                if let Some(usable_tools) = usable {
                    let mills: Vec<JsonMap<String, Value>> = usable_tools
                        .iter()
                        .filter(|c| c.get("category").and_then(|v| v.as_str()) == Some(END_MILL))
                        .cloned()
                        .collect();
                    if profile.contains_key("approaches") {
                        return _profile_verdict(profile, &mills);
                    }
                    let width = profile.get("width_mm").and_then(|v| v.as_f64());
                    let depth = profile.get("depth_mm").and_then(|v| v.as_f64());
                    let max_diam = match width {
                        Some(w) if w > 0.0 => w.min(2.0 * min_r),
                        _ => 2.0 * min_r,
                    };
                    if mills
                        .iter()
                        .any(|mill| cutter_diam(mill) <= max_diam + 1e-6 && _reaches(mill, depth))
                    {
                        return None;
                    }
                } else {
                    return if profile.contains_key("approaches") {
                        _certain_verdict(profile)
                    } else {
                        None
                    };
                }
            }
        }
        let mut out = JsonMap::new();
        out.insert(
            "rule".to_string(),
            Value::String("blind_keyway".to_string()),
        );
        out.insert(
            "value".to_string(),
            profile.get("depth_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert("limit".to_string(), Value::Null);
        out.insert("tool".to_string(), Value::Null);
        return Some(out);
    }
    let usable = usable?;
    let width = profile.get("width_mm").and_then(|v| v.as_f64());
    let depth = profile.get("depth_mm").and_then(|v| v.as_f64());
    for tool in usable {
        let cat = tool.get("category").and_then(|v| v.as_str()).unwrap_or("");
        let tw = tool.get("width_mm").and_then(|v| v.as_f64());
        if let (Some(w), Some(tw_val)) = (width, tw) {
            if KEYWAY_TOOLS.contains(&cat)
                && (tw_val - w).abs() <= _MATCH_MM
                && _reaches(tool, depth)
            {
                return None;
            }
        }
    }
    let mut out = JsonMap::new();
    out.insert(
        "rule".to_string(),
        Value::String("no_keyway_tool".to_string()),
    );
    out.insert(
        "value".to_string(),
        profile.get("width_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert("limit".to_string(), Value::Null);
    out.insert("tool".to_string(), Value::Null);
    Some(out)
}

// py: classifier/edm_features.py::_teeth_verdict @ 7549f697b248
pub fn _teeth_verdict(
    item: &JsonMap<String, Value>,
    usable: Option<&[JsonMap<String, Value>]>,
    _classification: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let usable = usable?;
    let tools = if item.get("side").and_then(|v| v.as_str()) == Some("internal") {
        INTERNAL_GEAR_TOOLS
    } else {
        EXTERNAL_GEAR_TOOLS
    };
    let module = item
        .get("module_estimate_mm")
        .and_then(|v| v.as_f64())
        .filter(|&m| m != 0.0);
    for tool in usable {
        let cat = tool.get("category").and_then(|v| v.as_str()).unwrap_or("");
        let tm = tool
            .get("module_mm")
            .and_then(|v| v.as_f64())
            .filter(|&m| m != 0.0);
        if let (Some(m), Some(tm_val)) = (module, tm) {
            if tools.contains(&cat) && (tm_val - m).abs() <= _MATCH_MM * m.max(1.0) {
                return None;
            }
        }
    }
    let mut out = JsonMap::new();
    out.insert(
        "rule".to_string(),
        Value::String("no_gear_tool".to_string()),
    );
    out.insert(
        "value".to_string(),
        item.get("module_estimate_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert("limit".to_string(), Value::Null);
    out.insert("tool".to_string(), Value::Null);
    Some(out)
}

// py: classifier/edm_features.py::_profile_feature @ f77e45b752bf
pub fn _profile_feature(
    profile: &JsonMap<String, Value>,
    verdict: &JsonMap<String, Value>,
    _mills: &[JsonMap<String, Value>],
    drills: Option<&[JsonMap<String, Value>]>,
    family: Option<&str>,
    spin_axis: Option<((f64, f64, f64), (f64, f64, f64))>,
) -> JsonMap<String, Value> {
    let rule = verdict.get("rule").and_then(|v| v.as_str()).unwrap_or("");
    let kind = _kind(profile, rule);
    let through = profile
        .get("through")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let method = if through { WIRE_EDM } else { SINKER_EDM };
    let depth = profile.get("depth_mm").and_then(|v| v.as_f64());
    let mut burn_volume: Option<f64> = Some(0.0);
    let mut burn_area: Option<f64> = Some(0.0);
    if method == SINKER_EDM {
        if rule == "corner_radius_below_tool" {
            let tool_radius = verdict.get("limit").and_then(|v| v.as_f64());
            if let Some(corners) = profile.get("corners").and_then(|v| v.as_array()) {
                let mut bv = 0.0;
                let mut ba = 0.0;
                for c_val in corners {
                    let Some(corner) = c_val.as_object() else {
                        continue;
                    };
                    if corner.get("floor_option").is_some_and(|v| !v.is_null())
                        || tool_radius.is_none()
                    {
                        continue;
                    }
                    let (area, strip) = _corner_leftover(corner, tool_radius);
                    let clen = corner
                        .get("length_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0);
                    bv += area * clen;
                    ba += strip * clen + area;
                }
                if tool_radius.is_none() {
                    burn_volume = None;
                    burn_area = None;
                } else {
                    burn_volume = Some(bv);
                    burn_area = Some(ba);
                }
            }
        } else {
            let area = profile
                .get("area_mm2")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let d = depth.unwrap_or(0.0);
            let cut_len = profile
                .get("cut_length_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            burn_volume = Some(area * d);
            burn_area = Some(cut_len * d + area);
        }
    }

    let mut start_hole = JsonMap::new();
    start_hole.insert("needed".to_string(), Value::Bool(false));
    let is_bore = profile
        .get("bore")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let is_closed = profile
        .get("closed")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    if method == WIRE_EDM && is_bore {
        start_hole.insert("opening".to_string(), Value::String("bore".to_string()));
    } else if method == WIRE_EDM && is_closed {
        let circle = profile.get("inscribed_circle").and_then(|v| v.as_object());
        let c_pt = circle.and_then(|c| json_t3(c.get("point")));
        let c_max_d = circle
            .and_then(|c| c.get("radius_mm"))
            .and_then(|v| v.as_f64())
            .filter(|&r| r != 0.0)
            .map(|r| 2.0 * r);
        let p_axis = json_t3(profile.get("axis")).unwrap_or((0.0, 0.0, 1.0));
        start_hole = _start_hole(
            profile, drills, family, spin_axis, c_pt, c_max_d, depth, p_axis,
        );
    }

    let mut limit = JsonMap::new();
    for key in ["rule", "value", "limit", "tool"] {
        limit.insert(
            key.to_string(),
            verdict.get(key).cloned().unwrap_or(Value::Null),
        );
    }
    let option = if rule == "corner_radius_below_tool"
        && verdict.get("limit").is_some_and(|v| !v.is_null())
    {
        let mut opt = JsonMap::new();
        opt.insert(
            "corner_radius_mm".to_string(),
            verdict.get("limit").cloned().unwrap_or(Value::Null),
        );
        opt.insert(
            "tool".to_string(),
            verdict.get("tool").cloned().unwrap_or(Value::Null),
        );
        Value::Object(opt)
    } else {
        Value::Null
    };

    let mut out = JsonMap::new();
    out.insert("feature_id".to_string(), Value::Null);
    out.insert("kind".to_string(), Value::String(kind.to_string()));
    out.insert("method".to_string(), Value::String(method.to_string()));
    out.insert("through".to_string(), Value::Bool(through));
    out.insert(
        "axis".to_string(),
        profile.get("axis").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "depth_mm".to_string(),
        profile.get("depth_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "cut_length_mm".to_string(),
        if method == WIRE_EDM {
            profile.get("cut_length_mm").cloned().unwrap_or(Value::Null)
        } else {
            serde_json::json!(0.0)
        },
    );
    out.insert(
        "contours".to_string(),
        profile
            .get("contours")
            .cloned()
            .unwrap_or_else(|| Value::from(1)),
    );
    out.insert("burn_volume_mm3".to_string(), r_json(burn_volume, 3));
    out.insert("burn_area_mm2".to_string(), r_json(burn_area, 3));
    out.insert(
        "min_corner_radius_mm".to_string(),
        profile
            .get("min_corner_radius_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "width_mm".to_string(),
        profile.get("width_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert("start_hole".to_string(), Value::Object(start_hole));
    out.insert("binding_limit".to_string(), Value::Object(limit));
    out.insert("milling_option".to_string(), option);
    out.insert(
        "face_ids".to_string(),
        profile
            .get("face_ids")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "edge_ids".to_string(),
        profile
            .get("edge_ids")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "source".to_string(),
        profile.get("profile_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "_floor_corners_only".to_string(),
        profile
            .get("floor_corners_only")
            .cloned()
            .unwrap_or(Value::Bool(false)),
    );
    out
}

// py: classifier/edm_features.py::_teeth_feature @ 631433e37c45
pub fn _teeth_feature(
    item: &JsonMap<String, Value>,
    verdict: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let kind = if item.get("side").and_then(|v| v.as_str()) == Some("internal") {
        "internal_teeth"
    } else {
        "external_teeth"
    };
    let through = item
        .get("through")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let method = if through { WIRE_EDM } else { SINKER_EDM };
    let tip = item.get("tip_radius_mm").and_then(|v| v.as_f64());
    let root = item.get("root_radius_mm").and_then(|v| v.as_f64());
    let depth = item.get("face_width_mm").and_then(|v| v.as_f64());
    let count = item.get("count").and_then(|v| v.as_i64()).unwrap_or(0);
    let mut start_hole = JsonMap::new();
    start_hole.insert("needed".to_string(), Value::Bool(false));
    if kind == "internal_teeth" {
        start_hole.insert("opening".to_string(), Value::String("bore".to_string()));
    }
    let tooth_depth = match (root, tip) {
        (Some(r), Some(t)) => Some((r - t).abs()),
        _ => None,
    };
    let mut burn_volume = 0.0_f64;
    let mut burn_area = 0.0_f64;
    if method == SINKER_EDM {
        if let (Some(td), Some(d), Some(r), Some(t)) =
            (tooth_depth, depth.filter(|&d| d != 0.0), root, tip)
        {
            let ring = PI * (r * r - t * t).abs();
            burn_volume = ring * d / 2.0;
            burn_area = ring / 2.0 + 2.0 * (count as f64) * td * d;
        }
    }
    let cut_length = if method == WIRE_EDM && count > 0 {
        if let (Some(td), Some(r), Some(t)) = (tooth_depth, root, tip) {
            _r(
                Some((count as f64) * (2.0 * td + PI * (r + t) / (count as f64))),
                6,
            )
        } else {
            None
        }
    } else {
        None
    };

    let mut teeth_obj = JsonMap::new();
    teeth_obj.insert("count".to_string(), Value::from(count));
    teeth_obj.insert(
        "module_estimate_mm".to_string(),
        item.get("module_estimate_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    teeth_obj.insert(
        "pitch_diameter_estimate_mm".to_string(),
        item.get("pitch_diameter_estimate_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    teeth_obj.insert(
        "root_radius_mm".to_string(),
        item.get("root_radius_mm").cloned().unwrap_or(Value::Null),
    );
    teeth_obj.insert(
        "tip_radius_mm".to_string(),
        item.get("tip_radius_mm").cloned().unwrap_or(Value::Null),
    );

    let mut out = JsonMap::new();
    out.insert("feature_id".to_string(), Value::Null);
    out.insert("kind".to_string(), Value::String(kind.to_string()));
    out.insert("method".to_string(), Value::String(method.to_string()));
    out.insert("through".to_string(), Value::Bool(through));
    out.insert(
        "axis".to_string(),
        item.get("axis").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "depth_mm".to_string(),
        item.get("face_width_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "cut_length_mm".to_string(),
        match cut_length {
            Some(c) => serde_json::json!(c),
            None => Value::Null,
        },
    );
    out.insert("contours".to_string(), Value::from(1));
    out.insert("burn_volume_mm3".to_string(), r_json(Some(burn_volume), 3));
    out.insert("burn_area_mm2".to_string(), r_json(Some(burn_area), 3));
    out.insert("min_corner_radius_mm".to_string(), Value::Null);
    out.insert("width_mm".to_string(), Value::Null);
    out.insert("teeth".to_string(), Value::Object(teeth_obj));
    out.insert("start_hole".to_string(), Value::Object(start_hole));
    out.insert("binding_limit".to_string(), Value::Object(verdict.clone()));
    out.insert("milling_option".to_string(), Value::Null);
    out.insert(
        "face_ids".to_string(),
        item.get("face_ids")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "edge_ids".to_string(),
        item.get("edge_ids")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "source".to_string(),
        item.get("pattern_id").cloned().unwrap_or(Value::Null),
    );
    out
}

// py: classifier/edm_features.py::_merge_overlaps @ 1f940d13ac21
pub fn _merge_overlaps(features: Vec<JsonMap<String, Value>>) -> Vec<JsonMap<String, Value>> {
    let sorted = py_sorted_by_key(
        features,
        |item| {
            let floor_only = item
                .get("_floor_corners_only")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            let not_wire = item.get("method").and_then(|v| v.as_str()) != Some(WIRE_EDM);
            let depth = item.get("depth_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            (floor_only, not_wire, PyFloat(-depth))
        },
        false,
    );
    let mut kept: Vec<JsonMap<String, Value>> = Vec::new();
    let get_set = |m: &JsonMap<String, Value>, key: &str| -> BTreeSet<i64> {
        m.get(key)
            .and_then(|v| v.as_array())
            .map(|arr| arr.iter().filter_map(|v| v.as_i64()).collect())
            .unwrap_or_default()
    };
    for feature in sorted {
        let feat_faces = get_set(&feature, "face_ids");
        let existing_idx = kept
            .iter()
            .position(|item| !get_set(item, "face_ids").is_disjoint(&feat_faces));
        let Some(idx) = existing_idx else {
            kept.push(feature);
            continue;
        };
        let mut merged_faces = get_set(&kept[idx], "face_ids");
        merged_faces.extend(feat_faces);
        let mut merged_edges = get_set(&kept[idx], "edge_ids");
        merged_edges.extend(get_set(&feature, "edge_ids"));
        let face_vec: Vec<i64> = merged_faces.into_iter().collect();
        let edge_vec: Vec<i64> = merged_edges.into_iter().collect();
        kept[idx].insert("face_ids".to_string(), serde_json::json!(face_vec));
        kept[idx].insert("edge_ids".to_string(), serde_json::json!(edge_vec));
    }
    kept
}

// ---------------------------------------------------------------------------
// Deep narrow compression-mould cavities, R0.5 root fillets, & blind undercuts (d2o#2306)

/// Sample up to 5 actual surface points on `face` (oriented outward into air, verified with
/// `!shape.in_material(p)`) so cylindrical/conical/toroidal/annular faces whose bbox centroid
/// (`face.center`) lies inside solid metal are never probed from inside the part.
fn _face_air_probes(
    face: &FaceFeature,
    shape: &_Shape,
    probe: f64,
) -> Vec<((f64, f64, f64), (f64, f64, f64))> {
    let mut out: Vec<((f64, f64, f64), (f64, f64, f64))> = Vec::new();
    let step_distances = [probe, (probe * 4.0).max(0.15)];
    let mut try_point = |pt: (f64, f64, f64), fallback_normal: Option<(f64, f64, f64)>| {
        let occ_normal = shape.outward_normal(face.index, pt);
        let Some(normal) = occ_normal.or(fallback_normal) else {
            return;
        };
        for &d in &step_distances {
            let p_pos = _add(pt, _scale(normal, d));
            if shape.in_material(p_pos) == Some(false) {
                out.push((p_pos, normal));
                return;
            }
            // If B-rep triangle/UV normal orientation is inverted on curved surfaces (e.g. torus),
            // accept the opposite direction only when strictly one side is air and the other is solid.
            let neg = _scale(normal, -1.0);
            let p_neg = _add(pt, _scale(neg, d));
            if shape.in_material(p_pos) == Some(true) && shape.in_material(p_neg) == Some(false) {
                out.push((p_neg, neg));
                return;
            }
        }
    };

    if let Ok(mesh) = shape.mesh(false) {
        let mut tri_indices: Vec<usize> = mesh
            .face_ids
            .iter()
            .enumerate()
            .filter_map(|(i, &fid)| (fid == face.index).then_some(i))
            .collect();
        if !tri_indices.is_empty() {
            // Spread up to 5 triangles evenly across the face.
            let step = (tri_indices.len() / 5).max(1);
            let mut sampled = 0usize;
            for &ti in tri_indices.iter().step_by(step) {
                if sampled >= 5 {
                    break;
                }
                let tri = mesh.triangles[ti];
                let a = mesh.vertices[tri[0]];
                let b = mesh.vertices[tri[1]];
                let c = mesh.vertices[tri[2]];
                let centroid = (
                    (a[0] + b[0] + c[0]) / 3.0,
                    (a[1] + b[1] + c[1]) / 3.0,
                    (a[2] + b[2] + c[2]) / 3.0,
                );
                let e1 = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
                let e2 = (c[0] - a[0], c[1] - a[1], c[2] - a[2]);
                let cross = (
                    e1.1 * e2.2 - e1.2 * e2.1,
                    e1.2 * e2.0 - e1.0 * e2.2,
                    e1.0 * e2.1 - e1.1 * e2.0,
                );
                try_point(centroid, _unit(cross));
                sampled += 1;
            }
            tri_indices.clear();
            return out;
        }
    }

    // Fallback when no triangulation is available (synthetic tests): only accept if outside material.
    try_point(face.center, face.oriented_normal);
    out
}

/// Compute the part's physical `[min, max]` projection along unit axis `dir`, using vertex points
/// when available (accurate for parts rotated in an assembly) and falling back to the 8 corners
/// of `(bmin, bmax)` for synthetic test geometry without vertices.
fn _part_extent_along_axis(
    geometry: &StepGeometry,
    dir: (f64, f64, f64),
    bmin: (f64, f64, f64),
    bmax: (f64, f64, f64),
) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    if !geometry.vertex_points.is_empty() {
        for &pt in geometry.vertex_points.values() {
            let p = _dot(pt, dir);
            if p < lo {
                lo = p;
            }
            if p > hi {
                hi = p;
            }
        }
    } else {
        for &x in &[bmin.0, bmax.0] {
            for &y in &[bmin.1, bmax.1] {
                for &z in &[bmin.2, bmax.2] {
                    let p = _dot((x, y, z), dir);
                    if p < lo {
                        lo = p;
                    }
                    if p > hi {
                        hi = p;
                    }
                }
            }
        }
    }
    if lo.is_finite() && hi.is_finite() && hi >= lo {
        (lo, hi)
    } else {
        (0.0, 0.0)
    }
}

/// True when two axis lines `(o1, d1)` and `(o2, d2)` are coaxial within tolerance.
fn _axes_coaxial(
    o1: (f64, f64, f64),
    d1: (f64, f64, f64),
    o2: (f64, f64, f64),
    d2: (f64, f64, f64),
    dist_tol: f64,
) -> bool {
    if _dot(d1, d2).abs() < 0.999 {
        return false;
    }
    let delta = _sub(o2, o1);
    let proj = _scale(d1, _dot(delta, d1));
    _norm(_sub(delta, proj)) <= dist_tol
}

/// Distance from point `pt` to the axis line `(origin, dir)`.
fn _point_axis_dist(pt: (f64, f64, f64), origin: (f64, f64, f64), dir: (f64, f64, f64)) -> f64 {
    let delta = _sub(pt, origin);
    let proj = _scale(dir, _dot(delta, dir));
    _norm(_sub(delta, proj))
}

/// Identify faces belonging to coaxial/axisymmetric turned internal grooves (such as O-ring
/// grooves inside turned caps, adaptors, and hex-bar fittings) that a lathe internal grooving
/// tool cuts along the primary turned axis rather than Sinker EDM.
///
/// Genuine off-center mould cavities in prismatic plates (e.g. PT-009014) have neither a coaxial
/// turned exterior nor a coaxial regular-polygon bar exterior, so they are never excluded.
fn _turned_internal_groove_faces(
    geometry: &StepGeometry,
    shape: &_Shape,
    probe: f64,
    links: &IndexMap<i64, BTreeSet<i64>>,
) -> BTreeSet<i64> {
    let mut excluded: BTreeSet<i64> = BTreeSet::new();
    let by_id: IndexMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();

    // 1. Cluster revolved faces into coaxial axis lines.
    let mut axes: Vec<((f64, f64, f64), (f64, f64, f64))> = Vec::new();
    for face in &geometry.face_features {
        if !matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            continue;
        }
        let (Some(orig), Some(dir)) = (face.axis_origin, face.axis_direction.and_then(_unit)) else {
            continue;
        };
        if !axes
            .iter()
            .any(|&(ao, ad)| _axes_coaxial(ao, ad, orig, dir, 0.1))
        {
            axes.push((orig, dir));
        }
    }
    if axes.is_empty() {
        return excluded;
    }

    for (a_orig, a_dir) in axes {
        let neg_dir = _scale(a_dir, -1.0);
        let mut max_ext_r = 0.0_f64;
        let mut has_turned_exterior = false;
        let mut has_open_coaxial_bore = false;
        let mut coaxial_internal: BTreeSet<i64> = BTreeSet::new();

        for face in &geometry.face_features {
            if !matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
                continue;
            }
            let (Some(orig), Some(dir)) = (face.axis_origin, face.axis_direction.and_then(_unit))
            else {
                continue;
            };
            if !_axes_coaxial(a_orig, a_dir, orig, dir, 0.1) {
                continue;
            }
            let span_ok = face
                .angular_span
                .is_none_or(|a| a >= std::f64::consts::PI - 0.05);
            // Only an actual convex external cylinder (never a torus/cone with `concave == None`,
            // which includes concave mould cavity tori like PT-009014) proves a turned OD.
            if face.surface_type == "cylinder" && face.concave == Some(false) && span_ok {
                if let Some(r) = face.radius {
                    if r > max_ext_r {
                        max_ext_r = r;
                    }
                    has_turned_exterior = true;
                }
                continue;
            }
            let is_internal = face.concave == Some(true)
                || (face.concave.is_none()
                    && matches!(face.surface_type.as_str(), "cone" | "torus")
                    && face.orientation == 1);
            if is_internal {
                coaxial_internal.insert(face.index);
                if !has_open_coaxial_bore
                    && span_ok
                    && matches!(face.surface_type.as_str(), "cylinder" | "cone")
                {
                    let probes = _face_air_probes(face, shape, probe);
                    if probes.iter().any(|&(p, _)| {
                        shape.ray_hit(p, a_dir).is_none() || shape.ray_hit(p, neg_dir).is_none()
                    }) {
                        has_open_coaxial_bore = true;
                    }
                }
            }
        }

        // Also recognize hex/polygonal bar stock around the turned axis (e.g. PT-010931):
        // >= 5 exterior planar flats parallel to `a_dir` at equal radial distance from the axis.
        if !has_turned_exterior && has_open_coaxial_bore {
            let mut flat_dists: Vec<f64> = Vec::new();
            for face in &geometry.face_features {
                if face.surface_type != "plane" || face.area < 1.0 {
                    continue;
                }
                let Some(n) = face.normal.and_then(_unit) else {
                    continue;
                };
                if _dot(n, a_dir).abs() <= 0.01 {
                    flat_dists.push(_point_axis_dist(face.center, a_orig, a_dir));
                }
            }
            if flat_dists.len() >= 5 {
                flat_dists.sort_by(|a, b| a.total_cmp(b));
                let median = flat_dists[flat_dists.len() / 2];
                let matching = flat_dists
                    .iter()
                    .filter(|&&d| (d - median).abs() <= 0.25 && d > 1.0)
                    .count();
                if matching >= 5 {
                    has_turned_exterior = true;
                    max_ext_r = median;
                }
            }
        }

        if !has_turned_exterior || !has_open_coaxial_bore || coaxial_internal.is_empty() {
            continue;
        }
        // Only keep internal faces that actually sit inside the turned exterior envelope.
        coaxial_internal.retain(|fid| {
            by_id.get(fid).is_some_and(|f| {
                f.radius.is_none_or(|r| r < max_ext_r - 1e-3)
                    && _point_axis_dist(f.center, a_orig, a_dir) < max_ext_r + 0.5
            })
        });
        if coaxial_internal.is_empty() {
            continue;
        }

        // 2. Propagate across face adjacency to capture axisymmetric groove sidewalls (annular
        //    planes perpendicular to `a_dir`) and groove root fillets (torus/cone/bspline) that
        //    connect directly to coaxial internal bore/groove surfaces inside the turned exterior.
        let mut groove_cluster = coaxial_internal.clone();
        for _ in 0..4 {
            let mut added = Vec::new();
            for &fid in &groove_cluster {
                let Some(neighbors) = links.get(&fid) else {
                    continue;
                };
                for &nid in neighbors {
                    if groove_cluster.contains(&nid) {
                        continue;
                    }
                    let Some(nf) = by_id.get(&nid).copied() else {
                        continue;
                    };
                    if nf.concave == Some(false) {
                        continue;
                    }
                    if _point_axis_dist(nf.center, a_orig, a_dir) >= max_ext_r {
                        continue;
                    }
                    let include = match nf.surface_type.as_str() {
                        "plane" => nf
                            .normal
                            .and_then(_unit)
                            .is_some_and(|n| _dot(n, a_dir).abs() > 0.995),
                        "cylinder" | "cone" | "torus" => nf
                            .axis_origin
                            .zip(nf.axis_direction.and_then(_unit))
                            .is_some_and(|(o, d)| _axes_coaxial(a_orig, a_dir, o, d, 0.1)),
                        "bspline" | "other" | "sphere" => {
                            // Coaxial groove corner fillet/blended surface sandwiched inside
                            // the coaxial bore: require at least 2 adjacent faces already in
                            // `groove_cluster` OR all neighbors are coaxial/perpendicular-plane.
                            let adj_in_cluster = links
                                .get(&nid)
                                .map(|ns| {
                                    ns.iter().filter(|id| groove_cluster.contains(id)).count()
                                })
                                .unwrap_or(0);
                            adj_in_cluster >= 2
                                || links.get(&nid).is_some_and(|ns| {
                                    !ns.is_empty()
                                        && ns.iter().all(|id| {
                                            groove_cluster.contains(id)
                                                || by_id.get(id).is_some_and(|f| {
                                                    f.surface_type == "plane"
                                                        && f.normal
                                                            .and_then(_unit)
                                                            .is_some_and(|n| {
                                                                _dot(n, a_dir).abs() > 0.995
                                                            })
                                                })
                                        })
                                })
                        }
                        _ => false,
                    };
                    if include {
                        added.push(nid);
                    }
                }
            }
            if added.is_empty() {
                break;
            }
            groove_cluster.extend(added);
        }

        excluded.extend(groove_cluster);
    }

    excluded
}

/// Compute `(depth_mm, opening_axis)` for a covered blind undercut face along its true feature /
/// opening axis, strictly clamped to the part's physical extent along that axis (never hardcoded
/// world Z).
fn _undercut_depth_and_axis(
    face: &FaceFeature,
    geometry: &StepGeometry,
    links: &IndexMap<i64, BTreeSet<i64>>,
    bmin: (f64, f64, f64),
    bmax: (f64, f64, f64),
) -> (f64, (f64, f64, f64)) {
    let by_id: IndexMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();

    // 1. Prefer the face's own axis (cylinder/cone/torus), then plane normal, then adjacent
    //    revolved face's axis, else the cardinal axis with shortest distance to the part bbox.
    let chosen_dir = face
        .axis_direction
        .and_then(_unit)
        .or_else(|| {
            (face.surface_type == "plane")
                .then(|| face.oriented_normal.or(face.normal).and_then(_unit))
                .flatten()
        })
        .or_else(|| {
            links.get(&face.index).and_then(|ns| {
                ns.iter().find_map(|nid| {
                    by_id
                        .get(nid)
                        .and_then(|nf| nf.axis_direction.and_then(_unit))
                })
            })
        })
        .unwrap_or_else(|| {
            let candidates = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)];
            *candidates
                .iter()
                .min_by(|&&a, &&b| {
                    let (a_lo, a_hi) = _part_extent_along_axis(geometry, a, bmin, bmax);
                    let (b_lo, b_hi) = _part_extent_along_axis(geometry, b, bmin, bmax);
                    let da = (a_hi - _dot(face.center, a))
                        .max(0.0)
                        .min((_dot(face.center, a) - a_lo).max(0.0));
                    let db = (b_hi - _dot(face.center, b))
                        .max(0.0)
                        .min((_dot(face.center, b) - b_lo).max(0.0));
                    da.total_cmp(&db)
                })
                .unwrap_or(&(0.0, 0.0, 1.0))
        });

    let (p_min, p_max) = _part_extent_along_axis(geometry, chosen_dir, bmin, bmax);
    let extent = (p_max - p_min).max(0.0);
    let c_proj = _dot(face.center, chosen_dir);
    let d_pos = (p_max - c_proj).max(0.0);
    let d_neg = (c_proj - p_min).max(0.0);
    let (raw_depth, axis) = if d_pos <= d_neg {
        (d_pos, chosen_dir)
    } else {
        (d_neg, _scale(chosen_dir, -1.0))
    };
    let clamped = raw_depth.clamp(0.0, extent).max(0.5_f64.min(extent));
    (clamped, axis)
}

struct _WallToFloorTorusInfo {
    external_shoulder: bool,
    open_diam: f64,
}

/// Detect whether `face` is a horizontal wall-to-floor bottom corner torus fillet whose axis
/// aligns with `open_axis` and that blends a vertical/coaxial wall to a perpendicular planar floor
/// (e.g. an R0.2 bearing-seat floor corner fillet in an open Ø100 bore like `PT-012506` `F104`, or
/// an external shoulder fillet like `F2`) rather than a curved annular mould trough (`PT-009014`).
fn _wall_to_floor_torus_info(
    face: &FaceFeature,
    open_axis: (f64, f64, f64),
    by_id: &IndexMap<i64, &FaceFeature>,
    links: &IndexMap<i64, BTreeSet<i64>>,
) -> Option<_WallToFloorTorusInfo> {
    if face.surface_type != "torus" {
        return None;
    }
    let minor_r = face.radius.filter(|&r| r > 0.0)?;
    // `geometry_loader` stores `torus.MajorRadius()` in `face.angular_span` for torus faces.
    let major_r = face.angular_span.filter(|&m| m >= 2.0 * minor_r)?;
    let torus_axis = face.axis_direction.and_then(_unit)?;
    if _dot(torus_axis, open_axis).abs() < 0.995 {
        return None;
    }
    let neighbors = links.get(&face.index)?;
    let mut has_perp_floor = false;
    let mut has_axial_wall = false;
    let mut external_shoulder = false;
    let mut wall_diam: Option<f64> = None;

    for nid in neighbors {
        let Some(nf) = by_id.get(nid).copied() else {
            continue;
        };
        match nf.surface_type.as_str() {
            "plane" => {
                if let Some(n) = nf.normal.and_then(_unit) {
                    let dot = _dot(n, torus_axis).abs();
                    if dot >= 0.995 {
                        has_perp_floor = true;
                    } else if dot <= 0.02 {
                        has_axial_wall = true;
                    }
                }
            }
            "cylinder" | "cone" => {
                if nf
                    .axis_direction
                    .and_then(_unit)
                    .is_some_and(|d| _dot(d, torus_axis).abs() >= 0.995)
                {
                    has_axial_wall = true;
                    if nf.surface_type == "cylinder" {
                        if nf.concave == Some(false) {
                            external_shoulder = true;
                        } else if let Some(wr) = nf.radius.filter(|&r| r > 0.0) {
                            let d = 2.0 * wr;
                            wall_diam = Some(wall_diam.map_or(d, |prev| prev.max(d)));
                        }
                    }
                }
            }
            "bspline" | "other" => {
                if nf
                    .extrusion_direction
                    .and_then(_unit)
                    .is_some_and(|d| _dot(d, torus_axis).abs() >= 0.995)
                {
                    has_axial_wall = true;
                }
            }
            _ => {}
        }
    }

    if !has_perp_floor || !has_axial_wall {
        return None;
    }
    let open_diam = wall_diam.unwrap_or_else(|| 2.0 * (major_r + minor_r));
    Some(_WallToFloorTorusInfo {
        external_shoulder,
        open_diam,
    })
}

fn cutter_corner_radius(c: &JsonMap<String, Value>) -> f64 {
    if let Some(cr) = c.get("corner_radius_mm").and_then(|v| v.as_f64()) {
        return cr.max(0.0);
    }
    let cat = c.get("category").and_then(|v| v.as_str()).unwrap_or("");
    if cat == "ball_end_mill" {
        cutter_diam(c) / 2.0
    } else {
        0.0
    }
}

/// Collect every face ID belonging to modeled helical screw threads (both on-axis and off-axis
/// tapped holes, including adjacent helical/runout B-spline surfaces and small radial thread
/// termination caps) so standard modeled threads are never misclassified as covered blind
/// undercuts or deep mould cavities requiring Sinker EDM.
fn _modeled_thread_faces(geometry: &StepGeometry) -> BTreeSet<i64> {
    let mut out = BTreeSet::new();
    let Some(bridge) = crate::try_lathe_cam_bridge() else {
        return out;
    };
    let threads = bridge.detect_modeled_threads(geometry);
    if threads.is_empty() {
        return out;
    }
    for group in bridge.thread_extraction_groups(&threads) {
        out.extend(crate::threaded_turning::modeled_thread_group_all_faces(
            geometry, &group,
        ));
        for fid in bridge.thread_termination_faces(geometry, &group) {
            out.insert(fid);
        }
    }
    out
}

/// Detect blind narrow curved/toroidal mould cavities & covered blind undercuts that 3-axis
/// ball/end mills cannot reach and that Sinker EDM finishes on electrically conductive materials.
pub fn _mould_cavities(
    geometry: &StepGeometry,
    shape: &_Shape,
) -> Vec<JsonMap<String, Value>> {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return Vec::new();
    };
    let probe = _probe_step(geometry);
    let tol = _tolerance(geometry) * 100.0;
    let cardinal_dirs: [(f64, f64, f64); 6] = [
        (0.0, 0.0, 1.0),
        (0.0, 0.0, -1.0),
        (1.0, 0.0, 0.0),
        (-1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, -1.0, 0.0),
    ];

    let by_id: IndexMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut links: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
    for &(a, b) in &geometry.face_adjacency {
        links.entry(a).or_default().insert(b);
        links.entry(b).or_default().insert(a);
    }

    // Coaxial/axisymmetric internal grooves (e.g. O-ring grooves inside turned caps, adaptors,
    // and hex fittings) are machined by a lathe internal grooving bar, not Sinker EDM.
    let turned_groove_faces = _turned_internal_groove_faces(geometry, shape, probe, &links);
    // Modeled 3D helical screw threads (e.g. tapped M4 holes modeled in CAD) are cut with taps,
    // thread mills, or lathe threading inserts, never burned with Sinker EDM electrodes.
    let modeled_thread_faces = _modeled_thread_faces(geometry);

    let mut undercut_faces: BTreeSet<i64> = BTreeSet::new();
    let mut deep_fillet_faces: BTreeSet<i64> = BTreeSet::new();
    let mut bottom_corner_fillet_faces: BTreeSet<i64> = BTreeSet::new();
    let mut face_open_diam: IndexMap<i64, f64> = IndexMap::new();
    let mut face_depth: IndexMap<i64, (f64, (f64, f64, f64))> = IndexMap::new();

    for face in &geometry.face_features {
        // Skip modeled helical screw thread faces (flanks, crests, roots, and termination caps).
        if modeled_thread_faces.contains(&face.index) {
            continue;
        }
        // Skip degenerate CAD intersection slivers (e.g. 0.01 mm cross-hole artifacts).
        if face.area < 0.05 {
            continue;
        }
        // Skip outer boundary faces flush with the bounding box.
        let on_outer_box = (face.center.0 - bmin.0).abs() <= tol
            || (face.center.0 - bmax.0).abs() <= tol
            || (face.center.1 - bmin.1).abs() <= tol
            || (face.center.1 - bmax.1).abs() <= tol
            || (face.center.2 - bmin.2).abs() <= tol
            || (face.center.2 - bmax.2).abs() <= tol;
        if on_outer_box {
            continue;
        }
        // Convex exterior cylindrical/conical/spherical/toroidal surfaces (e.g. turned shafts,
        // bosses, stepped outer profiles) are never covered blind undercuts or mould cavities.
        let is_convex_curved = face.concave == Some(false)
            && matches!(
                face.surface_type.as_str(),
                "cylinder" | "cone" | "sphere" | "torus"
            );
        if is_convex_curved {
            continue;
        }

        let probes = _face_air_probes(face, shape, probe);
        if probes.is_empty() {
            continue;
        }

        // An angled cylindrical/conical hole that escapes freely along its own axis (+axis or -axis)
        // is an indexed/angled drilled hole, NOT a covered blind undercut.
        let open_along_own_axis = matches!(face.surface_type.as_str(), "cylinder" | "cone")
            && face.axis_direction.and_then(_unit).is_some_and(|axis| {
                let neg = _scale(axis, -1.0);
                probes.iter().any(|&(p, _)| {
                    shape.ray_hit(p, axis).is_none() || shape.ray_hit(p, neg).is_none()
                })
            });

        // 1. Blind undercut: EVERY air-side probe on the face is blocked along its outward normal
        //    AND along all 6 cardinal axes (and is not an open angled hole or coaxial turned
        //    internal groove cut by a lathe grooving bar).
        let all_probes_covered = !open_along_own_axis
            && !turned_groove_faces.contains(&face.index)
            && probes.iter().all(|&(p, normal)| {
                shape.ray_hit(p, normal).is_some()
                    && cardinal_dirs
                        .iter()
                        .all(|&dir| shape.ray_hit(p, dir).is_some())
            });
        if all_probes_covered {
            let (depth, axis) = _undercut_depth_and_axis(face, geometry, &links, bmin, bmax);
            undercut_faces.insert(face.index);
            face_depth.insert(face.index, (depth, axis));
            continue;
        }

        // 2. Deep narrow blind curved/toroidal mould cavity or root fillet (e.g. R0.5-R2.5 mm at
        //    deep cavity depth beyond small ball end-mill reach, such as PT-009003 & PT-009014).
        //    Plain full-360° drillable cylindrical holes are excluded; only partial-arc tight
        //    R <= 1.0 mm corner fillets qualify as cylinder root fillets.
        //    Note: `geometry_loader` only populates `face.concave` for cylinders; for torus/sphere/
        //    cone/bspline faces where `face.concave` is `None`, verify concavity geometrically via
        //    the outward air-side normal hitting an opposing cavity wall (`ray_hit(p, normal)`).
        let is_concave_cavity_face = face.concave == Some(true)
            || (face.concave.is_none()
                && matches!(
                    face.surface_type.as_str(),
                    "torus" | "cone" | "sphere" | "bspline" | "other"
                )
                && probes.iter().any(|&(p, normal)| shape.ray_hit(p, normal).is_some()));
        let is_tight_concave = is_concave_cavity_face
            && ((matches!(
                face.surface_type.as_str(),
                "torus" | "cone" | "sphere" | "bspline" | "other"
            ) && face.radius.is_some_and(|r| r > 0.0 && r <= 2.5))
                || (face.surface_type == "cylinder"
                    && face.radius.is_some_and(|r| r > 0.0 && r <= 1.0)
                    && face.angular_span.is_none_or(|a| a < 5.0)));
        if is_tight_concave {
            let r = face.radius.unwrap_or(0.5);
            let mut best_open: Option<(f64, (f64, f64, f64))> = None;
            for &dir in &cardinal_dirs {
                if probes.iter().any(|&(p, _)| shape.ray_hit(p, dir).is_none()) {
                    let (p_min, p_max) = _part_extent_along_axis(geometry, dir, bmin, bmax);
                    let extent = (p_max - p_min).max(0.0);
                    let top = (p_max - _dot(face.center, dir)).clamp(0.0, extent);
                    if best_open.is_none_or(|(prev, _)| top < prev) {
                        best_open = Some((top, dir));
                    }
                }
            }
            if let Some((depth, axis)) = best_open {
                let min_deep = if r <= 1.0 {
                    (4.0 * (2.0 * r).max(1.0)).max(6.0)
                } else {
                    (2.4 * (2.0 * r)).max(7.5)
                };
                if depth >= min_deep {
                    if let Some(info) = _wall_to_floor_torus_info(face, axis, &by_id, &links) {
                        // A horizontal wall-to-floor corner torus fillet on an external shoulder
                        // or at the bottom of an open wide bore/pocket (e.g. R0.2 at the bottom of
                        // an open Ø100 bearing bore) is machined by a flat/corner-radius end mill
                        // or lathe insert, NOT Sinker EDM. Only narrow/ultra-deep bottom corners
                        // stay for tool-corner-radius + reach evaluation.
                        if info.external_shoulder
                            || (info.open_diam >= 6.0 && depth <= 3.0 * info.open_diam)
                        {
                            continue;
                        }
                        bottom_corner_fillet_faces.insert(face.index);
                        face_open_diam.insert(face.index, info.open_diam);
                    }
                    deep_fillet_faces.insert(face.index);
                    face_depth.insert(face.index, (depth, axis));
                }
            }
        }
    }

    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let mut emit_group = |nodes: &BTreeSet<i64>, covered: bool| {
        for comp in _components(nodes, &links) {
            let fids: Vec<i64> = comp.iter().copied().collect();
            let area: f64 = fids
                .iter()
                .map(|&fid| geometry.face_features[fid as usize].area)
                .sum();
            let depth = fids
                .iter()
                .filter_map(|fid| face_depth.get(fid).map(|(d, _)| *d))
                .fold(0.0_f64, f64::max);
            let axis = fids
                .iter()
                .filter_map(|fid| face_depth.get(fid).map(|(_, a)| *a))
                .next()
                .unwrap_or((0.0, 0.0, 1.0));
            let min_r = fids
                .iter()
                .filter_map(|&fid| geometry.face_features[fid as usize].radius)
                .filter(|&r| r > 0.0)
                .reduce(f64::min);
            let edge_ids: Vec<i64> = fids
                .iter()
                .filter_map(|fid| geometry.face_edges.get(fid))
                .flat_map(|e| e.iter().copied())
                .collect::<BTreeSet<_>>()
                .into_iter()
                .collect();
            let burn_area = area.max(1.0);
            let burn_volume = if covered {
                (burn_area * depth.max(1.0) * 0.35).max(1.0)
            } else {
                let eff_w = min_r.map(|r| (2.0 * r).max(0.5)).unwrap_or(1.5);
                (burn_area * eff_w).max(1.0)
            };
            let mut rec = JsonMap::new();
            rec.insert(
                "cavity_id".to_string(),
                Value::String(format!("mould_cavity:{}", out.len() + 1)),
            );
            rec.insert(
                "kind".to_string(),
                Value::String(
                    if covered {
                        SINKER_BLIND_UNDERCUT_KIND
                    } else {
                        SINKER_MOULD_CAVITY_KIND
                    }
                    .to_string(),
                ),
            );
            rec.insert(
                "axis".to_string(),
                serde_json::json!([
                    py_round(axis.0, 6),
                    py_round(axis.1, 6),
                    py_round(axis.2, 6)
                ]),
            );
            let is_bottom_corner_group =
                !covered && fids.iter().all(|fid| bottom_corner_fillet_faces.contains(fid));
            let group_open_diam = is_bottom_corner_group
                .then(|| {
                    fids.iter()
                        .filter_map(|fid| face_open_diam.get(fid).copied())
                        .reduce(f64::min)
                })
                .flatten();
            rec.insert("through".to_string(), Value::Bool(false));
            rec.insert("covered".to_string(), Value::Bool(covered));
            if is_bottom_corner_group {
                rec.insert("bottom_corner_fillet".to_string(), Value::Bool(true));
            }
            rec.insert("depth_mm".to_string(), r_json(Some(depth), 4));
            rec.insert("min_concave_radius_mm".to_string(), r_json(min_r, 4));
            rec.insert("width_mm".to_string(), r_json(group_open_diam, 4));
            rec.insert("area_mm2".to_string(), r_json(Some(area), 3));
            rec.insert("burn_area_mm2".to_string(), r_json(Some(burn_area), 3));
            rec.insert("burn_volume_mm3".to_string(), r_json(Some(burn_volume), 3));
            rec.insert("face_ids".to_string(), serde_json::json!(fids));
            rec.insert("edge_ids".to_string(), serde_json::json!(edge_ids));
            out.push(rec);
        }
    };
    emit_group(&undercut_faces, true);
    emit_group(&deep_fillet_faces, false);
    out
}

pub fn _mould_cavity_verdict(
    cavity: &JsonMap<String, Value>,
    mills: &[JsonMap<String, Value>],
    balls: &[JsonMap<String, Value>],
    cutters_checked: bool,
) -> Option<JsonMap<String, Value>> {
    if cavity
        .get("through")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
    {
        return None;
    }
    let covered = cavity
        .get("covered")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    if covered {
        let mut out = JsonMap::new();
        out.insert(
            "rule".to_string(),
            Value::String("covered_blind_undercut".to_string()),
        );
        out.insert(
            "value".to_string(),
            cavity.get("depth_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert("limit".to_string(), Value::Null);
        out.insert("tool".to_string(), Value::Null);
        return Some(out);
    }

    let depth = cavity.get("depth_mm").and_then(|v| v.as_f64());
    let width = cavity.get("width_mm").and_then(|v| v.as_f64());
    let min_r = cavity
        .get("min_concave_radius_mm")
        .or_else(|| cavity.get("min_corner_radius_mm"))
        .and_then(|v| v.as_f64());

    if !cutters_checked {
        if width.is_some_and(|w| w > 0.0 && w < 1.0) {
            let mut out = JsonMap::new();
            out.insert(
                "rule".to_string(),
                Value::String("overflow_groove_width_below_tool".to_string()),
            );
            out.insert("value".to_string(), serde_json::json!(width.unwrap()));
            out.insert("limit".to_string(), Value::Null);
            out.insert("tool".to_string(), Value::Null);
            return Some(out);
        }
        if min_r.is_some_and(|r| r > 0.0 && r <= 0.75) && depth.is_some_and(|d| d >= 6.0) {
            let mut out = JsonMap::new();
            out.insert(
                "rule".to_string(),
                Value::String("cavity_depth_beyond_ball_reach".to_string()),
            );
            out.insert("value".to_string(), serde_json::json!(depth.unwrap()));
            out.insert("limit".to_string(), Value::Null);
            out.insert("tool".to_string(), Value::Null);
            return Some(out);
        }
        return None;
    }

    // Check bottom-corner fillets against tool corner radius (`corner_radius_mm <= r`, including
    // flat end mills with R0 and bull-nose/corner-radius end mills whose diameter fits the bore)
    // rather than ball-nose `diameter / 2 <= r`.
    let is_bottom_corner = cavity
        .get("bottom_corner_fillet")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
        || cavity.get("kind").and_then(|v| v.as_str()) == Some("bottom_corner_fillet");
    if is_bottom_corner {
        let all_cutters: Vec<&JsonMap<String, Value>> = mills.iter().chain(balls.iter()).collect();
        if let Some(r) = min_r.filter(|&r| r > 0.0) {
            let fitting_radius: Vec<&JsonMap<String, Value>> = all_cutters
                .iter()
                .copied()
                .filter(|c| {
                    cutter_corner_radius(c) <= r + 1e-6
                        && width.is_none_or(|w| w <= 0.0 || cutter_diam(c) <= w + 1e-6)
                })
                .collect();
            if fitting_radius.is_empty() {
                let smallest = py_min_by_key(all_cutters.iter().copied(), |c| {
                    PyFloat(cutter_corner_radius(c))
                });
                let mut out = JsonMap::new();
                out.insert(
                    "rule".to_string(),
                    Value::String("concave_radius_below_ball_tool".to_string()),
                );
                out.insert("value".to_string(), serde_json::json!(r));
                out.insert(
                    "limit".to_string(),
                    r_json(smallest.map(cutter_corner_radius), 6),
                );
                out.insert("tool".to_string(), _tool(smallest));
                return Some(out);
            }
            if let Some(d) = depth.filter(|&d| d > 0.0) {
                if !fitting_radius.iter().any(|c| _reaches(c, Some(d))) {
                    let longest = py_max_by_key(fitting_radius.iter().copied(), |c| {
                        PyFloat(c.get("reach_mm").and_then(|v| v.as_f64()).unwrap_or(0.0))
                    });
                    let mut out = JsonMap::new();
                    out.insert(
                        "rule".to_string(),
                        Value::String("cavity_depth_beyond_ball_reach".to_string()),
                    );
                    out.insert("value".to_string(), serde_json::json!(d));
                    out.insert(
                        "limit".to_string(),
                        longest
                            .and_then(|c| c.get("reach_mm").cloned())
                            .unwrap_or(Value::Null),
                    );
                    out.insert("tool".to_string(), _tool(longest));
                    return Some(out);
                }
            }
            return None;
        }
    }

    // Check overflow groove / narrow slot width against end mills & ball mills.
    let all_cutters: Vec<&JsonMap<String, Value>> = mills.iter().chain(balls.iter()).collect();
    if let Some(w) = width.filter(|&w| w > 0.0) {
        let fitting: Vec<&JsonMap<String, Value>> = all_cutters
            .iter()
            .copied()
            .filter(|c| cutter_diam(c) <= w + 1e-6 && _reaches(c, depth))
            .collect();
        if fitting.is_empty() {
            let smallest = py_min_by_key(all_cutters.iter().copied(), |c| PyFloat(cutter_diam(c)));
            let mut out = JsonMap::new();
            out.insert(
                "rule".to_string(),
                Value::String(
                    if w < 1.0 {
                        "overflow_groove_width_below_tool"
                    } else {
                        "cavity_depth_beyond_ball_reach"
                    }
                    .to_string(),
                ),
            );
            out.insert("value".to_string(), serde_json::json!(w));
            out.insert(
                "limit".to_string(),
                smallest
                    .and_then(|s| s.get("diameter_mm").cloned())
                    .unwrap_or(Value::Null),
            );
            out.insert("tool".to_string(), _tool(smallest));
            return Some(out);
        }
    }

    // Check concave root fillet radius + cavity depth against ball end mills (falling back to all mills).
    let pool: Vec<&JsonMap<String, Value>> = if !balls.is_empty() {
        balls.iter().collect()
    } else {
        mills.iter().collect()
    };
    if let Some(r) = min_r.filter(|&r| r > 0.0) {
        let radius_ok: Vec<&JsonMap<String, Value>> = pool
            .iter()
            .copied()
            .filter(|c| cutter_diam(c) / 2.0 <= r + 1e-6)
            .collect();
        if radius_ok.is_empty() {
            let smallest = py_min_by_key(pool.iter().copied(), |c| PyFloat(cutter_diam(c)));
            let mut out = JsonMap::new();
            out.insert(
                "rule".to_string(),
                Value::String("concave_radius_below_ball_tool".to_string()),
            );
            out.insert("value".to_string(), serde_json::json!(r));
            out.insert(
                "limit".to_string(),
                r_json(smallest.map(|s| cutter_diam(s) / 2.0), 6),
            );
            out.insert("tool".to_string(), _tool(smallest));
            return Some(out);
        }
        if let Some(d) = depth.filter(|&d| d > 0.0) {
            if !radius_ok.iter().any(|c| _reaches(c, Some(d))) {
                let longest = py_max_by_key(radius_ok.iter().copied(), |c| {
                    PyFloat(c.get("reach_mm").and_then(|v| v.as_f64()).unwrap_or(0.0))
                });
                let mut out = JsonMap::new();
                out.insert(
                    "rule".to_string(),
                    Value::String("cavity_depth_beyond_ball_reach".to_string()),
                );
                out.insert("value".to_string(), serde_json::json!(d));
                out.insert(
                    "limit".to_string(),
                    longest
                        .and_then(|c| c.get("reach_mm").cloned())
                        .unwrap_or(Value::Null),
                );
                out.insert("tool".to_string(), _tool(longest));
                return Some(out);
            }
        }
        return None;
    }

    if let Some(d) = depth.filter(|&d| d > 0.0) {
        if !pool.iter().any(|c| _reaches(c, Some(d))) {
            let longest = py_max_by_key(pool.iter().copied(), |c| {
                PyFloat(c.get("reach_mm").and_then(|v| v.as_f64()).unwrap_or(0.0))
            });
            let mut out = JsonMap::new();
            out.insert(
                "rule".to_string(),
                Value::String("cavity_depth_beyond_ball_reach".to_string()),
            );
            out.insert("value".to_string(), serde_json::json!(d));
            out.insert(
                "limit".to_string(),
                longest
                    .and_then(|c| c.get("reach_mm").cloned())
                    .unwrap_or(Value::Null),
            );
            out.insert("tool".to_string(), _tool(longest));
            return Some(out);
        }
    }
    None
}

pub fn _mould_cavity_feature(
    cavity: &JsonMap<String, Value>,
    verdict: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let rule = verdict.get("rule").and_then(|v| v.as_str()).unwrap_or("");
    let kind = if rule == "covered_blind_undercut"
        || cavity
            .get("covered")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
    {
        SINKER_BLIND_UNDERCUT_KIND
    } else if rule == "overflow_groove_width_below_tool" {
        SINKER_OVERFLOW_GROOVE_KIND
    } else {
        cavity
            .get("kind")
            .and_then(|v| v.as_str())
            .filter(|k| !k.is_empty())
            .unwrap_or(SINKER_MOULD_CAVITY_KIND)
    };
    let depth = cavity.get("depth_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let area = cavity
        .get("burn_area_mm2")
        .or_else(|| cavity.get("area_mm2"))
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0)
        .max(0.0);
    let width = cavity.get("width_mm").and_then(|v| v.as_f64());
    let min_r = cavity
        .get("min_concave_radius_mm")
        .or_else(|| cavity.get("min_corner_radius_mm"))
        .and_then(|v| v.as_f64());
    let volume = cavity
        .get("burn_volume_mm3")
        .and_then(|v| v.as_f64())
        .filter(|&v| v > 0.0)
        .unwrap_or_else(|| {
            if let Some(w) = width.filter(|&w| w > 0.0) {
                (area * w).max(1.0)
            } else if depth > 0.0 && area > 0.0 {
                (area * depth * 0.35).max(1.0)
            } else {
                area.max(1.0)
            }
        });
    let mut start_hole = JsonMap::new();
    start_hole.insert("needed".to_string(), Value::Bool(false));
    let mut limit = JsonMap::new();
    for key in ["rule", "value", "limit", "tool"] {
        limit.insert(
            key.to_string(),
            verdict.get(key).cloned().unwrap_or(Value::Null),
        );
    }
    let mut out = JsonMap::new();
    out.insert("feature_id".to_string(), Value::Null);
    out.insert("kind".to_string(), Value::String(kind.to_string()));
    out.insert("method".to_string(), Value::String(SINKER_EDM.to_string()));
    out.insert("through".to_string(), Value::Bool(false));
    out.insert(
        "axis".to_string(),
        cavity
            .get("axis")
            .cloned()
            .unwrap_or_else(|| serde_json::json!([0.0, 0.0, 1.0])),
    );
    out.insert("depth_mm".to_string(), r_json(Some(depth), 4));
    out.insert("cut_length_mm".to_string(), serde_json::json!(0.0));
    out.insert("contours".to_string(), Value::from(1));
    out.insert("burn_volume_mm3".to_string(), r_json(Some(volume), 3));
    out.insert("burn_area_mm2".to_string(), r_json(Some(area), 3));
    out.insert("min_corner_radius_mm".to_string(), r_json(min_r, 4));
    out.insert("width_mm".to_string(), r_json(width, 4));
    out.insert("start_hole".to_string(), Value::Object(start_hole));
    out.insert("binding_limit".to_string(), Value::Object(limit));
    out.insert("milling_option".to_string(), Value::Null);
    out.insert(
        "face_ids".to_string(),
        cavity
            .get("face_ids")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "edge_ids".to_string(),
        cavity
            .get("edge_ids")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "source".to_string(),
        cavity
            .get("cavity_id")
            .cloned()
            .unwrap_or_else(|| Value::String("mould_cavity".to_string())),
    );
    out
}

#[cfg(test)]
mod edm_mould_tests {
    use super::*;

    fn sample_cutters() -> Vec<JsonMap<String, Value>> {
        vec![
            serde_json::from_value(serde_json::json!({
                "id": "em-1", "category": "end_mill", "diameter_mm": 1.0, "reach_mm": 3.0
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "id": "ball-1", "category": "ball_end_mill", "diameter_mm": 1.0, "reach_mm": 4.0
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "id": "ball-3", "category": "ball_end_mill", "diameter_mm": 3.0, "reach_mm": 12.0
            }))
            .unwrap(),
        ]
    }

    fn mould_classification(material_family: Option<&str>, material_grade: Option<&str>) -> JsonMap<String, Value> {
        let mut cls: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "status": "classified",
            "family": "milling",
            "edm_geometry": {
                "version": EDM_FEATURES_VERSION,
                "profiles": [],
                "teeth": [],
                "mould_cavities": [
                    {
                        "cavity_id": "mould_cavity:pt009003",
                        "kind": "deep_mould_cavity",
                        "axis": [0.0, 0.0, 1.0],
                        "through": false,
                        "covered": false,
                        "depth_mm": 10.4,
                        "min_concave_radius_mm": 0.5,
                        "area_mm2": 420.0,
                        "burn_area_mm2": 420.0,
                        "burn_volume_mm3": 840.0,
                        "face_ids": [12, 13, 14]
                    },
                    {
                        "cavity_id": "mould_cavity:pt008998_groove",
                        "kind": "narrow_overflow_groove",
                        "axis": [0.0, 0.0, 1.0],
                        "through": false,
                        "covered": false,
                        "depth_mm": 2.5,
                        "width_mm": 0.8,
                        "area_mm2": 65.0,
                        "burn_area_mm2": 180.0,
                        "burn_volume_mm3": 162.5,
                        "face_ids": [20, 21]
                    },
                    {
                        "cavity_id": "mould_cavity:pt009061_undercut",
                        "kind": "blind_undercut",
                        "axis": [0.0, 0.0, 1.0],
                        "through": false,
                        "covered": true,
                        "depth_mm": 9.1,
                        "area_mm2": 140.0,
                        "burn_area_mm2": 140.0,
                        "burn_volume_mm3": 450.0,
                        "face_ids": [30, 31, 32]
                    }
                ]
            }
        }))
        .unwrap();
        if let Some(fam) = material_family {
            cls.insert("material_family".to_string(), Value::String(fam.to_string()));
        }
        if let Some(grade) = material_grade {
            cls.insert("material_grade".to_string(), Value::String(grade.to_string()));
        }
        cls
    }

    #[test]
    fn conductive_12316_steel_mould_emits_sinker_edm_features() {
        assert!(is_conductive_material(Some("tool_steel"), Some("1.2316")));
        assert!(is_conductive_material(None, Some("1.2316")));
        assert!(is_conductive_material(Some("stainless"), Some("316L")));
        assert!(is_conductive_material(Some("aluminum"), Some("6061")));
        assert!(is_conductive_material(Some("titanium"), Some("Ti-6Al-4V")));

        let cls = mould_classification(Some("tool_steel"), Some("1.2316"));
        let cutters = sample_cutters();
        let block = edm_features_block(&cls, Some(&cutters), None).expect("edm block");
        let feats = block["features"].as_array().unwrap();
        assert_eq!(feats.len(), 3, "expected cavity + groove + undercut sinker_edm features: {feats:?}");
        for feat in feats {
            assert_eq!(feat["method"], Value::String(SINKER_EDM.to_string()));
            assert!(feat["milling_option"].is_null());
            assert!(feat["depth_mm"].as_f64().unwrap() > 0.0);
            assert!(feat["burn_area_mm2"].as_f64().unwrap() > 0.0);
            assert!(feat["burn_volume_mm3"].as_f64().unwrap() > 0.0);
        }
        let kinds: Vec<&str> = feats.iter().filter_map(|f| f["kind"].as_str()).collect();
        assert!(kinds.contains(&SINKER_MOULD_CAVITY_KIND));
        assert!(kinds.contains(&SINKER_OVERFLOW_GROOVE_KIND));
        assert!(kinds.contains(&SINKER_BLIND_UNDERCUT_KIND));
    }

    #[test]
    fn non_conductive_fr4_and_ptfe_never_emit_sinker_edm_features() {
        assert!(!is_conductive_material(Some("composite"), Some("FR-4")));
        assert!(!is_conductive_material(None, Some("FR-4")));
        assert!(!is_conductive_material(Some("plastic"), Some("PTFE")));
        assert!(!is_conductive_material(None, Some("PTFE")));
        assert!(!is_conductive_material(Some("pom"), Some("Delrin")));
        assert!(!is_conductive_material(Some("nylon"), Some("PA6")));

        let cutters = sample_cutters();
        for (fam, grade) in [
            (Some("composite"), Some("FR-4")),
            (Some("plastic"), Some("PTFE")),
            (None, Some("FR-4")),
            (Some("pom"), None),
        ] {
            let cls = mould_classification(fam, grade);
            let block = edm_features_block(&cls, Some(&cutters), None).expect("edm block");
            let feats = block["features"].as_array().unwrap();
            assert!(
                feats.is_empty(),
                "non-conductive ({fam:?}, {grade:?}) must NOT emit EDM features, got: {feats:?}"
            );
        }
    }

    #[test]
    fn real_repro_steps_classify_mould_cavities_without_false_undercuts() {
        let dir = std::path::Path::new(r"C:\Users\Rajesh\dev\d2o\.tmp\repro\steps");
        if !dir.exists() {
            return;
        }
        // PT-009014 (ST-17B balance bottom plate, 1.2316 steel): 4 deep toroidal cavities
        // must classify cleanly as `deep_mould_cavity`, NOT `blind_undercut`.
        let p9014 = dir.join("PT-009014.step");
        if p9014.exists() {
            let geom = crate::geometry_loader::load_step_geometry(&p9014, None).expect("load PT-009014");
            let shape = _Shape::__init__(&geom);
            let cavs = _mould_cavities(&geom, &shape);
            assert_eq!(cavs.len(), 4, "PT-009014 should detect 4 deep mould cavities, got: {cavs:?}");
            for c in &cavs {
                assert_eq!(c.get("kind").and_then(Value::as_str), Some(SINKER_MOULD_CAVITY_KIND));
                assert_eq!(c.get("covered").and_then(Value::as_bool), Some(false));
            }
        }
        // Turned shafts & angled-hole parts must NEVER emit false `blind_undercut` features.
        for name in [
            "PT-010086.step",
            "PT-009467.step",
            "PT-009468.step",
            "PT-009473.step",
            "PT-009515.step",
            "PT-009533.step",
            "PT-009535.step",
            "PT-010048.step",
            "PT-009539.step",
        ] {
            let p = dir.join(name);
            if !p.exists() {
                continue;
            }
            let geom = crate::geometry_loader::load_step_geometry(&p, None).expect("load");
            let shape = _Shape::__init__(&geom);
            let cavs = _mould_cavities(&geom, &shape);
            assert!(
                !cavs.iter().any(|c| c.get("kind").and_then(Value::as_str) == Some(SINKER_BLIND_UNDERCUT_KIND)),
                "{name} must not emit false blind_undercut, got: {cavs:?}"
            );
        }
    }

    #[test]
    fn turned_cap_coaxial_groove_excluded_and_undercut_depth_clamped_to_feature_axis() {
        use crate::models::{FaceFeature, StepGeometry};

        let make_face = |index: i64,
                         surface_type: &str,
                         area: f64,
                         center: (f64, f64, f64),
                         normal: Option<(f64, f64, f64)>,
                         axis_origin: Option<(f64, f64, f64)>,
                         axis_direction: Option<(f64, f64, f64)>,
                         radius: Option<f64>,
                         concave: Option<bool>,
                         angular_span: Option<f64>| FaceFeature {
            index,
            surface_type: surface_type.to_string(),
            area,
            center,
            orientation: 0,
            normal,
            oriented_normal: normal,
            axis_origin,
            axis_direction,
            radius,
            angular_span,
            body_id: 0,
            concave,
            extrusion_direction: None,
        };

        // Synthetic PT-010866-like Ø26 × 8 mm turned cap whose primary axis is X (NOT world Z),
        // so world Z extent is 26 mm while physical cap thickness along X is only 8 mm.
        let mut geom = StepGeometry::new(std::path::PathBuf::from("cap.step"), "cap.step".to_string());
        geom.bounds_min = Some((0.0, -13.0, -13.0));
        geom.bounds_max = Some((8.0, 13.0, 13.0));
        geom.face_features = vec![
            make_face(
                1,
                "cylinder",
                2.0 * std::f64::consts::PI * 13.0 * 8.0,
                (4.0, 13.0, 0.0),
                None,
                Some((0.0, 0.0, 0.0)),
                Some((1.0, 0.0, 0.0)),
                Some(13.0),
                Some(false),
                Some(2.0 * std::f64::consts::PI),
            ),
            make_face(
                2,
                "cylinder",
                2.0 * std::f64::consts::PI * 9.0 * 4.0,
                (6.0, 9.0, 0.0),
                Some((0.0, -1.0, 0.0)),
                Some((0.0, 0.0, 0.0)),
                Some((1.0, 0.0, 0.0)),
                Some(9.0),
                Some(true),
                Some(2.0 * std::f64::consts::PI),
            ),
            make_face(
                3,
                "cylinder",
                2.0 * std::f64::consts::PI * 10.5 * 2.0,
                (3.0, 10.5, 0.0),
                None,
                Some((0.0, 0.0, 0.0)),
                Some((1.0, 0.0, 0.0)),
                Some(10.5),
                Some(true),
                Some(2.0 * std::f64::consts::PI),
            ),
            make_face(
                4,
                "plane",
                90.0,
                (4.0, 9.75, 0.0),
                Some((-1.0, 0.0, 0.0)),
                None,
                None,
                None,
                None,
                None,
            ),
        ];
        geom.face_adjacency = vec![(2, 4), (4, 3)];

        let mut links: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
        for &(a, b) in &geom.face_adjacency {
            links.entry(a).or_default().insert(b);
            links.entry(b).or_default().insert(a);
        }

        // 1. Axis-aligned undercut depth on the 8 mm thick cap oriented along X must be measured
        //    along X (<= 8.0 mm), NEVER the 13.0 mm world-Z half-diameter!
        let (depth, axis) = _undercut_depth_and_axis(
            &geom.face_features[2],
            &geom,
            &links,
            (0.0, -13.0, -13.0),
            (8.0, 13.0, 13.0),
        );
        assert!(
            depth <= 8.0 + 1e-6 && (depth - 3.0).abs() < 1e-6,
            "undercut depth on 8 mm X-axis cap must be 3.0 mm (<= 8.0), never world-Z 13 mm; got {depth}"
        );
        assert!(
            axis.0.abs() > 0.99,
            "undercut opening axis must follow the X bore axis, got {axis:?}"
        );

        // 2. Build a REAL 3D Ø26 × 8 mm turned cap oriented along X with a coaxial Ø18 blind
        //    bore and a recessed Ø21 × 2 mm internal O-ring groove, proving `_mould_cavities`
        //    emits ZERO Sinker EDM cavities (no false `covered_blind_undercut`).
        use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
        use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
        use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
        use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};

        let dir_x = gp_Dir::new(1.0, 0.0, 0.0).unwrap();
        let outer = BRepPrimAPI_MakeCylinder::new(&gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir_x).unwrap(), 13.0, 8.0)
            .unwrap()
            .Shape()
            .unwrap();
        let bore = BRepPrimAPI_MakeCylinder::new(&gp_Ax2::new(&gp_Pnt::new(2.0, 0.0, 0.0), &dir_x).unwrap(), 9.0, 7.0)
            .unwrap()
            .Shape()
            .unwrap();
        let groove = BRepPrimAPI_MakeCylinder::new(&gp_Ax2::new(&gp_Pnt::new(3.0, 0.0, 0.0), &dir_x).unwrap(), 10.5, 2.0)
            .unwrap()
            .Shape()
            .unwrap();
        let cap1 = BRepAlgoAPI_Cut::new(&outer, &bore).unwrap().Shape().unwrap();
        let cap2 = BRepAlgoAPI_Cut::new(&cap1, &groove).unwrap().Shape().unwrap();
        let mut writer = STEPControl_Writer::new();
        writer.Transfer(&cap2, STEPControl_AsIs).unwrap();
        let bytes = writer.write_to_bytes("pt010866_cap.step").unwrap();
        let cap_geom = crate::geometry_loader::load_step_geometry_from_bytes(&bytes, "pt010866_cap.step", None)
            .expect("load synthetic cap");
        let cap_shape = _Shape::__init__(&cap_geom);
        let cap_cavs = _mould_cavities(&cap_geom, &cap_shape);
        assert!(
            cap_cavs.is_empty(),
            "Ø26 x 8 mm turned cap with coaxial internal O-ring groove must emit 0 Sinker EDM cavities, got: {cap_cavs:?}"
        );
    }

    #[test]
    fn open_bore_wall_to_floor_torus_fillet_not_routed_to_sinker_edm() {
        // PT-012506 regression (#2317): Ø180 x 43 mm housing with an open Ø100 bore (37 mm deep)
        // and an R0.2 horizontal wall-to-floor corner torus fillet (R_maj 49.8, R_min 0.2, z=36.8..37.0).
        // Must NOT be routed to Sinker EDM (`_mould_cavities` empty, `_mould_cavity_verdict` passes
        // flat/bull-nose end mills), while genuine deep narrow mould cavities still route to Sinker EDM.
        use sc_occ::BRepBuilderAPI::{
            BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
        };
        use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
        use sc_occ::GC::GC_MakeArcOfCircle;
        use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
        use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};

        // Revolve an XZ half-profile around world Z:
        // Outer Ø180 (R=90), z in [0, 43]; open Ø100 blind bore from z=0 down to floor at z=37
        // with an R0.2 concave wall-to-floor quarter-torus fillet (center at r=49.8, z=36.8).
        let p0 = gp_Pnt::new(90.0, 0.0, 0.0);
        let p1 = gp_Pnt::new(90.0, 0.0, 43.0);
        let p2 = gp_Pnt::new(20.0, 0.0, 43.0);
        let p3 = gp_Pnt::new(20.0, 0.0, 37.0);
        let p4 = gp_Pnt::new(49.8, 0.0, 37.0);
        let p_arc_mid = gp_Pnt::new(
            49.8 + 0.2 * std::f64::consts::FRAC_1_SQRT_2,
            0.0,
            36.8 + 0.2 * std::f64::consts::FRAC_1_SQRT_2,
        );
        let p5 = gp_Pnt::new(50.0, 0.0, 36.8);
        let p6 = gp_Pnt::new(50.0, 0.0, 0.0);

        let e0 = BRepBuilderAPI_MakeEdge::from_pnts(&p0, &p1).unwrap().Edge().unwrap();
        let e1 = BRepBuilderAPI_MakeEdge::from_pnts(&p1, &p2).unwrap().Edge().unwrap();
        let e2 = BRepBuilderAPI_MakeEdge::from_pnts(&p2, &p3).unwrap().Edge().unwrap();
        let e3 = BRepBuilderAPI_MakeEdge::from_pnts(&p3, &p4).unwrap().Edge().unwrap();
        let arc_curve = GC_MakeArcOfCircle::from_3pnts(&p4, &p_arc_mid, &p5)
            .unwrap()
            .Value()
            .unwrap();
        let e4 = BRepBuilderAPI_MakeEdge::from_curve(&arc_curve).unwrap().Edge().unwrap();
        let e5 = BRepBuilderAPI_MakeEdge::from_pnts(&p5, &p6).unwrap().Edge().unwrap();
        let e6 = BRepBuilderAPI_MakeEdge::from_pnts(&p6, &p0).unwrap().Edge().unwrap();

        let mut wire_mk = BRepBuilderAPI_MakeWire::new();
        for edge in [&e0, &e1, &e2, &e3, &e4, &e5, &e6] {
            wire_mk.Add(edge).unwrap();
        }
        let wire = wire_mk.Wire().unwrap();
        let profile_face = BRepBuilderAPI_MakeFace::from_wire(&wire, true).unwrap().Face().unwrap();
        let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
        let housing = BRepPrimAPI_MakeRevol::new(&profile_face, &axis, std::f64::consts::TAU, false)
            .unwrap()
            .Shape()
            .unwrap();

        let mut writer = STEPControl_Writer::new();
        writer.Transfer(&housing, STEPControl_AsIs).unwrap();
        let bytes = writer.write_to_bytes("pt012506_bore_fillet.step").unwrap();
        let geom = crate::geometry_loader::load_step_geometry_from_bytes(
            &bytes,
            "pt012506_bore_fillet.step",
            None,
        )
        .expect("load synthetic housing");
        assert!(
            geom.face_features
                .iter()
                .any(|f| f.surface_type == "torus" && f.radius.is_some_and(|r| (r - 0.2).abs() < 0.02)),
            "synthetic housing must contain the R0.2 bore floor torus face"
        );
        let shape = _Shape::__init__(&geom);
        let cavs = _mould_cavities(&geom, &shape);
        assert!(
            cavs.is_empty(),
            "open Ø100 bore with R0.2 horizontal wall-to-floor torus fillet must emit 0 Sinker EDM cavities, got: {cavs:?}"
        );

        // Also verify `_mould_cavity_verdict` evaluates bottom-corner fillets against tool corner
        // radius (`corner_radius_mm <= r`, incl. flat end mills with R0) + bore width + reach.
        let shop_flat_mills: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({
                "id": "em-12", "category": "end_mill", "diameter_mm": 12.0, "corner_radius_mm": 0.0, "reach_mm": 45.0
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "id": "em-3", "category": "end_mill", "diameter_mm": 3.0, "corner_radius_mm": 0.0, "reach_mm": 10.0
            }))
            .unwrap(),
        ];
        let wide_bottom_fillet: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "cavity_id": "mould_cavity:f104",
            "kind": "deep_mould_cavity",
            "bottom_corner_fillet": true,
            "through": false,
            "covered": false,
            "depth_mm": 36.93,
            "min_concave_radius_mm": 0.2,
            "width_mm": 100.0,
        }))
        .unwrap();
        assert!(
            _mould_cavity_verdict(&wide_bottom_fillet, &shop_flat_mills, &[], true).is_none(),
            "Ø12 flat end mill (corner R0 <= R0.2, reach 45 >= 36.93) must clear wide bottom corner fillet"
        );

        // Narrow deep Ø4 x 36.93 mm bottom corner: Ø12 won't fit Ø4, Ø3 reaches only 10 mm -> Sinker EDM!
        let narrow_deep_fillet: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "cavity_id": "mould_cavity:narrow_bore",
            "kind": "deep_mould_cavity",
            "bottom_corner_fillet": true,
            "through": false,
            "covered": false,
            "depth_mm": 36.93,
            "min_concave_radius_mm": 0.2,
            "width_mm": 4.0,
        }))
        .unwrap();
        let verdict = _mould_cavity_verdict(&narrow_deep_fillet, &shop_flat_mills, &[], true)
            .expect("narrow deep bottom corner beyond Ø3 reach must still route to Sinker EDM");
        assert_eq!(
            verdict.get("rule").and_then(Value::as_str),
            Some("cavity_depth_beyond_ball_reach")
        );
    }

    #[test]
    fn pt013009_rounded_blind_slot_not_forced_to_blind_keyway_sinker_edm() {
        // Reproduces d2o#2318 (PT-013009 backing_bar): 0.976 mm deep x 3.0 mm wide blind slot
        // with R1.5 semicircular ends (`min_corner_radius_mm = 1.5`) must NOT be tagged
        // `blind_keyway` -> Sinker EDM when owned end mills can mill it.
        let mills: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({
                "id": "em-3", "category": "end_mill", "diameter_mm": 3.0, "reach_mm": 12.0
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "id": "em-2", "category": "end_mill", "diameter_mm": 2.0, "reach_mm": 8.0
            }))
            .unwrap(),
        ];
        let rounded_slot: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "profile_id": "profile:1",
            "bore": true,
            "keyway": true,
            "through": false,
            "closed": true,
            "open_along_axis": true,
            "width_mm": 3.0,
            "depth_mm": 0.976,
            "min_corner_radius_mm": 1.5,
            "approaches": [{"depth_mm": 0.976}],
            "corners": [{"radius_mm": 1.5, "length_mm": 0.976}],
            "face_ids": [8, 9, 10],
        }))
        .unwrap();
        assert!(
            _keyway_verdict(&rounded_slot, Some(&mills)).is_none(),
            "millable R1.5 x 3.0 mm x 0.976 mm blind slot must NOT emit blind_keyway Sinker EDM"
        );
        assert!(
            _keyway_verdict(&rounded_slot, None).is_none(),
            "millable R1.5 blind slot without cutters must NOT emit certain blind_keyway Sinker EDM"
        );

        // Genuine sharp-cornered blind bore keyway (`min_corner_radius_mm = 0.0`) MUST stay `blind_keyway`.
        let sharp_keyway: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "profile_id": "profile:2",
            "bore": true,
            "keyway": true,
            "through": false,
            "closed": true,
            "open_along_axis": true,
            "width_mm": 6.0,
            "depth_mm": 12.0,
            "min_corner_radius_mm": 0.0,
            "approaches": [{"depth_mm": 12.0}],
            "corners": [{"radius_mm": 0.0, "length_mm": 12.0}],
            "face_ids": [1, 2, 3],
        }))
        .unwrap();
        let sharp_v = _keyway_verdict(&sharp_keyway, Some(&mills))
            .expect("sharp blind bore keyway must route to Sinker EDM");
        assert_eq!(
            sharp_v.get("rule").and_then(Value::as_str),
            Some("blind_keyway")
        );

        // Under-tool-radius blind slot (R0.2 corners, smallest owned end mill Ø2.0 mm -> R1.0)
        // must still emit an EDM verdict.
        let tiny_corner_slot: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "profile_id": "profile:3",
            "bore": true,
            "keyway": true,
            "through": false,
            "closed": true,
            "open_along_axis": true,
            "width_mm": 3.0,
            "depth_mm": 4.0,
            "min_corner_radius_mm": 0.2,
            "approaches": [{"depth_mm": 4.0}],
            "corners": [{"radius_mm": 0.2, "length_mm": 4.0}],
            "face_ids": [4, 5, 6],
        }))
        .unwrap();
        let tiny_v = _keyway_verdict(&tiny_corner_slot, Some(&mills))
            .expect("R0.2 blind slot below Ø2.0 end mill radius must emit EDM verdict");
        assert_eq!(
            tiny_v.get("rule").and_then(Value::as_str),
            Some("corner_radius_below_tool")
        );
    }
}
