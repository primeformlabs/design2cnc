//! Convexity and material angle of each edge, and the side of each cylinder (step-classifier#91).

use std::collections::BTreeSet;

use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Curve2d, BRepAdaptor_Surface};
use sc_occ::BRepLProp::BRepLProp_SLProps;
use sc_occ::BRepOffset::{BRepOffset_Analyse, BRepOffset_ListIteratorOfListOfInterval};
use sc_occ::ChFiDS::ChFiDS_TypeOfConcavity;
use sc_occ::TopAbs::TopAbs_REVERSED;
use sc_occ::TopoDS::{TopoDS_Edge, TopoDS_Face, TopoDS_Shape};
use sc_py::{py_round, py_sum_f64, JsonMap, Value};

use crate::models::FaceFeature;

// Two faces meet tangentially when their normals differ by less than this angle (radians).
// This is a geometric tolerance of the B-rep, not a machine or tool value.
pub const TANGENT_ANGLE_RAD: f64 = 1e-3;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct EdgeConvexityInfo {
    pub convexity: Option<String>,
    pub dihedral_deg: Option<f64>,
}

impl EdgeConvexityInfo {
    pub fn to_map(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        if let Some(ref c) = self.convexity {
            out.insert("convexity".to_string(), Value::String(c.clone()));
        }
        if let Some(d) = self.dihedral_deg {
            out.insert("dihedral_deg".to_string(), serde_json::json!(d));
        }
        out
    }
}

// py: classifier/edge_convexity.py::edge_analyser @ b8b6dbc13ae1
pub fn edge_analyser(shape: &TopoDS_Shape) -> Option<BRepOffset_Analyse> {
    match BRepOffset_Analyse::new(shape, TANGENT_ANGLE_RAD) {
        Ok(analyser) => Some(analyser),
        Err(_) => None,
    }
}

// py: classifier/edge_convexity.py::_type_name @ 366955811b93
pub fn _type_name(value: ChFiDS_TypeOfConcavity) -> Option<&'static str> {
    match value {
        ChFiDS_TypeOfConcavity::ChFiDS_Concave => Some("concave"),
        ChFiDS_TypeOfConcavity::ChFiDS_Convex => Some("convex"),
        ChFiDS_TypeOfConcavity::ChFiDS_Tangential => Some("tangent"),
        _ => None,
    }
}

// py: classifier/edge_convexity.py::_outward_normal @ 732607b5581b
pub fn _outward_normal(
    edge: &TopoDS_Edge,
    face: &TopoDS_Face,
    parameter: f64,
) -> Option<(f64, f64, f64)> {
    let curve2d = BRepAdaptor_Curve2d::new(edge, face).ok()?;
    let uv = curve2d.Value(parameter).ok()?;
    let surface = BRepAdaptor_Surface::new(face).ok()?;
    let mut props = BRepLProp_SLProps::new(&surface, uv.X(), uv.Y(), 1, 1e-9).ok()?;
    if !props.IsNormalDefined() {
        return None;
    }
    let normal = props.Normal().ok()?;
    let sign = if face.Orientation() == TopAbs_REVERSED {
        -1.0
    } else {
        1.0
    };
    Some((sign * normal.X(), sign * normal.Y(), sign * normal.Z()))
}

// py: classifier/edge_convexity.py::_known_normal @ caeaa5649a7b
pub fn _known_normal(
    feature: Option<&FaceFeature>,
    point: (f64, f64, f64),
) -> Option<(f64, f64, f64)> {
    let feature = feature?;
    if feature.surface_type == "plane" {
        if let Some(oriented_normal) = feature.oriented_normal {
            return Some(oriented_normal);
        }
    }
    if feature.surface_type == "cylinder" {
        if let (Some(concave), Some(axis_origin), Some(axis_direction)) =
            (feature.concave, feature.axis_origin, feature.axis_direction)
        {
            let offset = (
                point.0 - axis_origin.0,
                point.1 - axis_origin.1,
                point.2 - axis_origin.2,
            );
            let along = py_sum_f64(
                [
                    offset.0 * axis_direction.0,
                    offset.1 * axis_direction.1,
                    offset.2 * axis_direction.2,
                ],
                0.0,
            );
            let radial = (
                offset.0 - along * axis_direction.0,
                offset.1 - along * axis_direction.1,
                offset.2 - along * axis_direction.2,
            );
            let length = py_sum_f64(
                [
                    radial.0 * radial.0,
                    radial.1 * radial.1,
                    radial.2 * radial.2,
                ],
                0.0,
            )
            .sqrt();
            if length <= 1e-12 {
                return None;
            }
            let sign = if concave { -1.0 } else { 1.0 };
            return Some((
                sign * radial.0 / length,
                sign * radial.1 / length,
                sign * radial.2 / length,
            ));
        }
    }
    None
}

// py: classifier/edge_convexity.py::edge_convexity @ fce025041752
pub fn edge_convexity(
    analyser: Option<&BRepOffset_Analyse>,
    edge: &TopoDS_Edge,
    faces: &[&TopoDS_Face],
    features: &[Option<&FaceFeature>],
) -> EdgeConvexityInfo {
    let Some(analyser) = analyser else {
        return EdgeConvexityInfo::default();
    };
    if faces.len() != 2 {
        return EdgeConvexityInfo::default();
    }
    let convexity = (|| -> Option<String> {
        let intervals = analyser.Type(edge).ok()?;
        let mut names: BTreeSet<&'static str> = BTreeSet::new();
        if intervals.Size() > 0 {
            let mut iterator = BRepOffset_ListIteratorOfListOfInterval::new(&intervals);
            while iterator.More() {
                let val = iterator.Value().ok()?;
                if let Some(name) = _type_name(val.Type()) {
                    names.insert(name);
                }
                iterator.Next();
            }
        }
        if names.is_empty() {
            return None;
        }
        if names.len() == 1 {
            names.into_iter().next().map(str::to_string)
        } else {
            Some("mixed".to_string())
        }
    })();
    let Some(convexity) = convexity else {
        return EdgeConvexityInfo::default();
    };
    let mut result = EdgeConvexityInfo {
        convexity: Some(convexity.clone()),
        dihedral_deg: None,
    };
    let normals = (|| -> Option<((f64, f64, f64), (f64, f64, f64))> {
        let curve = BRepAdaptor_Curve::new(edge).ok()?;
        let middle = 0.5 * (curve.FirstParameter() + curve.LastParameter());
        let value = curve.Value(middle).ok()?;
        let point = (value.X(), value.Y(), value.Z());
        let feat0 = features.first().copied().flatten();
        let feat1 = features.get(1).copied().flatten();
        let first = _known_normal(feat0, point).or_else(|| _outward_normal(edge, faces[0], middle));
        let second =
            _known_normal(feat1, point).or_else(|| _outward_normal(edge, faces[1], middle));
        Some((first?, second?))
    })();
    let Some((first, second)) = normals else {
        return result;
    };
    let dot_val = py_sum_f64(
        [first.0 * second.0, first.1 * second.1, first.2 * second.2],
        0.0,
    );
    let cosine = (-1.0_f64).max(1.0_f64.min(dot_val));
    let between = cosine.acos().to_degrees();
    if convexity == "concave" {
        result.dihedral_deg = Some(py_round(180.0 + between, 6));
    } else if convexity == "convex" {
        result.dihedral_deg = Some(py_round(180.0 - between, 6));
    } else if convexity == "tangent" {
        result.dihedral_deg = Some(180.0);
    }
    result
}

// py: classifier/edge_convexity.py::cylinder_is_concave @ 7a904d158530
pub fn cylinder_is_concave(
    face: &TopoDS_Face,
    surface: &BRepAdaptor_Surface,
    axis_origin: (f64, f64, f64),
    axis_direction: (f64, f64, f64),
) -> Option<bool> {
    let u = 0.5 * (surface.FirstUParameter() + surface.LastUParameter());
    let v = 0.5 * (surface.FirstVParameter() + surface.LastVParameter());
    let mut props = BRepLProp_SLProps::new(surface, u, v, 1, 1e-9).ok()?;
    if !props.IsNormalDefined() {
        return None;
    }
    let normal = props.Normal().ok()?;
    let point = props.Value().ok()?;
    let sign = if face.Orientation() == TopAbs_REVERSED {
        -1.0
    } else {
        1.0
    };
    let offset = (
        point.X() - axis_origin.0,
        point.Y() - axis_origin.1,
        point.Z() - axis_origin.2,
    );
    let along = py_sum_f64(
        [
            offset.0 * axis_direction.0,
            offset.1 * axis_direction.1,
            offset.2 * axis_direction.2,
        ],
        0.0,
    );
    let radial = (
        offset.0 - along * axis_direction.0,
        offset.1 - along * axis_direction.1,
        offset.2 - along * axis_direction.2,
    );
    let outward = py_sum_f64(
        [
            sign * normal.X() * radial.0,
            sign * normal.Y() * radial.1,
            sign * normal.Z() * radial.2,
        ],
        0.0,
    );
    Some(outward < 0.0)
}
