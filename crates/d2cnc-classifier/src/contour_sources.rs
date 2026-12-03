//! Link each flat-pattern inner contour to the B-Rep faces that made it.

use std::collections::BTreeSet;
use std::sync::Arc;

use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE};
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::TopTools_IndexedDataMapOfShapeListOfShape;
use sc_occ::TopoDS::TopoDS_Edge;
use sc_py::{JsonMap, Value};

use crate::models::StepGeometry;

pub const CONTOUR_SOURCES_VERSION: &str = "panel_loop_wall_faces/v1";
const _LOOKUP_ATTRIBUTE: &str = "_contour_source_edge_lookup";

// py: classifier/contour_sources.py::edge_index @ c4cdd42f114a
pub fn edge_index(geometry: &StepGeometry, edge: &TopoDS_Edge) -> Option<i64> {
    let lookup = _edge_lookup(geometry)?;
    let mapped = i64::from(lookup.FindIndex(edge));
    if mapped <= 0 || (mapped as usize) > geometry.edge_features.len() {
        return None;
    }
    Some(mapped - 1)
}

// py: classifier/contour_sources.py::contour_source @ 1012e4ea7aff
pub fn contour_source(
    geometry: &StepGeometry,
    panel_id: i64,
    edge_ids: Option<&[i64]>,
    clipped: bool,
) -> JsonMap<String, Value> {
    let edge_count = geometry.edge_features.len() as i64;
    let mut edge_set: BTreeSet<i64> = BTreeSet::new();
    if let Some(ids) = edge_ids {
        for &edge in ids {
            if edge >= 0 && edge < edge_count {
                edge_set.insert(edge);
            }
        }
    }
    let edges: Vec<i64> = edge_set.into_iter().collect();
    let mut wall_set: BTreeSet<i64> = BTreeSet::new();
    for &edge in &edges {
        for &face_id in &geometry.edge_features[edge as usize].face_ids {
            if face_id != panel_id {
                wall_set.insert(face_id);
            }
        }
    }
    let walls: Vec<i64> = wall_set.into_iter().collect();
    let mut out = JsonMap::new();
    out.insert("panel_id".to_string(), Value::from(panel_id));
    out.insert("edge_ids".to_string(), serde_json::json!(edges));
    out.insert("wall_face_ids".to_string(), serde_json::json!(walls));
    out.insert("clipped".to_string(), Value::Bool(clipped));
    out
}

// py: classifier/contour_sources.py::_edge_lookup @ 9430021c60c2
pub fn _edge_lookup(
    geometry: &StepGeometry,
) -> Option<Arc<TopTools_IndexedDataMapOfShapeListOfShape>> {
    if let Some(cached) =
        geometry.cache_get::<TopTools_IndexedDataMapOfShapeListOfShape>(_LOOKUP_ATTRIBUTE)
    {
        return Some(cached);
    }
    let shape = geometry.shape_ref()?;
    let mut edge_faces = TopTools_IndexedDataMapOfShapeListOfShape::new();
    topexp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, &mut edge_faces).ok()?;
    let arc = Arc::new(edge_faces);
    geometry.cache_set(_LOOKUP_ATTRIBUTE, Arc::clone(&arc));
    Some(arc)
}
