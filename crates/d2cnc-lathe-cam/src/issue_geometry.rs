//! Face and edge ids of lathe blockers, warnings and features (issue_geometry_v1, step-classifier#77, d2o#674).
//!
//! D2O highlights the feature of each reason on its part view. Its display mesh numbers faces in
//! `TopExp_Explorer(shape, FACE)` order and edges in `MapShapesAndAncestors(shape, EDGE, FACE)`
//! order, the order of `classifier.geometry_loader`. The engine keeps this order through the rigid
//! canonical transform, so the ids below are the ids of the STEP that the engine received.
//!
//! An empty list means "the whole part" or "not known" (a healed or knurl region has no link).
//! Ported 1:1 from `lathe_cam/issue_geometry.py`.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Mutex, OnceLock, Weak};

use d2cnc_classifier::feature_register::{_Context, _PartFrame, _section_face_links};
use d2cnc_classifier::models::{EdgeFeature, FaceFeature, StepGeometry};
use d2cnc_classifier::TurnedSectionModel;
use sc_py::{IndexMap, JsonMap, Value};

use crate::material_regions::{classify_material_regions, SectionModel};

pub const CAPABILITY: &str = "issue_geometry_v1";
// The customer sees the line of a sharp corner: the B-rep edges between the two features.
pub const CORNER_REASONS: [&str; 5] = [
    "profile_corner_tool_unavailable",
    "profile_undercut_tool_unavailable",
    "profile_back_shoulder_tool_unavailable",
    "profile_angled_relief_tool_unavailable",
    "profile_sharp_corner_required",
];
// Two faces that touch are on one surface when their surface values agree within these limits.
pub const SAME_SURFACE_MM: f64 = 1e-3;
pub const SAME_DIRECTION: f64 = 1e-6;
// The part changes whose faces come from the features before the engine cuts them into the part (PT-008117).
pub const PRE_CUT_FACE_KINDS: [&str; 2] = ["tap_drill_depth", "drill_point_bottom"];

// py: lathe_cam/issue_geometry.py::_dot @ adb6cae8d702
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: lathe_cam/issue_geometry.py::_coaxial @ 325a12303246
pub fn _coaxial(a: &FaceFeature, b: &FaceFeature) -> bool {
    // The axes of the two faces are one line.
    let (Some(ao), Some(ad), Some(bo), Some(bd)) = (
        a.axis_origin,
        a.axis_direction,
        b.axis_origin,
        b.axis_direction,
    ) else {
        return false;
    };
    if _dot(ad, bd).abs() < 1.0 - SAME_DIRECTION {
        return false;
    }
    let offset = (bo.0 - ao.0, bo.1 - ao.1, bo.2 - ao.2);
    let along = _dot(offset, ad);
    _dot(offset, offset) - along * along <= SAME_SURFACE_MM * SAME_SURFACE_MM
}

// py: lathe_cam/issue_geometry.py::_same_value @ 0bfb41b44f1f
pub fn _same_value(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (Some(av), Some(bv)) => (av - bv).abs() <= SAME_SURFACE_MM,
        _ => false,
    }
}

// py: lathe_cam/issue_geometry.py::_same_surface @ 89b3340e06c1
pub fn _same_surface(a: &FaceFeature, b: &FaceFeature, edge: &EdgeFeature) -> bool {
    // Two faces with the shared `edge` are on the same surface (the two halves of a split face).
    //
    // A cone is fixed by its axis and one straight line on it, so two coaxial cones with a shared
    // straight edge are one cone (two coaxial cones with a shared circle are a corner). A sphere is
    // fixed by its centre and one point.
    if a.surface_type != b.surface_type || a.body_id != b.body_id {
        return false;
    }
    let kind = a.surface_type.as_str();
    if kind == "plane" {
        let normal_a = a.oriented_normal.or(a.normal);
        let normal_b = b.oriented_normal.or(b.normal);
        let (Some(na), Some(nb)) = (normal_a, normal_b) else {
            return false;
        };
        return _dot(na, nb) >= 1.0 - SAME_DIRECTION
            && (_dot(a.center, na) - _dot(b.center, na)).abs() <= SAME_SURFACE_MM;
    }
    if kind == "cylinder" {
        return _coaxial(a, b) && _same_value(a.radius, b.radius);
    }
    if kind == "cone" {
        return edge.curve_type == "line" && _coaxial(a, b);
    }
    if kind == "torus" {
        // The loader keeps the minor radius in `radius` and the major radius in `angular_span`.
        return _coaxial(a, b)
            && _same_value(a.radius, b.radius)
            && _same_value(a.angular_span, b.angular_span);
    }
    if kind == "sphere" {
        if let (Some(ao), Some(bo)) = (a.axis_origin, b.axis_origin) {
            return sc_py::py_dist(&[ao.0, ao.1, ao.2], &[bo.0, bo.1, bo.2]) <= SAME_SURFACE_MM;
        }
        return false;
    }
    false
}

type SectionLinksKey = (bool, [u64; 9], u64);

struct CachedSectionLinks {
    shape_weak: Weak<dyn std::any::Any + Send + Sync>,
    entries: HashMap<SectionLinksKey, BTreeMap<String, Vec<i64>>>,
}

const SECTION_LINKS_CACHE_CAP: usize = 32;

fn section_links_cache() -> &'static Mutex<Vec<(usize, CachedSectionLinks)>> {
    static CACHE: OnceLock<Mutex<Vec<(usize, CachedSectionLinks)>>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(Vec::new()))
}

fn norm_bits(v: f64) -> u64 {
    if v == 0.0 {
        0.0_f64.to_bits()
    } else {
        v.to_bits()
    }
}

fn hash_classified_edges(edges: &BTreeMap<String, JsonMap<String, Value>>) -> u64 {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    for (eid, edge) in edges {
        eid.hash(&mut hasher);
        if let Some(side) = edge.get("side").and_then(Value::as_str) {
            side.hash(&mut hasher);
        }
        if let Some(kind) = edge.get("kind").and_then(Value::as_str) {
            kind.hash(&mut hasher);
        }
        if let Some(pts) = edge.get("points_zr").and_then(Value::as_array) {
            pts.len().hash(&mut hasher);
            for p in pts {
                if let Some(arr) = p.as_array() {
                    for coord in arr {
                        if let Some(v) = coord.as_f64() {
                            norm_bits(v).hash(&mut hasher);
                        }
                    }
                }
            }
        }
        if let Some(fids) = edge.get("face_ids").and_then(Value::as_array) {
            fids.len().hash(&mut hasher);
            for fid in fids {
                if let Some(id) = fid.as_i64() {
                    id.hash(&mut hasher);
                }
            }
        }
    }
    hasher.finish()
}

/// The B-rep faces of each engine feature id of one run.
pub struct GeometryIndex<'a> {
    pub geometry: &'a StepGeometry,
    pub faces: IndexMap<String, Vec<i64>>,
    // The rows of a two-setup result are the features of the finished part (step-classifier#363).
    // Their ids can be the ids of other features of the setup-1 part, so they have their own map.
    pub final_faces: Option<IndexMap<String, Vec<i64>>>,
}

impl<'a> GeometryIndex<'a> {
    // py: lathe_cam/issue_geometry.py::GeometryIndex.__init__ @ 7dfbbfdf732f
    pub fn __init__(geometry: &'a StepGeometry) -> Self {
        Self {
            geometry,
            faces: IndexMap::new(),
            final_faces: None,
        }
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.section_links @ 15f3c972228e
    pub fn section_links(&self, section: &SectionModel) -> BTreeMap<String, Vec<i64>> {
        // Link the section edges to the original faces (the register method).
        let classified = classify_material_regions(section);
        let mut edges: BTreeMap<String, JsonMap<String, Value>> = BTreeMap::new();
        for edge in classified {
            if let Some(eid) = edge.get("edge_id").and_then(Value::as_str) {
                edges.insert(eid.to_string(), edge);
            }
        }
        let same_shape = section
            .shape
            .as_deref()
            .zip(self.geometry.shape_ref())
            .is_some_and(|(a, b)| a.IsSame(b));
        let cache_key: SectionLinksKey = (
            same_shape,
            [
                norm_bits(section.origin.0),
                norm_bits(section.origin.1),
                norm_bits(section.origin.2),
                norm_bits(section.axis.0),
                norm_bits(section.axis.1),
                norm_bits(section.axis.2),
                norm_bits(section.radial.0),
                norm_bits(section.radial.1),
                norm_bits(section.radial.2),
            ],
            hash_classified_edges(&edges),
        );
        let shape_arc = self.geometry.shape.as_ref().map(|s| &s.0);
        let shape_ptr = shape_arc.map(|a| Arc::as_ptr(a) as *const () as usize);
        if let (Some(arc), Some(ptr)) = (shape_arc, shape_ptr) {
            if let Ok(guard) = section_links_cache().lock() {
                if let Some((_, cached)) = guard.iter().find(|(p, entry)| {
                    *p == ptr
                        && entry
                            .shape_weak
                            .upgrade()
                            .is_some_and(|live| Arc::ptr_eq(&live, arc))
                }) {
                    if let Some(hit) = cached.entries.get(&cache_key) {
                        return hit.clone();
                    }
                }
            }
        }
        let turned_model = TurnedSectionModel {
            origin: section.origin,
            axis: section.axis,
            radial: section.radial,
            has_loops: !section.loops.is_empty(),
            issues: section.issues.clone(),
            same_shape_as_geometry: same_shape,
            classified_edges: Vec::new(),
            recognized_rows: Vec::new(),
        };
        let empty_frame = _PartFrame::__init__(None, None, "unavailable", None);
        let context = _Context::__init__(self.geometry, empty_frame);
        let links = _section_face_links(&context, &turned_model, &edges);

        if let (Some(arc), Some(ptr)) = (shape_arc, shape_ptr) {
            if let Ok(mut guard) = section_links_cache().lock() {
                guard.retain(|(_, e)| e.shape_weak.strong_count() > 0);
                if let Some((_, existing)) = guard.iter_mut().find(|(p, entry)| {
                    *p == ptr
                        && entry
                            .shape_weak
                            .upgrade()
                            .is_some_and(|live| Arc::ptr_eq(&live, arc))
                }) {
                    existing.entries.insert(cache_key, links.clone());
                } else {
                    if guard.len() >= SECTION_LINKS_CACHE_CAP {
                        guard.remove(0);
                    }
                    let mut entries = HashMap::new();
                    entries.insert(cache_key, links.clone());
                    guard.push((
                        ptr,
                        CachedSectionLinks {
                            shape_weak: Arc::downgrade(arc),
                            entries,
                        },
                    ));
                }
            }
        }
        links
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.add_section @ 4f1dc329ca29
    pub fn add_section(
        &mut self,
        section: &SectionModel,
        features: &[JsonMap<String, Value>],
    ) -> Option<BTreeMap<String, Vec<i64>>> {
        // Map the features to faces. Returns the links (for the tolerance mapping), or None on a failure.
        //
        // The geometry is a display aid: a failure here never stops the run.
        let links =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| self.section_links(section)))
                .ok()?;
        for feature in features {
            let faces = self._section_faces(feature, &links);
            if !faces.is_empty() {
                if let Some(fid) = feature.get("feature_id").and_then(Value::as_str) {
                    self.faces.insert(fid.to_string(), faces);
                }
            }
        }
        Some(links)
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex._section_faces @ f3c3852f4f0e
    pub fn _section_faces(
        &self,
        feature: &JsonMap<String, Value>,
        links: &BTreeMap<String, Vec<i64>>,
    ) -> Vec<i64> {
        let mut faces: BTreeSet<i64> = BTreeSet::new();
        if let Some(src_edges) = feature.get("source_edges").and_then(Value::as_array) {
            for edge_val in src_edges {
                if let Some(edge) = edge_val.as_str() {
                    if let Some(linked) = links.get(edge) {
                        for &face in linked {
                            faces.insert(face);
                        }
                    }
                }
            }
        }
        if let Some(src_faces) = feature.get("source_face_ids").and_then(Value::as_array) {
            for face_val in src_faces {
                if let Some(fid) = face_val.as_i64() {
                    faces.insert(fid);
                }
            }
        }
        if faces.is_empty() {
            Vec::new()
        } else {
            self.whole_surfaces(&faces).into_iter().collect()
        }
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.feature_faces @ 6fbb5e6e1583
    pub fn feature_faces(
        &self,
        section: &SectionModel,
        features: &[JsonMap<String, Value>],
    ) -> Vec<(JsonMap<String, Value>, Vec<i64>)> {
        // (feature, faces) of each feature of a section, without a change of the index. [] on a failure.
        let Ok(links) =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| self.section_links(section)))
        else {
            return Vec::new();
        };
        features
            .iter()
            .map(|feature| (feature.clone(), self._section_faces(feature, &links)))
            .collect()
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex._row_faces @ 2f4bc78d7db5
    pub fn _row_faces(&self, feature_id: Option<&str>) -> Vec<i64> {
        // The faces of a result row: the finished part of a two-setup result, else the faces of the run.
        if let (Some(final_map), Some(fid)) = (self.final_faces.as_ref(), feature_id) {
            if let Some(faces) = final_map.get(fid) {
                return faces.clone();
            }
        }
        self.faces_of(feature_id)
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.whole_surfaces @ 4456dac2ab9f
    pub fn whole_surfaces(&self, faces: &BTreeSet<i64>) -> BTreeSet<i64> {
        // The faces and the other faces of the same surfaces (step-classifier#329).
        //
        // A CAD system often writes a revolved face as two half faces. The section half plane cuts
        // only one of them, so a feature showed half a ring and a corner half a circle.
        let geometry = self.geometry;
        let mut found: BTreeSet<i64> = faces.clone();
        let mut todo: Vec<i64> = found.iter().copied().collect();
        while let Some(face) = todo.pop() {
            let Some(edge_list) = geometry.face_edges.get(&face) else {
                continue;
            };
            for &edge in edge_list {
                let Some(ef) = geometry.edge_features.get(edge as usize) else {
                    continue;
                };
                for &other in &ef.face_ids {
                    if !found.contains(&other) {
                        if let (Some(fa), Some(fb)) = (
                            geometry.face_features.get(face as usize),
                            geometry.face_features.get(other as usize),
                        ) {
                            if _same_surface(fa, fb, ef) {
                                found.insert(other);
                                todo.push(other);
                            }
                        }
                    }
                }
            }
        }
        found
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.add_face_features @ 6ef2f8384a77
    pub fn add_face_features(&mut self, features: &[JsonMap<String, Value>]) {
        // Features that name their faces (`hole:N`, `mill:N`, `knurl:N`).
        for feature in features {
            let mut face_set: BTreeSet<i64> = BTreeSet::new();
            if let Some(arr) = feature.get("source_face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(id) = v.as_i64() {
                        face_set.insert(id);
                    }
                }
            }
            if !face_set.is_empty() {
                if let Some(fid) = feature.get("feature_id").and_then(Value::as_str) {
                    self.faces
                        .insert(fid.to_string(), face_set.into_iter().collect());
                }
            }
        }
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.faces_of @ 360f87e8a9a1
    pub fn faces_of(&self, feature_id: Option<&str>) -> Vec<i64> {
        let Some(feature_id) = feature_id else {
            return Vec::new();
        };
        if let Some(faces) = self.faces.get(feature_id) {
            return faces.clone();
        }
        // Tolerance warnings use the register ids of the request (turned:<section id>, face:N).
        if let Some(rest) = feature_id.strip_prefix("turned:") {
            return self.faces.get(rest).cloned().unwrap_or_default();
        }
        if let Some(rest) = feature_id.strip_prefix("face:") {
            if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
                if let Ok(face) = rest.parse::<i64>() {
                    if (face as usize) < self.geometry.face_features.len() {
                        return vec![face];
                    }
                }
            }
        }
        Vec::new()
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.shared_edges @ 711ef1c416c6
    pub fn shared_edges(&self, groups: &[Vec<i64>]) -> Vec<i64> {
        // Edges whose two faces belong to two different groups: the line where the features meet.
        let mut owner: BTreeMap<i64, BTreeSet<usize>> = BTreeMap::new();
        for (index, faces) in groups.iter().enumerate() {
            for &face in faces {
                owner.entry(face).or_default().insert(index);
            }
        }
        let mut edges: BTreeSet<i64> = BTreeSet::new();
        for &face in owner.keys() {
            let Some(face_edges) = self.geometry.face_edges.get(&face) else {
                continue;
            };
            for &edge in face_edges {
                let mut groups_of_edge: BTreeSet<usize> = BTreeSet::new();
                if let Some(ef) = self.geometry.edge_features.get(edge as usize) {
                    for &other in &ef.face_ids {
                        if let Some(gset) = owner.get(&other) {
                            for &g in gset {
                                groups_of_edge.insert(g);
                            }
                        }
                    }
                }
                if groups_of_edge.len() > 1 {
                    edges.insert(edge);
                }
            }
        }
        edges.into_iter().collect()
    }

    /// Shared edges between feature groups that belong to an internal (concave) corner.
    ///
    /// Never emits an edge explicitly classified as `"convex"` (filleting a convex outside edge
    /// removes material instead of leaving internal corner radius material). Prefers `"concave"`
    /// edges when convexity is available, and narrows by circular radius when `corner_diameter_mm`
    /// is provided and multiple candidate edges exist.
    pub fn shared_concave_edges(
        &self,
        groups: &[Vec<i64>],
        corner_diameter_mm: Option<f64>,
    ) -> Vec<i64> {
        let all = self.shared_edges(groups);
        if all.is_empty() {
            return all;
        }
        let non_convex: Vec<i64> = all
            .into_iter()
            .filter(|&eid| {
                self.geometry
                    .edge_features
                    .get(eid as usize)
                    .and_then(|ef| ef.convexity.as_deref())
                    != Some("convex")
            })
            .collect();
        let concave: Vec<i64> = non_convex
            .iter()
            .copied()
            .filter(|&eid| {
                self.geometry
                    .edge_features
                    .get(eid as usize)
                    .and_then(|ef| ef.convexity.as_deref())
                    == Some("concave")
            })
            .collect();
        let mut candidates = if !concave.is_empty() {
            concave
        } else {
            non_convex
        };
        if candidates.len() > 1 {
            if let Some(dia) = corner_diameter_mm.filter(|d| d.is_finite() && *d > 0.0) {
                let target_r = dia / 2.0;
                let radius_matched: Vec<i64> = candidates
                    .iter()
                    .copied()
                    .filter(|&eid| {
                        self.geometry
                            .edge_features
                            .get(eid as usize)
                            .is_some_and(|ef| {
                                ef.curve_type == "circle"
                                    && ef.radius.is_some_and(|r| (r - target_r).abs() <= 0.05)
                            })
                    })
                    .collect();
                if !radius_matched.is_empty() {
                    candidates = radius_matched;
                }
            }
        }
        candidates
    }

    pub fn geometry_of_row(
        &self,
        feature_ids: Option<&[String]>,
        reason: Option<&str>,
        use_final: bool,
    ) -> (Vec<i64>, Vec<i64>) {
        let groups: Vec<Vec<i64>> = feature_ids
            .unwrap_or(&[])
            .iter()
            .map(|fid| {
                if use_final {
                    self._row_faces(Some(fid.as_str()))
                } else {
                    self.faces_of(Some(fid.as_str()))
                }
            })
            .collect();
        let mut face_set: BTreeSet<i64> = BTreeSet::new();
        for group in &groups {
            for &face in group {
                face_set.insert(face);
            }
        }
        let faces: Vec<i64> = face_set.into_iter().collect();
        let edges = if reason.is_some_and(|r| CORNER_REASONS.contains(&r)) {
            let non_empty: Vec<Vec<i64>> = groups.into_iter().filter(|g| !g.is_empty()).collect();
            self.shared_edges(&non_empty)
        } else {
            Vec::new()
        };
        (faces, edges)
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.geometry_of @ e2d8bb432161
    pub fn geometry_of(
        &self,
        feature_ids: Option<&[String]>,
        reason: Option<&str>,
    ) -> (Vec<i64>, Vec<i64>) {
        self.geometry_of_row(feature_ids, reason, false)
    }

    // py: lathe_cam/issue_geometry.py::GeometryIndex.attach @ e081830555fe
    pub fn attach(&self, result: &mut JsonMap<String, Value>) {
        // Add `face_ids` and `edge_ids` to every issue and feature row of the result.
        let to_val_arr =
            |ids: Vec<i64>| -> Value { Value::Array(ids.into_iter().map(Value::from).collect()) };
        for collection in ["blockers", "warnings"] {
            if let Some(items) = result.get_mut(collection).and_then(Value::as_array_mut) {
                for item in items {
                    if let Some(issue) = item.as_object_mut() {
                        let fids: Option<Vec<String>> = issue
                            .get("feature_ids")
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(Value::as_str)
                                    .map(ToString::to_string)
                                    .collect()
                            });
                        let reason = issue
                            .get("reason")
                            .and_then(Value::as_str)
                            .map(ToString::to_string);
                        let (faces, edges) = self.geometry_of(fids.as_deref(), reason.as_deref());
                        issue.insert("face_ids".to_string(), to_val_arr(faces));
                        issue.insert("edge_ids".to_string(), to_val_arr(edges));
                    }
                }
            }
        }
        for collection in ["features", "uncovered_features"] {
            if let Some(items) = result.get_mut(collection).and_then(Value::as_array_mut) {
                for item in items {
                    if let Some(row) = item.as_object_mut() {
                        let fid = row
                            .get("feature_id")
                            .and_then(Value::as_str)
                            .map(ToString::to_string);
                        let faces = self._row_faces(fid.as_deref());
                        row.insert("face_ids".to_string(), to_val_arr(faces));
                        row.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                    }
                }
            }
        }
        if let Some(items) = result.get_mut("deviations").and_then(Value::as_array_mut) {
            for item in items {
                let Some(deviation) = item.as_object_mut() else {
                    continue;
                };
                if deviation.get("kind").and_then(Value::as_str) == Some("internal_corner_radius") {
                    // The corner line between the two features, as for a corner blocker.
                    // Setup-2 deviations name features of the finished part (`final_faces`),
                    // so resolve through `_row_faces` when `setup_id == "second_setup"`.
                    let use_final =
                        deviation.get("setup_id").and_then(Value::as_str) == Some("second_setup");
                    let src_fids: Vec<String> = deviation
                        .get("source_feature_ids")
                        .and_then(Value::as_array)
                        .filter(|a| !a.is_empty())
                        .map(|a| {
                            a.iter()
                                .filter_map(Value::as_str)
                                .map(ToString::to_string)
                                .collect()
                        })
                        .unwrap_or_else(|| {
                            deviation
                                .get("feature_id")
                                .and_then(Value::as_str)
                                .map(|s| vec![s.to_string()])
                                .unwrap_or_default()
                        });
                    let groups: Vec<Vec<i64>> = src_fids
                        .iter()
                        .map(|fid| {
                            if use_final {
                                self._row_faces(Some(fid.as_str()))
                            } else {
                                self.faces_of(Some(fid.as_str()))
                            }
                        })
                        .collect();
                    let mut face_set: BTreeSet<i64> = BTreeSet::new();
                    for group in &groups {
                        for &face in group {
                            face_set.insert(face);
                        }
                    }
                    let faces: Vec<i64> = face_set.into_iter().collect();
                    let non_empty: Vec<Vec<i64>> =
                        groups.into_iter().filter(|g| !g.is_empty()).collect();
                    let corner_dia = deviation.get("corner_diameter_mm").and_then(Value::as_f64);
                    let edges = self.shared_concave_edges(&non_empty, corner_dia);
                    deviation.insert("face_ids".to_string(), to_val_arr(faces));
                    deviation.insert("edge_ids".to_string(), to_val_arr(edges));
                } else if deviation
                    .get("kind")
                    .and_then(Value::as_str)
                    .is_some_and(|k| PRE_CUT_FACE_KINDS.contains(&k))
                    && deviation
                        .get("face_ids")
                        .and_then(Value::as_array)
                        .is_some_and(|a| !a.is_empty())
                {
                    // A deeper drill change has the faces of the features before the cut (v1_engine._hole_change_faces):
                    // the cut renumbers the features, so its feature id can name another face of the made part.
                    deviation.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                } else if deviation.get("setup_id").and_then(Value::as_str) == Some("second_setup")
                {
                    // A setup-2 deviation names a feature of the finished part.
                    let fid = deviation
                        .get("feature_id")
                        .and_then(Value::as_str)
                        .map(ToString::to_string);
                    let faces = self._row_faces(fid.as_deref());
                    deviation.insert("face_ids".to_string(), to_val_arr(faces));
                    deviation.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                } else {
                    let fid = deviation
                        .get("feature_id")
                        .and_then(Value::as_str)
                        .map(ToString::to_string);
                    let faces = self.faces_of(fid.as_deref());
                    deviation.insert("face_ids".to_string(), to_val_arr(faces));
                    deviation.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                }
            }
        }
    }
}

// py: lathe_cam/issue_geometry.py::attach_empty @ f630b3f8ae10
pub fn attach_empty(result: &mut JsonMap<String, Value>) {
    // Before the geometry is loaded (a request error): the lists exist and are empty.
    for collection in [
        "blockers",
        "warnings",
        "features",
        "uncovered_features",
        "deviations",
    ] {
        if let Some(items) = result.get_mut(collection).and_then(Value::as_array_mut) {
            for item in items {
                if let Some(obj) = item.as_object_mut() {
                    obj.entry("face_ids".to_string())
                        .or_insert_with(|| Value::Array(Vec::new()));
                    obj.entry("edge_ids".to_string())
                        .or_insert_with(|| Value::Array(Vec::new()));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn dummy_edge(
        index: i64,
        face_ids: Vec<i64>,
        convexity: Option<&str>,
        radius: Option<f64>,
    ) -> EdgeFeature {
        EdgeFeature {
            index,
            curve_type: "circle".to_string(),
            length: 50.0,
            center: (0.0, 0.0, 0.0),
            orientation: 0,
            vertex_ids: Vec::new(),
            face_ids,
            radius,
            body_ids: vec![0],
            curve_origin: None,
            curve_x_direction: None,
            curve_y_direction: None,
            parameter_range: None,
            minor_radius: None,
            convexity: convexity.map(ToString::to_string),
            dihedral_deg: None,
        }
    }

    #[test]
    fn pt012494_attach_uses_final_faces_for_second_setup_and_excludes_convex_edges() {
        let mut geom = StepGeometry::new(
            std::path::PathBuf::from("nose_cap.step"),
            "nose_cap.step".to_string(),
        );
        // Edges:
        // 0: convex edge between setup-1 faces 1 and 6 (Ø33)
        // 1: convex edge between finished faces 12 and 14 (Ø26)
        // 2: concave edge between finished faces 12 and 14 (Ø26)
        geom.edge_features = vec![
            dummy_edge(0, vec![1, 6], Some("convex"), Some(16.5)),
            dummy_edge(1, vec![12, 14], Some("convex"), Some(13.0)),
            dummy_edge(2, vec![12, 14], Some("concave"), Some(13.0)),
        ];
        geom.face_edges.insert(1, vec![0]);
        geom.face_edges.insert(6, vec![0]);
        geom.face_edges.insert(12, vec![1, 2]);
        geom.face_edges.insert(14, vec![1, 2]);

        let mut idx = GeometryIndex::__init__(&geom);
        // Setup-1 map has stale feature IDs pointing to faces [1] and [6].
        idx.faces.insert("profile:section:0:1".to_string(), vec![1]);
        idx.faces.insert("profile:section:0:2".to_string(), vec![6]);
        // Finished-part map (`final_faces`) maps those same IDs to faces [12] and [14].
        let mut ff = IndexMap::new();
        ff.insert("profile:section:0:1".to_string(), vec![12]);
        ff.insert("profile:section:0:2".to_string(), vec![14]);
        idx.final_faces = Some(ff);

        let mut result: JsonMap<String, Value> = serde_json::from_value(json!({
            "blockers": [],
            "warnings": [],
            "features": [],
            "uncovered_features": [],
            "deviations": [
                {
                    "feature_id": "profile:section:0:2",
                    "kind": "internal_corner_radius",
                    "setup_id": "second_setup",
                    "source_feature_ids": ["profile:section:0:1", "profile:section:0:2"],
                    "corner_diameter_mm": 26.0,
                    "radius_mm": 0.4,
                    "allowance_mm": 0.4
                },
                {
                    "feature_id": "profile:section:0:2",
                    "kind": "internal_corner_radius",
                    "source_feature_ids": ["profile:section:0:1", "profile:section:0:2"],
                    "corner_diameter_mm": 33.0,
                    "radius_mm": 0.2,
                    "allowance_mm": 0.4
                }
            ]
        }))
        .unwrap();

        idx.attach(&mut result);
        let devs = result["deviations"].as_array().unwrap();

        // Setup-2 deviation MUST resolve via `final_faces` -> faces [12, 14], concave edge [2] only.
        assert_eq!(devs[0]["face_ids"], json!([12, 14]));
        assert_eq!(devs[0]["edge_ids"], json!([2]));

        // Setup-1 deviation whose only shared edge is convex MUST NOT emit convex edge [0].
        assert_eq!(devs[1]["face_ids"], json!([1, 6]));
        assert_eq!(devs[1]["edge_ids"], json!([]));
    }
}
