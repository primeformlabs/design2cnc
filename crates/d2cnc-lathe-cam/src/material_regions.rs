//! Ordered meridian topology, with the source B-rep retained as authority.

use std::f64::consts::PI;
use std::sync::Arc;

use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf};
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Transform,
};
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::GeomAbs_CurveType;
use sc_occ::ShapeFix::ShapeFix_Face;
use sc_occ::TopAbs::TopAbs_FACE;
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Compound, TopoDS_Face, TopoDS_Shape, TopoDS_Wire};
use sc_occ::GC::GC_MakeArcOfCircle;
use sc_py::{py_sorted_by_key, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::geometry_service::acceptance_budgets;
use crate::meridian_section::{
    classify_faces, section as meridian_section, FaceClass, Piece, _Frame,
};
use crate::section_boolean::{boolean, from_section, signed_area};
use crate::section_target::SectionTarget;

// A control point this far from the chord still makes the curve that chord.
pub const STRAIGHT_SPLINE_TOL_MM: f64 = 1e-7;

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn edge_points_zr(edge: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    edge.get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let a = p.as_array()?;
            Some((val_f64(a.first())?, val_f64(a.get(1))?))
        })
        .collect()
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

pub struct SectionModel {
    pub source_sha256: String,
    pub frame_id: String,
    pub origin: (f64, f64, f64),
    pub axis: (f64, f64, f64),
    pub radial: (f64, f64, f64),
    pub loops: Vec<JsonMap<String, Value>>,
    pub _faces: Option<Vec<TopoDS_Face>>,
    pub issues: Vec<JsonMap<String, Value>>,
    pub reconstruction: JsonMap<String, Value>,
    pub face_classes: Vec<FaceClass>,
    pub shape: Option<Arc<TopoDS_Shape>>,
}

impl Clone for SectionModel {
    fn clone(&self) -> Self {
        Self {
            source_sha256: self.source_sha256.clone(),
            frame_id: self.frame_id.clone(),
            origin: self.origin,
            axis: self.axis,
            radial: self.radial,
            loops: self.loops.clone(),
            _faces: None,
            issues: self.issues.clone(),
            reconstruction: self.reconstruction.clone(),
            face_classes: self.face_classes.clone(),
            shape: self.shape.clone(),
        }
    }
}

impl std::fmt::Debug for SectionModel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SectionModel")
            .field("source_sha256", &self.source_sha256)
            .field("frame_id", &self.frame_id)
            .field("origin", &self.origin)
            .field("axis", &self.axis)
            .field("radial", &self.radial)
            .field("loops", &self.loops)
            .field("issues", &self.issues)
            .field("reconstruction", &self.reconstruction)
            .finish()
    }
}

impl SectionModel {
    pub fn new(
        source_sha256: impl Into<String>,
        frame_id: impl Into<String>,
        origin: (f64, f64, f64),
        axis: (f64, f64, f64),
        radial: (f64, f64, f64),
    ) -> Self {
        Self {
            source_sha256: source_sha256.into(),
            frame_id: frame_id.into(),
            origin,
            axis,
            radial,
            loops: Vec::new(),
            _faces: None,
            issues: Vec::new(),
            reconstruction: JsonMap::new(),
            face_classes: Vec::new(),
            shape: None,
        }
    }

    // py: lathe_cam/material_regions.py::SectionModel.faces @ b8a092458b80
    pub fn faces(&mut self) -> &[TopoDS_Face] {
        if self._faces.is_none() {
            self._faces = Some(_region_faces(self));
        }
        self._faces.as_deref().unwrap_or(&[])
    }

    // py: lathe_cam/material_regions.py::SectionModel.to_dict @ 25c7ba54096f
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let verified = self
            .reconstruction
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
            && self.issues.is_empty();
        let mut out = JsonMap::new();
        out.insert(
            "schema_version".to_string(),
            Value::String("ordered-material-regions/v1".to_string()),
        );
        out.insert(
            "source_sha256".to_string(),
            Value::String(self.source_sha256.clone()),
        );
        out.insert("frame_id".to_string(), Value::String(self.frame_id.clone()));
        out.insert(
            "origin".to_string(),
            serde_json::json!([self.origin.0, self.origin.1, self.origin.2]),
        );
        out.insert(
            "axis".to_string(),
            serde_json::json!([self.axis.0, self.axis.1, self.axis.2]),
        );
        out.insert(
            "radial".to_string(),
            serde_json::json!([self.radial.0, self.radial.1, self.radial.2]),
        );
        out.insert(
            "loops".to_string(),
            Value::Array(self.loops.iter().cloned().map(Value::Object).collect()),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(self.issues.iter().cloned().map(Value::Object).collect()),
        );
        out.insert(
            "reconstruction".to_string(),
            Value::Object(self.reconstruction.clone()),
        );
        out.insert(
            "status".to_string(),
            Value::String(if verified { "verified" } else { "unresolved" }.to_string()),
        );
        out
    }
}

// py: lathe_cam/material_regions.py::_unit @ 78af8aae50aa
pub fn _unit(v: (f64, f64, f64)) -> ScResult<(f64, f64, f64)> {
    if !(v.0.is_finite() && v.1.is_finite() && v.2.is_finite()) {
        return Err(ScError::ValueError(
            "finite three-dimensional axis required".to_string(),
        ));
    }
    let n = (v.0 * v.0 + v.1 * v.1 + v.2 * v.2).sqrt();
    if n < 1e-12 {
        return Err(ScError::ValueError("zero axis".to_string()));
    }
    Ok((v.0 / n, v.1 / n, v.2 / n))
}

// py: lathe_cam/material_regions.py::_dot @ 2262a5241f13
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: lathe_cam/material_regions.py::_area @ 392ea3e21698
pub fn _area(points: &[(f64, f64)]) -> f64 {
    let n = points.len();
    if n == 0 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = points[i];
        let b = points[(i + 1) % n];
        sum += a.0 * b.1 - a.1 * b.0;
    }
    sum / 2.0
}

// py: lathe_cam/material_regions.py::_straight_spline @ 1513bacc9137
pub fn _straight_spline(curve: &BRepAdaptor_Curve) -> bool {
    let kind = curve.GetType();
    let poles: Vec<(f64, f64, f64)> = if kind == GeomAbs_CurveType::GeomAbs_BSplineCurve {
        let Ok(source) = curve.BSpline() else {
            return false;
        };
        let count = source.NbPoles();
        if source.IsRational() && (1..=count).any(|i| source.Weight(i).map_or(true, |w| w <= 0.0)) {
            return false;
        }
        let mut pts = Vec::with_capacity(count.max(0) as usize);
        for i in 1..=count {
            let Ok(p) = source.Pole(i) else {
                return false;
            };
            pts.push((p.X(), p.Y(), p.Z()));
        }
        pts
    } else if kind == GeomAbs_CurveType::GeomAbs_BezierCurve {
        let Ok(source) = curve.Bezier() else {
            return false;
        };
        let count = source.NbPoles();
        if source.IsRational() && (1..=count).any(|i| source.Weight(i).map_or(true, |w| w <= 0.0)) {
            return false;
        }
        let mut pts = Vec::with_capacity(count.max(0) as usize);
        for i in 1..=count {
            let Ok(p) = source.Pole(i) else {
                return false;
            };
            pts.push((p.X(), p.Y(), p.Z()));
        }
        pts
    } else {
        return false;
    };

    let (Ok(a), Ok(b)) = (
        curve.Value(curve.FirstParameter()),
        curve.Value(curve.LastParameter()),
    ) else {
        return false;
    };
    let chord = (b.X() - a.X(), b.Y() - a.Y(), b.Z() - a.Z());
    let length = _dot(chord, chord).sqrt();
    if length <= STRAIGHT_SPLINE_TOL_MM {
        return false;
    }
    let unit = (chord.0 / length, chord.1 / length, chord.2 / length);
    let mut along: Vec<f64> = Vec::with_capacity(poles.len());
    for pole in poles {
        let v = (pole.0 - a.X(), pole.1 - a.Y(), pole.2 - a.Z());
        let proj = _dot(v, unit);
        along.push(proj);
        let off = (
            v.0 - proj * unit.0,
            v.1 - proj * unit.1,
            v.2 - proj * unit.2,
        );
        if _dot(off, off).sqrt() > STRAIGHT_SPLINE_TOL_MM {
            return false;
        }
    }
    let steps: Vec<f64> = along.windows(2).map(|w| w[1] - w[0]).collect();
    steps.iter().all(|&s| s >= -STRAIGHT_SPLINE_TOL_MM)
        || steps.iter().all(|&s| s <= STRAIGHT_SPLINE_TOL_MM)
}

// py: lathe_cam/material_regions.py::extract_section_loops @ dceaabaf2e4e
pub fn extract_section_loops(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: Option<(f64, f64, f64)>,
    tolerance_mm: Option<f64>,
) -> ScResult<SectionModel> {
    let axis = _unit(axis)?;
    let radial_raw = match radial {
        Some(r) => r,
        None => {
            let seeds = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)];
            let mut seed = seeds[0];
            let mut best_d = _dot(seed, axis).abs();
            for &s in &seeds[1..] {
                let d = _dot(s, axis).abs();
                if d < best_d {
                    best_d = d;
                    seed = s;
                }
            }
            let d = _dot(seed, axis);
            (
                seed.0 - d * axis.0,
                seed.1 - d * axis.1,
                seed.2 - d * axis.2,
            )
        }
    };
    let radial = _unit(radial_raw)?;
    if _dot(radial, axis).abs() > 1e-9 {
        return Err(ScError::ValueError(
            "section radial direction must be perpendicular to spindle".to_string(),
        ));
    }
    if !(origin.0.is_finite() && origin.1.is_finite() && origin.2.is_finite()) {
        return Err(ScError::ValueError("finite origin required".to_string()));
    }
    let max_tol = acceptance_budgets()["curve_approx_tol_mm"];
    let tol = tolerance_mm.unwrap_or(max_tol);
    if !tol.is_finite() || !(0.0 < tol && tol <= max_tol) {
        return Err(ScError::ValueError(
            "approximation may not exceed existing policy".to_string(),
        ));
    }
    if let Some(target) = geometry.cache_get::<SectionTarget>("section_target") {
        // A target built in 2D (section_target.SectionTarget): its section is exact and known.
        return target.section_model(origin, axis, radial);
    }
    let mut model = SectionModel::new(
        geometry.source_sha256.clone().unwrap_or_default(),
        "original_spindle",
        origin,
        axis,
        radial,
    );
    if geometry.body_count != 1 || geometry.shape_ref().is_none() {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("single_original_solid_required".to_string()),
        );
        model.issues.push(issue);
        model._faces = Some(Vec::new());
        return Ok(model);
    }
    let result = meridian_section(geometry, origin, axis, radial)?;
    model.face_classes = result.faces;
    if let Some(shape) = geometry.shape.as_ref() {
        if let Some(s) = shape.0.downcast_ref::<TopoDS_Shape>() {
            // Keep an Arc clone of the underlying shape via OpaqueShape downcast isn't Arc<TopoDS_Shape>,
            // so clone via BRepBuilderAPI_Copy? No — TopoDS_Shape has no Clone; wrap from geometry.shape.
            let _ = s;
        }
        if let Ok(arc_shape) = Arc::clone(&shape.0).downcast::<TopoDS_Shape>() {
            model.shape = Some(arc_shape);
        }
    }
    let chains: Vec<Vec<JsonMap<String, Value>>> = result
        .loops
        .iter()
        .map(|pieces| _loop_edges(pieces, tol))
        .collect();
    Ok(_finish_model(model, chains))
}

// py: lathe_cam/material_regions.py::section_from_pieces @ 59cacbb76732
pub fn section_from_pieces(
    source_sha256: &str,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
    loops: &[Vec<Piece>],
    tol: Option<f64>,
) -> SectionModel {
    let tol = tol.unwrap_or_else(|| acceptance_budgets()["curve_approx_tol_mm"]);
    let model = SectionModel::new(source_sha256, "original_spindle", origin, axis, radial);
    let chains: Vec<Vec<JsonMap<String, Value>>> = loops
        .iter()
        .map(|pieces| _loop_edges(pieces, tol))
        .collect();
    _finish_model(model, chains)
}

// py: lathe_cam/material_regions.py::_finish_model @ 749f97ae574c
pub fn _finish_model(
    mut model: SectionModel,
    chains: Vec<Vec<JsonMap<String, Value>>>,
) -> SectionModel {
    let closed: Vec<bool> = chains
        .iter()
        .map(|c| {
            if c.is_empty() {
                return false;
            }
            let first_pts = edge_points_zr(&c[0]);
            let last_pts = edge_points_zr(c.last().unwrap());
            let (Some(&p_end), Some(&p_start)) = (last_pts.last(), first_pts.first()) else {
                return false;
            };
            if dist2(p_end, p_start) > 1e-9 {
                return false;
            }
            c.windows(2).all(|w| {
                let pa = edge_points_zr(&w[0]);
                let pb = edge_points_zr(&w[1]);
                match (pa.last(), pb.first()) {
                    (Some(&ea), Some(&sb)) => dist2(ea, sb) <= 1e-9,
                    _ => false,
                }
            })
        })
        .collect();

    for edges in &chains {
        for edge in edges {
            if edge.get("kind").and_then(Value::as_str) == Some("unsupported_curve") {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String("section_curve_approximated".to_string()),
                );
                issue.insert(
                    "curve".to_string(),
                    edge.get("curve").cloned().unwrap_or(Value::Null),
                );
                issue.insert(
                    "face_ids".to_string(),
                    edge.get("face_ids").cloned().unwrap_or(Value::Null),
                );
                issue.insert(
                    "approximation_bound_mm".to_string(),
                    edge.get("approximation_bound_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                model.issues.push(issue);
            }
        }
    }
    for &ok in &closed {
        if !ok {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("section_wire_not_closed".to_string()),
            );
            model.issues.push(issue);
        }
    }

    let polygons: Vec<Vec<(f64, f64)>> = chains
        .iter()
        .map(|edges| {
            let mut pts = Vec::new();
            for e in edges {
                let ep = edge_points_zr(e);
                if ep.len() > 1 {
                    pts.extend_from_slice(&ep[..ep.len() - 1]);
                }
            }
            pts
        })
        .collect();

    let mut depth: Vec<usize> = Vec::with_capacity(chains.len());
    let mut parent: Vec<Option<usize>> = Vec::with_capacity(chains.len());
    for (i, polygon) in polygons.iter().enumerate() {
        let containers: Vec<usize> = (0..polygons.len())
            .filter(|&j| j != i && closed[j] && closed[i] && _contains(&polygons[j], polygon))
            .collect();
        depth.push(containers.len());
        let p = containers.iter().copied().min_by(|&a, &b| {
            _area(&polygons[a])
                .abs()
                .total_cmp(&_area(&polygons[b]).abs())
        });
        parent.push(p);
    }

    let outer_raw: Vec<usize> = (0..chains.len()).filter(|&i| depth[i] % 2 == 0).collect();
    let outer = py_sorted_by_key(
        outer_raw,
        |&i| {
            let k = _loop_key(&chains[i]);
            (PyFloat(k.0), PyFloat(k.1))
        },
        false,
    );

    for (region, i) in outer.into_iter().enumerate() {
        let hole_idxs_raw: Vec<usize> = (0..chains.len())
            .filter(|&j| depth[j] % 2 == 1 && parent[j] == Some(i))
            .collect();
        let hole_idxs = py_sorted_by_key(
            hole_idxs_raw,
            |&j| {
                let k = _loop_key(&chains[j]);
                (PyFloat(k.0), PyFloat(k.1))
            },
            false,
        );
        let mut members = Vec::with_capacity(1 + hole_idxs.len());
        members.push(i);
        members.extend(hole_idxs);
        for j in members {
            let hole = j != i;
            let mut edges = chains[j].clone();
            if closed[j] && (_area(&polygons[j]) > 0.0) == hole {
                edges = edges.iter().rev().map(_reverse_edge).collect();
            }
            if closed[j] {
                edges = _rotate_to_start(edges);
            }
            let mut lp = JsonMap::new();
            lp.insert("region_index".to_string(), serde_json::json!(region));
            lp.insert("hole".to_string(), Value::Bool(hole));
            lp.insert(
                "edges".to_string(),
                Value::Array(edges.into_iter().map(Value::Object).collect()),
            );
            model.loops.push(lp);
        }
    }
    if model.loops.is_empty() {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("empty_material_section".to_string()),
        );
        model.issues.push(issue);
    }
    model
}

// py: lathe_cam/material_regions.py::_loop_key @ a32ff9a0f01e
pub fn _loop_key(edges: &[JsonMap<String, Value>]) -> (f64, f64) {
    let mut best = (f64::INFINITY, f64::INFINITY);
    for e in edges {
        for (z, r) in edge_points_zr(e) {
            let key = (r, z);
            if key.0 < best.0 || (key.0 == best.0 && key.1 < best.1) {
                best = key;
            }
        }
    }
    best
}

// py: lathe_cam/material_regions.py::_rotate_to_start @ d626ac3f9087
pub fn _rotate_to_start(edges: Vec<JsonMap<String, Value>>) -> Vec<JsonMap<String, Value>> {
    let n = edges.len();
    if n == 0 {
        return edges;
    }
    let axis: Vec<usize> = edges
        .iter()
        .enumerate()
        .filter_map(|(i, e)| {
            let pts = edge_points_zr(e);
            let max_r = pts.iter().map(|p| p.1.abs()).fold(0.0_f64, f64::max);
            if max_r < 1e-8 {
                Some(i)
            } else {
                None
            }
        })
        .collect();
    let start = if !axis.is_empty() {
        let mut first = axis[0];
        let mut best_z = edge_points_zr(&edges[first])[0].0;
        for &i in &axis[1..] {
            let z = edge_points_zr(&edges[i])[0].0;
            if z < best_z {
                best_z = z;
                first = i;
            }
        }
        (first + n - 1) % n
    } else {
        let mut best_i = 0;
        let last0 = *edge_points_zr(&edges[0]).last().unwrap();
        let mut best_k = (last0.0, -last0.1);
        for (i, e) in edges.iter().enumerate().skip(1) {
            let last = *edge_points_zr(e).last().unwrap();
            let k = (last.0, -last.1);
            if k.0 < best_k.0 || (k.0 == best_k.0 && k.1 < best_k.1) {
                best_k = k;
                best_i = i;
            }
        }
        best_i
    };
    let mut out = Vec::with_capacity(n);
    out.extend_from_slice(&edges[start..]);
    out.extend_from_slice(&edges[..start]);
    out
}

// py: lathe_cam/material_regions.py::_reverse_edge @ aaabcb0ec42c
pub fn _reverse_edge(edge: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut out = edge.clone();
    if let Some(arr) = edge.get("points_zr").and_then(Value::as_array) {
        let mut rev = arr.clone();
        rev.reverse();
        out.insert("points_zr".to_string(), Value::Array(rev));
    }
    if edge.get("kind").and_then(Value::as_str) == Some("arc") {
        if let Some(sw) = val_f64(edge.get("sweep_rad")) {
            out.insert("sweep_rad".to_string(), serde_json::json!(-sw));
        }
    }
    out
}

// py: lathe_cam/material_regions.py::_loop_edges @ d3c3676edb69
pub fn _loop_edges(pieces: &[Piece], tol: f64) -> Vec<JsonMap<String, Value>> {
    let mut edges = Vec::with_capacity(pieces.len());
    for piece in pieces {
        let mut rec = JsonMap::new();
        if piece.kind == "line" {
            rec.insert("kind".to_string(), Value::String("line".to_string()));
            rec.insert(
                "points_zr".to_string(),
                serde_json::json!([[piece.a.0, piece.a.1], [piece.b.0, piece.b.1]]),
            );
            rec.insert("radius_mm".to_string(), Value::Null);
            rec.insert("approximation_bound_mm".to_string(), serde_json::json!(0.0));
            rec.insert("face_ids".to_string(), serde_json::json!(piece.face_ids));
        } else if piece.kind == "arc" {
            let radius = piece.radius.unwrap();
            let sweep = piece.sweep.unwrap();
            let c = piece.center.unwrap();
            let max_angle = 2.0 * (1.0 - (tol / radius).min(1.0)).max(-1.0).acos();
            let n = ((sweep.abs() / max_angle).ceil() as usize).max(2);
            let bound = radius * (1.0 - (sweep.abs() / (n as f64) / 2.0).cos());
            let start = (piece.a.1 - c.1).atan2(piece.a.0 - c.0);
            let mut points: Vec<(f64, f64)> = (0..=n)
                .map(|j| {
                    let ang = start + sweep * (j as f64) / (n as f64);
                    (c.0 + radius * ang.cos(), c.1 + radius * ang.sin())
                })
                .collect();
            points[0] = piece.a;
            *points.last_mut().unwrap() = piece.b;
            rec.insert("kind".to_string(), Value::String("arc".to_string()));
            rec.insert(
                "points_zr".to_string(),
                Value::Array(
                    points
                        .into_iter()
                        .map(|(z, r)| serde_json::json!([z, r]))
                        .collect(),
                ),
            );
            rec.insert("radius_mm".to_string(), serde_json::json!(radius));
            rec.insert(
                "approximation_bound_mm".to_string(),
                serde_json::json!(bound),
            );
            rec.insert("center_zr_mm".to_string(), serde_json::json!([c.0, c.1]));
            rec.insert("sweep_rad".to_string(), serde_json::json!(sweep));
            rec.insert("face_ids".to_string(), serde_json::json!(piece.face_ids));
        } else {
            let pts: Vec<Value> = piece
                .points
                .as_deref()
                .unwrap_or(&[])
                .iter()
                .map(|&(z, r)| serde_json::json!([z, r]))
                .collect();
            rec.insert(
                "kind".to_string(),
                Value::String("unsupported_curve".to_string()),
            );
            rec.insert("points_zr".to_string(), Value::Array(pts));
            rec.insert("radius_mm".to_string(), Value::Null);
            rec.insert(
                "approximation_bound_mm".to_string(),
                piece
                    .bound
                    .map(|b| serde_json::json!(b))
                    .unwrap_or(Value::Null),
            );
            rec.insert(
                "curve".to_string(),
                piece
                    .curve
                    .as_ref()
                    .map(|c| Value::String(c.clone()))
                    .unwrap_or(Value::Null),
            );
            rec.insert("face_ids".to_string(), serde_json::json!(piece.face_ids));
        }
        edges.push(rec);
    }
    edges
}

// py: lathe_cam/material_regions.py::_contains @ 9f2160eb8d2c
pub fn _contains(polygon: &[(f64, f64)], other: &[(f64, f64)]) -> bool {
    let n = polygon.len();
    if n == 0 {
        return false;
    }
    for &(z, r) in other {
        let mut inside = false;
        let mut on = false;
        for i in 0..n {
            let (z0, r0) = polygon[i];
            let (z1, r1) = polygon[(i + 1) % n];
            if ((z1 - z0) * (r - r0) - (r1 - r0) * (z - z0)).abs() <= 1e-12
                && z0.min(z1) - 1e-9 <= z
                && z <= z0.max(z1) + 1e-9
                && r0.min(r1) - 1e-9 <= r
                && r <= r0.max(r1) + 1e-9
            {
                on = true;
                break;
            }
            if (r0 > r) != (r1 > r) && z < z0 + (z1 - z0) * (r - r0) / (r1 - r0) {
                inside = !inside;
            }
        }
        if !on {
            return inside;
        }
    }
    false
}

// py: lathe_cam/material_regions.py::_region_faces @ 950e1a8614af
pub fn _region_faces(model: &SectionModel) -> Vec<TopoDS_Face> {
    if model.issues.iter().any(|i| {
        matches!(
            i.get("code").and_then(Value::as_str),
            Some("section_wire_not_closed" | "single_original_solid_required")
        )
    }) {
        return Vec::new();
    }
    let o = model.origin;
    let a = model.axis;
    let r = model.radial;
    let point = |p: (f64, f64)| -> gp_Pnt {
        gp_Pnt::new(
            o.0 + a.0 * p.0 + r.0 * p.1,
            o.1 + a.1 * p.0 + r.1 * p.1,
            o.2 + a.2 * p.0 + r.2 * p.1,
        )
    };
    let mut wires: Vec<(&JsonMap<String, Value>, TopoDS_Wire)> = Vec::new();
    for lp in &model.loops {
        let mut builder = BRepBuilderAPI_MakeWire::new();
        let Some(edges) = lp.get("edges").and_then(Value::as_array) else {
            return Vec::new();
        };
        for e_val in edges {
            let Some(edge) = e_val.as_object() else {
                continue;
            };
            let pts = edge_points_zr(edge);
            if edge.get("kind").and_then(Value::as_str) == Some("arc") {
                if pts.len() < 3 {
                    return Vec::new();
                }
                let Ok(arc_mk) = GC_MakeArcOfCircle::from_3pnts(
                    &point(pts[0]),
                    &point(pts[pts.len() / 2]),
                    &point(*pts.last().unwrap()),
                ) else {
                    return Vec::new();
                };
                let Ok(curve) = arc_mk.Value() else {
                    return Vec::new();
                };
                let Ok(mut edge_mk) = BRepBuilderAPI_MakeEdge::from_curve(&curve) else {
                    return Vec::new();
                };
                let Ok(oc_edge) = edge_mk.Edge() else {
                    return Vec::new();
                };
                if builder.Add(&oc_edge).is_err() {
                    return Vec::new();
                }
            } else {
                for w in pts.windows(2) {
                    let Ok(mut edge_mk) =
                        BRepBuilderAPI_MakeEdge::from_pnts(&point(w[0]), &point(w[1]))
                    else {
                        return Vec::new();
                    };
                    let Ok(oc_edge) = edge_mk.Edge() else {
                        return Vec::new();
                    };
                    if builder.Add(&oc_edge).is_err() {
                        return Vec::new();
                    }
                }
            }
        }
        if !builder.IsDone() {
            return Vec::new();
        }
        let Ok(wire) = builder.Wire() else {
            return Vec::new();
        };
        wires.push((lp, wire));
    }

    let mut faces: Vec<TopoDS_Face> = Vec::new();
    for (index, (lp, wire)) in wires.iter().enumerate() {
        if lp.get("hole").and_then(Value::as_bool).unwrap_or(false) {
            continue;
        }
        let region = lp
            .get("region_index")
            .and_then(Value::as_u64)
            .map(|u| u as usize)
            .unwrap_or(index);
        let Ok(mut maker) = BRepBuilderAPI_MakeFace::from_wire(wire, true) else {
            return Vec::new();
        };
        for (other, hole) in &wires {
            let is_hole = other.get("hole").and_then(Value::as_bool).unwrap_or(false);
            let other_region = other
                .get("region_index")
                .and_then(Value::as_u64)
                .map(|u| u as usize);
            if is_hole && other_region == Some(region) && maker.Add(hole).is_err() {
                return Vec::new();
            }
        }
        if !maker.IsDone() {
            return Vec::new();
        }
        let Ok(raw_face) = maker.Face() else {
            return Vec::new();
        };
        let Ok(mut fix) = ShapeFix_Face::new(&raw_face) else {
            return Vec::new();
        };
        let _ = fix.FixOrientation();
        let _ = fix.Perform();
        let Ok(fixed_face) = fix.Face() else {
            return Vec::new();
        };
        faces.push(fixed_face);
    }
    faces
}

// py: lathe_cam/material_regions.py::section_volume @ 1d5eaaa8541a
pub fn section_volume(model: &SectionModel) -> f64 {
    let mut moment = 0.0_f64;
    for lp in &model.loops {
        let Some(edges) = lp.get("edges").and_then(Value::as_array) else {
            continue;
        };
        for e_val in edges {
            let Some(edge) = e_val.as_object() else {
                continue;
            };
            let pts = edge_points_zr(edge);
            if edge.get("kind").and_then(Value::as_str) == Some("arc") {
                let c_arr = edge.get("center_zr_mm").and_then(Value::as_array).unwrap();
                let cz = val_f64(c_arr.first()).unwrap();
                let cr = val_f64(c_arr.get(1)).unwrap();
                let radius = val_f64(edge.get("radius_mm")).unwrap();
                let sweep = val_f64(edge.get("sweep_rad")).unwrap();
                let t0 = (pts[0].1 - cr).atan2(pts[0].0 - cz);
                let first_moment = |t: f64| -> f64 {
                    radius / 2.0
                        * (-cr * cr * t.cos()
                            + 2.0 * cr * radius * (t / 2.0 - (2.0 * t).sin() / 4.0)
                            + radius * radius * (-t.cos() + t.cos().powi(3) / 3.0))
                };
                moment += first_moment(t0 + sweep) - first_moment(t0);
            } else {
                for w in pts.windows(2) {
                    let (z0, r0) = w[0];
                    let (z1, r1) = w[1];
                    moment += -(z1 - z0) * (r0 * r0 + r0 * r1 + r1 * r1) / 6.0;
                }
            }
        }
    }
    2.0 * PI * moment
}

// py: lathe_cam/material_regions.py::validate_region_reconstruction @ 42b354a2f6ad
pub fn validate_region_reconstruction(
    model: &mut SectionModel,
    geometry: &StepGeometry,
) -> ScResult<JsonMap<String, Value>> {
    let geom_sha = geometry.source_sha256.as_deref().unwrap_or("");
    if !model.issues.is_empty() || model.loops.is_empty() || model.source_sha256 != geom_sha {
        let mut rec = JsonMap::new();
        rec.insert("ok".to_string(), Value::Bool(false));
        rec.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        rec.insert(
            "reason".to_string(),
            Value::String("section_or_identity_unresolved".to_string()),
        );
        model.reconstruction = rec.clone();
        return Ok(rec);
    }
    if geometry
        .runtime_cache
        .lock()
        .is_ok_and(|g| g.contains_key("section_target"))
    {
        return Ok(model.reconstruction.clone());
    }
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let classes: Vec<FaceClass> = if model.face_classes.is_empty() {
        classify_faces(
            shape,
            &_Frame::__init__(model.origin, model.axis, model.radial),
        )?
    } else {
        model.face_classes.clone()
    };
    let off_axis: Vec<i64> = classes
        .iter()
        .filter(|c| !c.coaxial)
        .map(|c| c.index)
        .collect();
    let mut props = GProp_GProps::new();
    brepgprop::VolumeProperties(shape, &mut props)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let solid = props.Mass().abs();
    let revolved = section_volume(model);
    let limits = acceptance_budgets();
    let allowed = limits["boolean_empty_volume_mm3"].max(1e-7 * solid);
    let agree = (revolved - solid).abs() <= allowed;
    let ok = off_axis.is_empty() && agree;
    let reason = if ok {
        "faces_of_revolution_and_pappus_volume_agree"
    } else if !off_axis.is_empty() {
        "face_not_of_revolution_about_spindle"
    } else {
        "pappus_volume_differs"
    };

    let mut diag = JsonMap::new();
    diag.insert("original_volume_mm3".to_string(), serde_json::json!(solid));
    diag.insert(
        "section_volume_mm3".to_string(),
        serde_json::json!(revolved),
    );
    diag.insert(
        "difference_mm3".to_string(),
        serde_json::json!(revolved - solid),
    );
    diag.insert("allowed_mm3".to_string(), serde_json::json!(allowed));
    diag.insert(
        "faces_not_of_revolution".to_string(),
        serde_json::json!(off_axis.iter().take(64).copied().collect::<Vec<_>>()),
    );
    diag.insert(
        "faces_not_of_revolution_count".to_string(),
        serde_json::json!(off_axis.len()),
    );

    let mut limits_json = JsonMap::new();
    for (k, v) in limits {
        limits_json.insert(k, serde_json::json!(v));
    }
    let mut rec = JsonMap::new();
    rec.insert(
        "status".to_string(),
        Value::String(if ok { "ok" } else { "incomplete" }.to_string()),
    );
    rec.insert("reason".to_string(), Value::String(reason.to_string()));
    rec.insert("diagnostics".to_string(), Value::Object(diag));
    rec.insert("payload".to_string(), serde_json::json!({"agreement": ok}));
    rec.insert("acceptance_budgets".to_string(), Value::Object(limits_json));
    rec.insert("ok".to_string(), Value::Bool(ok));
    rec.insert(
        "representation".to_string(),
        Value::String("exact_ordered_section_faces".to_string()),
    );
    rec.insert(
        "method".to_string(),
        Value::String("coaxial_faces_and_pappus_volume".to_string()),
    );
    model.reconstruction = rec.clone();
    Ok(rec)
}

// py: lathe_cam/material_regions.py::section_bounds @ a113eedd4640
pub fn section_bounds(model: &SectionModel) -> (f64, f64, f64, f64) {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut r_min = f64::INFINITY;
    let mut r_max = f64::NEG_INFINITY;
    for lp in &model.loops {
        let Some(edges) = lp.get("edges").and_then(Value::as_array) else {
            continue;
        };
        for e_val in edges {
            let Some(edge) = e_val.as_object() else {
                continue;
            };
            let pts = edge_points_zr(edge);
            for &(z, r) in &pts {
                z_min = z_min.min(z);
                z_max = z_max.max(z);
                r_min = r_min.min(r);
                r_max = r_max.max(r);
            }
            if edge.get("kind").and_then(Value::as_str) == Some("arc") {
                if let (Some(c_arr), Some(radius), Some(sweep)) = (
                    edge.get("center_zr_mm").and_then(Value::as_array),
                    val_f64(edge.get("radius_mm")),
                    val_f64(edge.get("sweep_rad")),
                ) {
                    let cz = val_f64(c_arr.first()).unwrap_or(0.0);
                    let cr = val_f64(c_arr.get(1)).unwrap_or(0.0);
                    let start = (pts[0].1 - cr).atan2(pts[0].0 - cz);
                    let lo = start.min(start + sweep);
                    let hi = start.max(start + sweep);
                    for k in -8..=8 {
                        let angle = (k as f64) * PI / 2.0;
                        if lo < angle && angle < hi {
                            let z = cz + radius * angle.cos();
                            let r = cr + radius * angle.sin();
                            z_min = z_min.min(z);
                            z_max = z_max.max(z);
                            r_min = r_min.min(r);
                            r_max = r_max.max(r);
                        }
                    }
                }
            }
        }
    }
    (z_min, z_max, r_min, r_max)
}

// py: lathe_cam/material_regions.py::section_in_stock @ 6f5e12c8e0fb
pub fn section_in_stock(
    model: &SectionModel,
    spec: Option<&JsonMap<String, Value>>,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
) -> Option<bool> {
    if !model
        .reconstruction
        .get("ok")
        .and_then(Value::as_bool)
        .unwrap_or(false)
        || !model.issues.is_empty()
        || model.loops.is_empty()
    {
        return None;
    }
    let spec = spec?;
    let kind = spec.get("kind").and_then(Value::as_str)?;
    let is_canon = origin == (0.0, 0.0, 0.0) && axis == (0.0, 0.0, 1.0);
    let box_bounds = if kind == "cylinder" && is_canon {
        (
            val_f64(spec.get("z_min_mm"))?,
            val_f64(spec.get("z_max_mm"))?,
            0.0,
            val_f64(spec.get("radius_mm"))?,
        )
    } else if kind == "axisymmetric_blank" {
        (
            val_f64(spec.get("z_min_mm"))?,
            val_f64(spec.get("z_max_mm"))?,
            val_f64(spec.get("inner_radius_mm"))?,
            val_f64(spec.get("outer_radius_mm"))?,
        )
    } else if kind == "brep" && is_canon {
        let regions = spec
            .get("regions")
            .and_then(Value::as_object)
            .or_else(|| spec.get("reference_regions").and_then(Value::as_object))?;
        let reg_loops: Vec<JsonMap<String, Value>> = regions
            .get("loops")
            .and_then(Value::as_array)?
            .iter()
            .filter_map(|v| v.as_object().cloned())
            .collect();
        let a_edges = from_section(&model.loops).ok()?;
        let b_edges = from_section(&reg_loops).ok()?;
        let outside = boolean("cut", &a_edges, &b_edges).ok()?;
        let area: f64 = outside.iter().map(|lp| signed_area(lp).abs()).sum();
        return if area <= 1e-6 { Some(true) } else { None };
    } else {
        return None;
    };
    let (z0, z1, r0, r1) = section_bounds(model);
    if box_bounds.0 <= z0 && z1 <= box_bounds.1 && box_bounds.2 <= r0 && r1 <= box_bounds.3 {
        Some(true)
    } else {
        None
    }
}

// py: lathe_cam/material_regions.py::classify_material_regions @ cd30578542fb
pub fn classify_material_regions(model: &SectionModel) -> Vec<JsonMap<String, Value>> {
    let mut out = Vec::new();
    for (li, lp) in model.loops.iter().enumerate() {
        let hole = lp.get("hole").cloned().unwrap_or(Value::Bool(false));
        let Some(edges) = lp.get("edges").and_then(Value::as_array) else {
            continue;
        };
        for (ei, e_val) in edges.iter().enumerate() {
            let Some(edge) = e_val.as_object() else {
                continue;
            };
            let pts = edge_points_zr(edge);
            if pts.is_empty() {
                continue;
            }
            let a = pts[0];
            let b = *pts.last().unwrap();
            let dz = b.0 - a.0;
            let mut side = if dz > 1e-8 {
                "id"
            } else if dz < -1e-8 {
                "od"
            } else {
                "radial_wall"
            };
            let max_r = pts.iter().map(|p| p.1.abs()).fold(0.0_f64, f64::max);
            if max_r < 1e-8 {
                side = "axis";
            }
            let z_min = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let z_max = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let mut rec = edge.clone();
            rec.insert(
                "edge_id".to_string(),
                Value::String(format!("section:{li}:{ei}")),
            );
            rec.insert("loop_id".to_string(), serde_json::json!(li));
            rec.insert("hole".to_string(), hole.clone());
            rec.insert("side".to_string(), Value::String(side.to_string()));
            rec.insert("z_min_mm".to_string(), serde_json::json!(z_min));
            rec.insert("z_max_mm".to_string(), serde_json::json!(z_max));
            out.push(rec);
        }
    }
    out
}

// py: lathe_cam/material_regions.py::canonical_section @ 56d68f5de05f
pub fn canonical_section(model: &mut SectionModel) -> ScResult<TopoDS_Compound> {
    let a = model.axis;
    let r = model.radial;
    let n = (
        a.1 * r.2 - a.2 * r.1,
        a.2 * r.0 - a.0 * r.2,
        a.0 * r.1 - a.1 * r.0,
    );
    let mut transform = gp_Trsf::new();
    transform
        .SetValues(
            a.0,
            a.1,
            a.2,
            -_dot(a, model.origin),
            r.0,
            r.1,
            r.2,
            -_dot(r, model.origin),
            n.0,
            n.1,
            n.2,
            -_dot(n, model.origin),
        )
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let builder = BRep_Builder::new();
    let mut compound = TopoDS_Compound::new();
    builder
        .MakeCompound(&mut compound)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    for face in model.faces() {
        let mut tr = BRepBuilderAPI_Transform::new(face, &transform, true)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let moved = tr
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        builder
            .Add(&mut compound, &moved)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    }
    Ok(compound)
}

// py: lathe_cam/material_regions.py::revolve_section @ e83f5f1dee65
pub fn revolve_section(
    section: &TopoDS_Shape,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<TopoDS_Compound> {
    let a = _unit(axis)?;
    let r = _unit(radial)?;
    let n = (
        a.1 * r.2 - a.2 * r.1,
        a.2 * r.0 - a.0 * r.2,
        a.0 * r.1 - a.1 * r.0,
    );
    let mut transform = gp_Trsf::new();
    transform
        .SetValues(
            a.0, r.0, n.0, origin.0, a.1, r.1, n.1, origin.1, a.2, r.2, n.2, origin.2,
        )
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let builder = BRep_Builder::new();
    let mut compound = TopoDS_Compound::new();
    builder
        .MakeCompound(&mut compound)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let rev_axis = gp_Ax1::new(
        &gp_Pnt::new(0.0, 0.0, 0.0),
        &gp_Dir::new(1.0, 0.0, 0.0).map_err(|e| ScError::custom("OccError", e.to_string()))?,
    );
    let mut faces = TopExp_Explorer::new(section, TopAbs_FACE)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    while faces.More() {
        let cur = faces
            .Current()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut rev = BRepPrimAPI_MakeRevol::new(&face, &rev_axis, 2.0 * PI, true)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        rev.Build()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if !rev.IsDone() {
            return Err(ScError::ValueError(
                "executed section revolution failed".to_string(),
            ));
        }
        let rev_shape = rev
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut tr = BRepBuilderAPI_Transform::new(&rev_shape, &transform, true)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let placed = tr
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        builder
            .Add(&mut compound, &placed)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        faces.Next();
    }
    Ok(compound)
}
