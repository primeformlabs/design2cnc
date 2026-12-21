//! Turned targets that are built in 2D: the meridian (Z, R) section of a solid of revolution.

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};

use d2cnc_classifier::mesh2d::{part_mesh, PartMesh, SCALE};
use d2cnc_classifier::models::{FaceFeature, OpaqueShape, StepGeometry};
use d2cnc_clipper::{PyclipperOffset, ET_CLOSEDPOLYGON, JT_ROUND};
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Copy;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::{GeomAbs_CurveType, GeomAbs_SurfaceType};
use sc_occ::TopAbs::TopAbs_EDGE;
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Edge};
use sc_py::{
    py_json_dumps, py_round, py_round0, py_sha256_hex, py_sorted_by_key, JsonMap, PyFloat, ScError,
    ScResult, Value,
};

use crate::material_regions::{
    extract_section_loops, section_from_pieces, section_volume, validate_region_reconstruction,
    SectionModel,
};
use crate::meridian_section::{_faces, classify_faces, Piece, _Frame};
use crate::section_boolean::{_crossings, _link, boolean, from_section, polygon, unify, Edge};

pub const CANONICAL_ORIGIN: (f64, f64, f64) = (0.0, 0.0, 0.0);
pub const CANONICAL_AXIS: (f64, f64, f64) = (0.0, 0.0, 1.0);
// The point angle of the drill that ends an axial bore in a cross hole (#205, d2o#1109).
pub const BORE_END_POINT_DEG: f64 = 118.0;

#[derive(Debug, Default, Clone)]
pub struct SectionTargetStats {
    pub built_2d: BTreeMap<String, usize>,
    pub fallback_3d: BTreeMap<String, usize>,
    pub materialized: BTreeMap<String, usize>,
}

pub fn stats() -> &'static Mutex<SectionTargetStats> {
    static STATS: OnceLock<Mutex<SectionTargetStats>> = OnceLock::new();
    STATS.get_or_init(|| Mutex::new(SectionTargetStats::default()))
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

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

fn edge_face_ids(edge: &JsonMap<String, Value>) -> Vec<i64> {
    edge.get("face_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_i64)
        .collect()
}

fn edge_length_rec(e: &JsonMap<String, Value>) -> f64 {
    if e.get("kind").and_then(Value::as_str) == Some("arc") {
        let r = val_f64(e.get("radius_mm")).unwrap_or(0.0);
        let sw = val_f64(e.get("sweep_rad")).unwrap_or(0.0);
        return r * sw.abs();
    }
    let pts = edge_points_zr(e);
    pts.windows(2).map(|w| dist2(w[0], w[1])).sum()
}

fn pt_key(p: (f64, f64)) -> (u64, u64) {
    let norm = |v: f64| {
        if v == 0.0 {
            0.0_f64.to_bits()
        } else {
            v.to_bits()
        }
    };
    (norm(p.0), norm(p.1))
}

// py: lathe_cam/section_target.py::_fallback @ a3fb8d321e5e
pub fn _fallback(kind: &str, reason: &str) {
    if let Ok(mut guard) = stats().lock() {
        *guard
            .fallback_3d
            .entry(format!("{kind}:{reason}"))
            .or_insert(0) += 1;
    }
}

// py: lathe_cam/section_target.py::_canonical @ 503abbdba077
pub fn _canonical(origin: (f64, f64, f64), axis: (f64, f64, f64)) -> bool {
    (origin.0 - CANONICAL_ORIGIN.0).abs() <= 1e-12
        && (origin.1 - CANONICAL_ORIGIN.1).abs() <= 1e-12
        && (origin.2 - CANONICAL_ORIGIN.2).abs() <= 1e-12
        && (axis.0 - CANONICAL_AXIS.0).abs() <= 1e-12
        && (axis.1 - CANONICAL_AXIS.1).abs() <= 1e-12
        && (axis.2 - CANONICAL_AXIS.2).abs() <= 1e-12
}

// py: lathe_cam/section_target.py::_pieces @ a27e3716e848
pub fn _pieces(loops: &[Vec<Edge>]) -> Vec<Vec<Piece>> {
    let mut out = Vec::with_capacity(loops.len());
    for lp in loops {
        let mut chain = Vec::with_capacity(lp.len());
        for e in lp {
            let mut fids = e.face_ids.clone();
            fids.sort();
            if e.kind == "line" {
                chain.push(Piece::line(e.a, e.b, fids, e.axis));
            } else {
                chain.push(Piece {
                    kind: "arc".to_string(),
                    a: e.a,
                    b: e.b,
                    face_ids: fids,
                    center: e.c,
                    radius: e.radius,
                    sweep: e.sweep,
                    points: None,
                    bound: None,
                    curve: None,
                    exact_ends: true,
                    axis: false,
                });
            }
        }
        out.push(chain);
    }
    out
}

pub type MaterializeFn = Arc<dyn Fn() -> ScResult<StepGeometry> + Send + Sync>;

pub struct SectionTarget {
    pub is_revolution: bool,
    pub body_count: i64,
    pub kind: String,
    pub provenance: JsonMap<String, Value>,
    _materialize: MaterializeFn,
    _geometry: Mutex<Option<Arc<StepGeometry>>>,
    pub edge_loops: Vec<Vec<Edge>>,
    pub source_sha256: String,
    pub volume_mm3: f64,
    _model: SectionModel,
}

impl SectionTarget {
    // py: lathe_cam/section_target.py::SectionTarget.__init__ @ 5866b5e6f1a4
    pub fn new(
        loops: &[Vec<Edge>],
        kind: impl Into<String>,
        materialize: MaterializeFn,
        provenance: Option<JsonMap<String, Value>>,
    ) -> ScResult<Self> {
        let kind = kind.into();
        let edge_loops: Vec<Vec<Edge>> = loops.to_vec();
        let mut serialized_loops: Vec<Value> = Vec::with_capacity(edge_loops.len());
        for lp in &edge_loops {
            let mut s_lp: Vec<Value> = Vec::with_capacity(lp.len());
            for e in lp {
                let ab = serde_json::json!([
                    py_round(e.a.0, 9),
                    py_round(e.a.1, 9),
                    py_round(e.b.0, 9),
                    py_round(e.b.1, 9),
                ]);
                let extra = if e.kind == "line" {
                    Value::Null
                } else {
                    let c = e.c.unwrap_or((0.0, 0.0));
                    serde_json::json!([
                        py_round(c.0, 9),
                        py_round(c.1, 9),
                        py_round(e.radius.unwrap_or(0.0), 9),
                        py_round(e.sweep.unwrap_or(0.0), 9),
                    ])
                };
                s_lp.push(serde_json::json!([e.kind, ab, extra]));
            }
            serialized_loops.push(Value::Array(s_lp));
        }
        let text = py_json_dumps(
            &Value::Array(serialized_loops),
            false,
            Some((",", ":")),
            false,
        );
        let source_sha256 = py_sha256_hex(format!("section-target/v1:{kind}:{text}").as_bytes());
        let mut model = section_from_pieces(
            &source_sha256,
            CANONICAL_ORIGIN,
            CANONICAL_AXIS,
            (0.0, 1.0, 0.0),
            &_pieces(&edge_loops),
            None,
        );
        if !model.issues.is_empty() || model.loops.is_empty() {
            return Err(ScError::custom(
                "Unsupported",
                "The 2D target section is not a set of closed loops.".to_string(),
            ));
        }
        let volume_mm3 = section_volume(&model);
        let mut rec = JsonMap::new();
        rec.insert("ok".to_string(), Value::Bool(true));
        rec.insert("status".to_string(), Value::String("ok".to_string()));
        rec.insert(
            "reason".to_string(),
            Value::String("section_target_revolution".to_string()),
        );
        rec.insert(
            "method".to_string(),
            Value::String("section_target_by_construction".to_string()),
        );
        rec.insert(
            "representation".to_string(),
            Value::String("exact_ordered_section_faces".to_string()),
        );
        rec.insert(
            "diagnostics".to_string(),
            serde_json::json!({"section_volume_mm3": volume_mm3}),
        );
        rec.insert(
            "payload".to_string(),
            serde_json::json!({"agreement": true}),
        );
        model.reconstruction = rec;

        if let Ok(mut guard) = stats().lock() {
            *guard.built_2d.entry(kind.clone()).or_insert(0) += 1;
        }

        Ok(Self {
            is_revolution: true,
            body_count: 1,
            kind,
            provenance: provenance.unwrap_or_default(),
            _materialize: materialize,
            _geometry: Mutex::new(None),
            edge_loops,
            source_sha256,
            volume_mm3,
            _model: model,
        })
    }

    // py: lathe_cam/section_target.py::SectionTarget.section_target @ 3db033ab76be
    pub fn section_target(&self) -> &Self {
        self
    }

    // py: lathe_cam/section_target.py::SectionTarget.section_model @ 5b61a3f9f4be
    pub fn section_model(
        &self,
        origin: (f64, f64, f64),
        axis: (f64, f64, f64),
        radial: (f64, f64, f64),
    ) -> ScResult<SectionModel> {
        if !_canonical(origin, axis) {
            return Err(ScError::ValueError(
                "A 2D target has its section on the canonical spindle axis only.".to_string(),
            ));
        }
        let mut model = self._model.clone();
        model.radial = radial;
        Ok(model)
    }

    // py: lathe_cam/section_target.py::SectionTarget.materialized @ 17f3e532ec19
    pub fn materialized(&self) -> bool {
        self._geometry.lock().is_ok_and(|g| g.is_some())
    }

    // py: lathe_cam/section_target.py::SectionTarget.geometry @ 7ac4c928368d
    pub fn geometry(&self) -> ScResult<Arc<StepGeometry>> {
        if let Ok(guard) = self._geometry.lock() {
            if let Some(ref g) = *guard {
                return Ok(Arc::clone(g));
            }
        }
        if let Ok(mut guard) = stats().lock() {
            *guard.materialized.entry(self.kind.clone()).or_insert(0) += 1;
        }
        let geom = (self._materialize)()?;
        if geom.body_count != 1 {
            return Err(ScError::ValueError(format!(
                "The 3D {} target is not one solid.",
                self.kind
            )));
        }
        let arc = Arc::new(geom);
        if let Ok(mut guard) = self._geometry.lock() {
            *guard = Some(Arc::clone(&arc));
        }
        Ok(arc)
    }

    // py: lathe_cam/section_target.py::SectionTarget.__getattr__ @ 83e70c3a7a83
    pub fn getattr_geometry(&self, name: &str) -> ScResult<Arc<StepGeometry>> {
        if name.starts_with('_') {
            return Err(ScError::AttributeError(name.to_string()));
        }
        self.geometry()
    }
}

pub fn attach_section_target(target: Arc<SectionTarget>) -> StepGeometry {
    let mut geom = StepGeometry::new(PathBuf::new(), String::new());
    geom.source_sha256 = Some(target.source_sha256.clone());
    geom.body_count = 1;
    geom.volume = Some(target.volume_mm3);
    geom.cache_set("section_target", target);
    geom
}

// py: lathe_cam/section_target.py::geometry_3d @ f7f73e80de3e
pub fn geometry_3d(geometry: &StepGeometry) -> ScResult<Arc<StepGeometry>> {
    if let Some(target) = geometry.cache_get::<SectionTarget>("section_target") {
        return target.geometry();
    }
    Ok(Arc::new(geometry.clone()))
}

struct CachedSolidVolume {
    shape: Option<OpaqueShape>,
    volume: f64,
}

// py: lathe_cam/section_target.py::solid_volume @ bee35b91e932
pub fn solid_volume(geometry: &StepGeometry) -> ScResult<f64> {
    if let Some(target) = geometry.cache_get::<SectionTarget>("section_target") {
        return Ok(target.volume_mm3);
    }
    if let Some(v) = geometry.volume {
        if v.is_finite() && v > 0.0 {
            return Ok(v.abs());
        }
    }
    if let Some(cached) = geometry.cache_get::<CachedSolidVolume>("_solid_volume") {
        if geometry.shape_ptr_eq(cached.shape.as_ref()) {
            return Ok(cached.volume);
        }
    }
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut props = GProp_GProps::new();
    brepgprop::VolumeProperties(shape, &mut props)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let vol = props.Mass().abs();
    geometry.cache_set(
        "_solid_volume",
        Arc::new(CachedSolidVolume {
            shape: geometry.shape.clone(),
            volume: vol,
        }),
    );
    Ok(vol)
}

/// Fast 2D axial-handoff fill when `geometry` is already a `SectionTarget` (pure 2D meridian loops).
/// Returns `None` if `geometry` is not a `SectionTarget` or if the 2D boolean cannot close cleanly
/// (callers then fall back to 3D `_fill_axial_handoffs_3d`).
pub fn try_fill_axial_handoffs_2d(
    geometry: &StepGeometry,
    rows: &[JsonMap<String, Value>],
) -> Option<StepGeometry> {
    let target = geometry.cache_get::<SectionTarget>("section_target")?;
    let mut loops = target.edge_loops.clone();

    let snap_vertex = |loops: &[Vec<Edge>], target_pt: (f64, f64), tol: f64| -> (f64, f64) {
        let mut best: Option<(f64, (f64, f64))> = None;
        for lp in loops {
            for e in lp {
                for pt in [e.a, e.b] {
                    let d = dist2(pt, target_pt);
                    if d <= tol && best.is_none_or(|(bd, _)| d < bd) {
                        best = Some((d, pt));
                    }
                }
            }
        }
        best.map_or(target_pt, |(_, p)| p)
    };

    for row in rows {
        let values = row.get("handoff_values").and_then(|v| v.as_object())?;
        let z0 = val_f64(values.get("z_from_mm"))?;
        let z1 = val_f64(values.get("z_to_mm"))?;
        if z1 <= z0 + 1e-9 {
            return None;
        }
        let small = val_f64(values.get("small_diameter_mm"))? / 2.0;
        let large = val_f64(values.get("large_diameter_mm"))? / 2.0;
        if large <= small + 1e-9 {
            return None;
        }
        let end = values.get("end").and_then(|v| v.as_str()).unwrap_or("front");
        let kind = row.get("kind").and_then(|v| v.as_str()).unwrap_or("");

        // Snap corners to existing loop vertices within 1e-4 mm so 6-decimal-rounded handoff
        // dimensions match the exact B-Rep/section coordinates without leaving microscopic steps.
        let plug_pts: Vec<(f64, f64)> = if kind == "bore_boss_recess" {
            let p_z0 = snap_vertex(&loops, (z0, large), 1e-4);
            let p_z1 = snap_vertex(&loops, (z1, large), 1e-4);
            let z_lo = p_z0.0;
            let z_hi = p_z1.0;
            let r_hi = p_z0.1.max(p_z1.1);
            vec![(z_lo, 0.0), (z_hi, 0.0), (z_hi, r_hi), (z_lo, r_hi)]
        } else if kind == "entry_cone" {
            if end == "back" {
                let p_wide = snap_vertex(&loops, (z0, large), 1e-4);
                let p_narrow = snap_vertex(&loops, (z1, small), 1e-4);
                vec![(p_wide.0, p_narrow.1), p_narrow, p_wide]
            } else {
                let p_narrow = snap_vertex(&loops, (z0, small), 1e-4);
                let p_wide = snap_vertex(&loops, (z1, large), 1e-4);
                vec![p_narrow, (p_wide.0, p_narrow.1), p_wide]
            }
        } else {
            let p_lo = snap_vertex(&loops, (z0, small), 1e-4);
            let p_hi = snap_vertex(&loops, (z1, large), 1e-4);
            let z_lo = p_lo.0;
            let z_hi = p_hi.0;
            let r_lo = p_lo.1;
            let r_hi = p_hi.1;
            vec![(z_lo, r_lo), (z_hi, r_lo), (z_hi, r_hi), (z_lo, r_hi)]
        };

        let plug = polygon(&plug_pts, &[]);
        let fused = boolean("fuse", &loops, &plug).ok()?;
        let next = _result(fused, true);
        if next.is_empty() {
            return None;
        }
        loops = next;
    }

    let mut prov = target.provenance.clone();
    prov.insert(
        "axial_handoffs".to_string(),
        Value::Array(
            rows.iter()
                .filter_map(|r| r.get("feature_id").cloned())
                .collect(),
        ),
    );
    let geom_clone = geometry.clone();
    let rows_clone = rows.to_vec();
    let loops_clone = loops.clone();
    let sha_hint = target.source_sha256.clone();
    let mat: MaterializeFn = Arc::new(move || {
        #[cfg(feature = "full-3d-sim")]
        {
            use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
            use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
            use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
            use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};

            let pieces = _pieces(&loops_clone);
            let mut model = section_from_pieces(
                &sha_hint,
                CANONICAL_ORIGIN,
                CANONICAL_AXIS,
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
                                if let Ok(bytes) = writer.write_to_bytes("turning-target.step") {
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
        crate::v1_engine::part_01::_fill_axial_handoffs_3d(&geom_clone, &rows_clone)
    });
    let st = SectionTarget::new(&loops, "turning_target", mat, Some(prov)).ok()?;
    Some(attach_section_target(Arc::new(st)))
}

/// Flip a proven 2D `SectionTarget` across `z' = z_sum - z` (Setup 1 <-> Setup 2 end-for-end
/// canonical flip). Returns `None` if `source` is not a `SectionTarget` or flipped loops fail
/// validation/volume parity.
pub fn try_flip_section_target(source: &StepGeometry, z_sum: f64) -> Option<StepGeometry> {
    let target = source.cache_get::<SectionTarget>("section_target")?;
    let flipped_loops: Vec<Vec<Edge>> = target
        .edge_loops
        .iter()
        .map(|lp| {
            lp.iter()
                .rev()
                .map(|e| Edge {
                    kind: e.kind.clone(),
                    a: (z_sum - e.b.0, e.b.1),
                    b: (z_sum - e.a.0, e.a.1),
                    c: e.c.map(|(cz, cr)| (z_sum - cz, cr)),
                    radius: e.radius,
                    sweep: e.sweep,
                    face_ids: e.face_ids.clone(),
                    axis: e.axis,
                })
                .collect()
        })
        .collect();
    let mut prov = target.provenance.clone();
    prov.insert("flipped_from_setup1".to_string(), Value::Bool(true));
    let loops_clone = flipped_loops.clone();
    let sha_hint = target.source_sha256.clone();
    let mat: MaterializeFn = Arc::new(move || {
        #[cfg(feature = "full-3d-sim")]
        {
            use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
            use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
            use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
            use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};

            let pieces = _pieces(&loops_clone);
            let mut model = section_from_pieces(
                &sha_hint,
                CANONICAL_ORIGIN,
                CANONICAL_AXIS,
                (0.0, 1.0, 0.0),
                &pieces,
                None,
            );
            if model.issues.is_empty() && model.faces().len() == 1 {
                let dir_z =
                    gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
                let ax1 = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir_z);
                let mut rev = BRepPrimAPI_MakeRevol::new(
                    &model.faces()[0],
                    &ax1,
                    2.0 * std::f64::consts::PI,
                    true,
                )
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                let rev_shape = rev
                    .Shape()
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                let mut writer = STEPControl_Writer::new();
                writer
                    .Transfer(&rev_shape, STEPControl_AsIs)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                let bytes = writer
                    .write_to_bytes("turning-target.step")
                    .map_err(|_| ScError::ValueError("turning target export failed".to_string()))?;
                return load_step_geometry_from_bytes(&bytes, "turning-target.step", None)
                    .map_err(|e| ScError::RuntimeError(e.to_string()));
            }
        }
        Err(ScError::ValueError(
            "flipped section target 3D materialization failed".to_string(),
        ))
    });
    let st = SectionTarget::new(&flipped_loops, "turning_target", mat, Some(prov)).ok()?;
    let vol_tol = (target.volume_mm3 * 1e-5).max(1e-3);
    if (st.volume_mm3 - target.volume_mm3).abs() > vol_tol {
        return None;
    }
    Some(attach_section_target(Arc::new(st)))
}

// py: lathe_cam/section_target.py::base_section @ 5a976fd2faad
pub fn base_section(geometry: &StepGeometry) -> ScResult<Vec<Vec<Edge>>> {
    if let Some(target) = geometry.cache_get::<SectionTarget>("section_target") {
        return Ok(target.edge_loops.clone());
    }
    let mut model = extract_section_loops(
        geometry,
        CANONICAL_ORIGIN,
        CANONICAL_AXIS,
        Some((0.0, 1.0, 0.0)),
        None,
    )?;
    validate_region_reconstruction(&mut model, geometry)?;
    if !model.issues.is_empty()
        || !model
            .reconstruction
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
    {
        return Err(ScError::custom(
            "Unsupported",
            "The base part is not the verified revolution of its section.".to_string(),
        ));
    }
    from_section(&model.loops)
}

// py: lathe_cam/section_target.py::_result @ 39cbc11094d8
pub fn _result(loops: Vec<Vec<Edge>>, merge: bool) -> Vec<Vec<Edge>> {
    loops
        .into_iter()
        .map(|lp| if merge { unify(&lp) } else { lp })
        .filter(|lp| !lp.is_empty())
        .collect()
}

// --- tailstock targets (tailstock_v1) -------------------------------------------------------

// py: lathe_cam/section_target.py::_front_wall @ 887b53d8d3c8
pub fn _front_wall(loops: &[Vec<Edge>], face_z: f64) -> Option<(usize, usize, Edge)> {
    for (li, lp) in loops.iter().enumerate() {
        for (i, e) in lp.iter().enumerate() {
            if e.axis && dist2(e.b, (face_z, 0.0)) <= 1e-9 {
                let wall = &lp[(i + 1) % lp.len()];
                if wall.kind == "line"
                    && (wall.a.0 - face_z).abs() <= 1e-9
                    && (wall.b.0 - face_z).abs() <= 1e-9
                {
                    return Some((li, i, wall.clone()));
                }
            }
        }
    }
    None
}

// py: lathe_cam/section_target.py::_edge_meets_box @ b37db3c45616
pub fn _edge_meets_box(e: &Edge, bbox: (f64, f64, f64, f64)) -> bool {
    let (z0, z1, r0, r1) = bbox;
    let (lo_z, hi_z, lo_r, hi_r) = e.r#box();
    if hi_z <= z0 || lo_z >= z1 || hi_r <= r0 || lo_r >= r1 {
        return false;
    }
    let mut cuts = vec![0.0_f64, 1.0_f64];
    let mk_line = |a: (f64, f64), b: (f64, f64)| Edge {
        kind: "line".to_string(),
        a,
        b,
        c: None,
        radius: None,
        sweep: None,
        face_ids: Vec::new(),
        axis: false,
    };
    let sides = [
        mk_line((z0, r0), (z1, r0)),
        mk_line((z1, r0), (z1, r1)),
        mk_line((z1, r1), (z0, r1)),
        mk_line((z0, r1), (z0, r0)),
    ];
    for side in &sides {
        for p in _crossings(e, side) {
            let u = e.param(p);
            if 0.0 < u && u < 1.0 && side.distance(p) <= 1e-9 {
                cuts.push(u);
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    for w in cuts.windows(2) {
        let m = e.point((w[0] + w[1]) / 2.0);
        if z0 < m.0 && m.0 < z1 && r0 < m.1 && m.1 < r1 {
            return true;
        }
    }
    false
}

// py: lathe_cam/section_target.py::centre_hole_loops @ d17cef86e0e3
pub fn centre_hole_loops(
    loops: &[Vec<Edge>],
    drill_points: &[(f64, f64)],
    face_z: f64,
) -> ScResult<Vec<Vec<Edge>>> {
    let Some((loop_idx, index, wall)) = _front_wall(loops, face_z) else {
        return Err(ScError::custom(
            "Unsupported",
            "The free end has no wall that starts on the axis.".to_string(),
        ));
    };
    let wall_idx = (index + 1) % loops[loop_idx].len();
    let tip = drill_points
        .iter()
        .map(|p| p.0)
        .fold(f64::INFINITY, f64::min);
    let mut rim = _drill_radius_at(drill_points, face_z);
    for &(z, r) in drill_points {
        if z <= face_z {
            rim = rim.max(r);
        }
    }
    if wall.b.1 <= rim + 1e-6 {
        return Err(ScError::custom(
            "Unsupported",
            "The free end wall is smaller than the centre hole.".to_string(),
        ));
    }
    let bbox = (tip - 1e-6, face_z, -1.0, rim + 1e-6);
    for (li, other) in loops.iter().enumerate() {
        for (ei, e) in other.iter().enumerate() {
            if li == loop_idx && (ei == wall_idx || ei == index) {
                continue;
            }
            if _edge_meets_box(e, bbox) {
                return Err(ScError::custom(
                    "Unsupported",
                    "A section edge enters the centre hole region.".to_string(),
                ));
            }
        }
    }
    if loops[loop_idx][index].a.0 >= tip - 1e-6 {
        return Err(ScError::custom(
            "Unsupported",
            "The axis edge is shorter than the centre hole.".to_string(),
        ));
    }
    let drill_poly = polygon(drill_points, &[]);
    Ok(_result(boolean("cut", loops, &drill_poly)?, true))
}

// py: lathe_cam/section_target.py::_drill_radius_at @ 85f48e3f5c3f
pub fn _drill_radius_at(points: &[(f64, f64)], z: f64) -> f64 {
    let mut best = -1.0_f64;
    let n = points.len();
    for i in 0..n {
        let a = points[i];
        let b = points[(i + 1) % n];
        if a.0.min(b.0) - 1e-12 <= z && z <= a.0.max(b.0) + 1e-12 && (b.0 - a.0).abs() > 1e-12 {
            best = best.max(a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0));
        }
    }
    best
}

// py: lathe_cam/section_target.py::extra_stock_loops @ 1adbdc890d78
pub fn extra_stock_loops(
    loops: &[Vec<Edge>],
    face_z: f64,
    radius: f64,
    length: f64,
) -> ScResult<Vec<Vec<Edge>>> {
    let Some((_, _, wall)) = _front_wall(loops, face_z) else {
        return Err(ScError::custom(
            "Unsupported",
            "The free end has no wall that starts on the axis.".to_string(),
        ));
    };
    if wall.b.1 <= radius + 1e-6 {
        return Err(ScError::custom(
            "Unsupported",
            "The free end wall is smaller than the extra stock.".to_string(),
        ));
    }
    let cylinder = polygon(
        &[
            (face_z - 1e-3, 0.0),
            (face_z + length, 0.0),
            (face_z + length, radius),
            (face_z - 1e-3, radius),
        ],
        &[],
    );
    Ok(_result(boolean("fuse", loops, &cylinder)?, true))
}

// --- knurl blank ------------------------------------------------------------------------------

// py: lathe_cam/section_target.py::knurl_band_proof @ 7d1fc1c3f8e6
pub fn knurl_band_proof(
    geometry: &StepGeometry,
    knurls: &[JsonMap<String, Value>],
    tol: f64,
) -> ScResult<Vec<(f64, f64, f64, f64)>> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut bands: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(knurls.len());
    for k in knurls {
        let z0 = val_f64(k.get("z0_mm")).unwrap_or(0.0);
        let z1 = val_f64(k.get("z1_mm")).unwrap_or(0.0);
        let root = val_f64(k.get("root_diameter_mm")).unwrap_or(0.0) / 2.0;
        let tip = val_f64(k.get("tip_diameter_mm")).unwrap_or(0.0) / 2.0 + 1.0;
        bands.push((z0, z1, root, tip));
    }

    let point_in = |p: (f64, f64, f64), band: (f64, f64, f64, f64)| -> bool {
        let (z0, z1, r0, r1) = band;
        let r = sc_py::py_hypot(p.0, p.1);
        z0 - tol <= p.2 && p.2 <= z1 + tol && r0 - tol <= r && r <= r1 + tol
    };

    let segment_in = |a: (f64, f64, f64), b: (f64, f64, f64), band: (f64, f64, f64, f64)| -> bool {
        if !(point_in(a, band) && point_in(b, band)) {
            return false;
        }
        let d = (b.0 - a.0, b.1 - a.1);
        let n = d.0 * d.0 + d.1 * d.1;
        let t = if n == 0.0 {
            0.0
        } else {
            (-(a.0 * d.0 + a.1 * d.1) / n).clamp(0.0, 1.0)
        };
        sc_py::py_hypot(a.0 + d.0 * t, a.1 + d.1 * t) >= band.2 - tol
    };

    let edge_ok = |edge: &TopoDS_Edge| -> ScResult<(bool, bool)> {
        let curve =
            BRepAdaptor_Curve::new(edge).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let kind = curve.GetType();
        let p0 = curve
            .Value(curve.FirstParameter())
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let p1 = curve
            .Value(curve.LastParameter())
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let a = (p0.X(), p0.Y(), p0.Z());
        let b = (p1.X(), p1.Y(), p1.Z());
        if kind == GeomAbs_CurveType::GeomAbs_Line {
            return Ok((bands.iter().any(|&band| segment_in(a, b, band)), false));
        }
        if kind == GeomAbs_CurveType::GeomAbs_Circle {
            let circle = curve
                .Circle()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let centre = circle.Location();
            let normal = circle.Axis().Direction();
            let coaxial = sc_py::py_hypot(centre.X(), centre.Y()) <= 1e-7
                && (normal.Z().abs() - 1.0).abs() <= 1e-9;
            if !coaxial {
                return Ok((false, false));
            }
            let full = (curve.LastParameter() - curve.FirstParameter() - 2.0 * PI).abs() <= 1e-9;
            if full {
                return Ok((true, true));
            }
            let r = circle.Radius();
            let z = centre.Z();
            let in_any = bands.iter().any(|&band| {
                band.0 - tol <= z && z <= band.1 + tol && band.2 - tol <= r && r <= band.3 + tol
            });
            return Ok((in_any, false));
        }
        Ok((false, false))
    };

    let faces = _faces(shape)?;
    let classes = classify_faces(
        shape,
        &_Frame::__init__(CANONICAL_ORIGIN, CANONICAL_AXIS, (0.0, 1.0, 0.0)),
    )?;
    for (face, cls) in faces.iter().zip(classes.iter()) {
        let mut edges: Vec<TopoDS_Edge> = Vec::new();
        let mut explorer = TopExp_Explorer::new(face, TopAbs_EDGE)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        while explorer.More() {
            let cur = explorer
                .Current()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            edges.push(topods::Edge(&cur).map_err(|e| ScError::custom("OccError", e.to_string()))?);
            explorer.Next();
        }
        if cls.coaxial {
            let mut filtered = Vec::new();
            for e in edges {
                let closed = BRep_Tool::IsClosed(&e, face).unwrap_or(false);
                let degen = BRep_Tool::Degenerated(&e).unwrap_or(false);
                if !closed && !degen {
                    filtered.push(e);
                }
            }
            edges = filtered;
        }
        let mut checks = Vec::with_capacity(edges.len());
        for e in &edges {
            checks.push(edge_ok(e)?);
        }
        if cls.coaxial {
            if checks.iter().all(|&(ok, _)| ok) {
                continue;
            }
            return Err(ScError::custom(
                "Unsupported",
                format!(
                    "Face {} of revolution has an edge outside the knurl bands.",
                    cls.index
                ),
            ));
        }
        let surface = BRepAdaptor_Surface::new(face)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if surface.GetType() != GeomAbs_SurfaceType::GeomAbs_Plane {
            return Err(ScError::custom(
                "Unsupported",
                format!(
                    "Face {} is neither of revolution nor a knurl flank.",
                    cls.index
                ),
            ));
        }
        let pln = surface
            .Plane()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let normal = pln.Axis().Direction();
        if normal.Z().abs() > 1e-7 {
            return Err(ScError::custom(
                "Unsupported",
                format!(
                    "Face {} is neither of revolution nor a knurl flank.",
                    cls.index
                ),
            ));
        }
        if checks.is_empty() || !checks.iter().all(|&(ok, full)| ok && !full) {
            return Err(ScError::custom(
                "Unsupported",
                format!("Face {} is not inside a knurl band.", cls.index),
            ));
        }
        let mut points: Vec<(f64, f64, f64)> = Vec::new();
        for e in &edges {
            let curve = BRepAdaptor_Curve::new(e)
                .map_err(|err| ScError::custom("OccError", err.to_string()))?;
            for t in [curve.FirstParameter(), curve.LastParameter()] {
                let p = curve
                    .Value(t)
                    .map_err(|err| ScError::custom("OccError", err.to_string()))?;
                points.push((p.X(), p.Y(), p.Z()));
            }
        }
        let along = (-normal.Y(), normal.X());
        let s: Vec<f64> = points
            .iter()
            .map(|p| p.0 * along.0 + p.1 * along.1)
            .collect();
        let mut min_i = 0;
        let mut max_i = 0;
        for i in 1..s.len() {
            if s[i] < s[min_i] {
                min_i = i;
            }
            if s[i] > s[max_i] {
                max_i = i;
            }
        }
        let lo = points[min_i];
        let hi = points[max_i];
        let d = (hi.0 - lo.0, hi.1 - lo.1);
        let n = d.0 * d.0 + d.1 * d.1;
        let t = if n == 0.0 {
            0.0
        } else {
            (-(lo.0 * d.0 + lo.1 * d.1) / n).clamp(0.0, 1.0)
        };
        let rmin = sc_py::py_hypot(lo.0 + d.0 * t, lo.1 + d.1 * t);
        let rmax = points
            .iter()
            .map(|p| sc_py::py_hypot(p.0, p.1))
            .fold(f64::NEG_INFINITY, f64::max);
        let zmin = points.iter().map(|p| p.2).fold(f64::INFINITY, f64::min);
        let zmax = points.iter().map(|p| p.2).fold(f64::NEG_INFINITY, f64::max);
        let inside = bands.iter().any(|&(z0, z1, r0, r1)| {
            z0 - tol <= zmin && zmax <= z1 + tol && r0 - tol <= rmin && rmax <= r1 + tol
        });
        if !inside {
            return Err(ScError::custom(
                "Unsupported",
                format!("Face {} is not inside a knurl band.", cls.index),
            ));
        }
    }
    Ok(bands)
}

// py: lathe_cam/section_target.py::knurl_blank_loops @ bdf88fc487f6
pub fn knurl_blank_loops(
    loops: &[Vec<Edge>],
    knurls: &[JsonMap<String, Value>],
) -> ScResult<Vec<Vec<Edge>>> {
    let mut cur: Vec<Vec<Edge>> = loops.to_vec();
    for k in knurls {
        let z0 = val_f64(k.get("z0_mm")).unwrap_or(0.0);
        let z1 = val_f64(k.get("z1_mm")).unwrap_or(0.0);
        let root = val_f64(k.get("root_diameter_mm")).unwrap_or(0.0) / 2.0;
        let tip = val_f64(k.get("tip_diameter_mm")).unwrap_or(0.0) / 2.0;
        let blank = val_f64(k.get("blank_diameter_mm")).unwrap_or(0.0) / 2.0;
        let annulus = polygon(
            &[(z0, root), (z1, root), (z1, tip + 1.0), (z0, tip + 1.0)],
            &[],
        );
        let ring = polygon(&[(z0, root), (z1, root), (z1, blank), (z0, blank)], &[]);
        cur = boolean("cut", &cur, &annulus)?;
        let bz0 = val_f64(k.get("blank_z0_mm")).unwrap_or(z0);
        let bz1 = val_f64(k.get("blank_z1_mm")).unwrap_or(z1);
        for (lo, hi) in [(bz0, z0), (z1, bz1)] {
            if hi - lo > 1e-9 {
                let cap = polygon(
                    &[(lo, blank), (hi, blank), (hi, tip + 1.0), (lo, tip + 1.0)],
                    &[],
                );
                cur = boolean("cut", &cur, &cap)?;
            }
        }
        cur = boolean("fuse", &cur, &ring)?;
    }
    Ok(_result(cur, true))
}

// py: lathe_cam/section_target.py::same_section @ 87ababafaed3
pub fn same_section(a: &[Vec<Edge>], b: &[Vec<Edge>], tol: f64) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let equal = |e: &Edge, f: &Edge| -> bool {
        if e.kind != f.kind || dist2(e.a, f.a) > tol || dist2(e.b, f.b) > tol {
            return false;
        }
        if e.kind == "line" {
            return true;
        }
        match (e.c, f.c, e.sweep, f.sweep) {
            (Some(ec), Some(fc), Some(es), Some(fs)) => {
                dist2(ec, fc) <= tol && (es - fs).abs() <= 1e-9
            }
            _ => false,
        }
    };
    let mut used = vec![false; b.len()];
    for lp in a {
        let mut matched_idx = None;
        for (bi, other) in b.iter().enumerate() {
            if used[bi] || other.len() != lp.len() {
                continue;
            }
            let len = other.len();
            for shift in 0..len {
                if (0..len).all(|i| equal(&lp[i], &other[(i + shift) % len])) {
                    matched_idx = Some(bi);
                    break;
                }
            }
            if matched_idx.is_some() {
                break;
            }
        }
        let Some(idx) = matched_idx else {
            return false;
        };
        used[idx] = true;
    }
    true
}

// --- turning target of a turn-mill part -----------------------------------------------------

// py: lathe_cam/section_target.py::_encloses_nothing @ 39cacbc65b84
pub fn _encloses_nothing(model: &SectionModel) -> bool {
    let regions: BTreeSet<i64> = model
        .loops
        .iter()
        .filter_map(|lp| lp.get("region_index").and_then(Value::as_i64))
        .collect();
    if regions.len() != 1
        || model
            .loops
            .iter()
            .any(|lp| lp.get("hole").and_then(Value::as_bool).unwrap_or(false))
    {
        return false;
    }
    let edges: Vec<&JsonMap<String, Value>> = model
        .loops
        .iter()
        .flat_map(|lp| {
            lp.get("edges")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
        })
        .filter_map(Value::as_object)
        .collect();
    let axis_indices: Vec<usize> = edges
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
    if axis_indices.len() > 1 {
        return false;
    }
    let mut ends: HashSet<(u64, u64)> = HashSet::new();
    for &ai in &axis_indices {
        let pts = edge_points_zr(edges[ai]);
        if let Some(&first) = pts.first() {
            ends.insert(pt_key(first));
        }
        if let Some(&last) = pts.last() {
            ends.insert(pt_key(last));
        }
    }
    for (i, e) in edges.iter().enumerate() {
        if axis_indices.contains(&i) {
            continue;
        }
        for p in edge_points_zr(e) {
            if p.1.abs() < 1e-7 && !ends.contains(&pt_key(p)) {
                return false;
            }
        }
    }
    true
}

struct CachedSectionMesh {
    shape: Option<OpaqueShape>,
    mesh: Option<Arc<PartMesh>>,
}

// py: lathe_cam/section_target.py::_side_effect_free_mesh @ b8daa65459d2
pub fn _side_effect_free_mesh(geometry: &StepGeometry) -> Option<Arc<PartMesh>> {
    if let Some(cached) = geometry.cache_get::<PartMesh>("_mesh2d") {
        if geometry.shape_ptr_eq(cached.shape.as_ref()) {
            return Some(cached);
        }
    }
    if let Some(own) = geometry.cache_get::<CachedSectionMesh>("_section_target_mesh") {
        if geometry.shape_ptr_eq(own.shape.as_ref()) {
            return own.mesh.clone();
        }
    }
    let shape = geometry.shape_ref()?;
    let copy_builder = BRepBuilderAPI_Copy::new(shape, true, false).ok()?;
    let copy = copy_builder.Shape().ok()?;
    let mut tmp = StepGeometry::new(PathBuf::new(), String::new());
    tmp.set_shape(copy);
    tmp.bounds_min = geometry.bounds_min;
    tmp.bounds_max = geometry.bounds_max;
    let mesh = part_mesh(&tmp, false);
    geometry.cache_set(
        "_section_target_mesh",
        Arc::new(CachedSectionMesh {
            shape: geometry.shape.clone(),
            mesh: mesh.clone(),
        }),
    );
    mesh
}

// py: lathe_cam/section_target.py::mesh_inside @ 2eb5ca7d2090
pub fn mesh_inside(
    geometry: &StepGeometry,
    model: &SectionModel,
    margin_factor: f64,
) -> Option<f64> {
    let mesh = _side_effect_free_mesh(geometry)?;
    let d = mesh.deflection;
    let verts = &mesh.vertices;
    let tris = &mesh.triangles;

    let seg_dist = |a: [f64; 2], b: [f64; 2]| -> f64 {
        let ab = [b[0] - a[0], b[1] - a[1]];
        let n = ab[0] * ab[0] + ab[1] * ab[1];
        let t = if n > 0.0 {
            (-(a[0] * ab[0] + a[1] * ab[1]) / n).clamp(0.0, 1.0)
        } else {
            0.0
        };
        sc_np::np_hypot_scalar(a[0] + ab[0] * t, a[1] + ab[1] * t)
    };
    let cross2 = |u: [f64; 2], w: [f64; 2]| -> f64 { u[0] * w[1] - u[1] * w[0] };

    let tri_hull = |v0: [f64; 3], v1: [f64; 3], v2: [f64; 3]| -> [[f64; 2]; 5] {
        let p0 = [v0[0], v0[1]];
        let p1 = [v1[0], v1[1]];
        let p2 = [v2[0], v2[1]];

        let mut rmin = seg_dist(p0, p1).min(seg_dist(p1, p2)).min(seg_dist(p2, p0));
        let c1 = cross2([p1[0] - p0[0], p1[1] - p0[1]], [-p0[0], -p0[1]]);
        let c2 = cross2([p2[0] - p1[0], p2[1] - p1[1]], [-p1[0], -p1[1]]);
        let c3 = cross2([p0[0] - p2[0], p0[1] - p2[1]], [-p2[0], -p2[1]]);
        if (c1 >= 0.0 && c2 >= 0.0 && c3 >= 0.0) || (c1 <= 0.0 && c2 <= 0.0 && c3 <= 0.0) {
            rmin = 0.0;
        }

        let mut corners = [
            (v0[2], sc_np::np_hypot_scalar(v0[0], v0[1])),
            (v1[2], sc_np::np_hypot_scalar(v1[0], v1[1])),
            (v2[2], sc_np::np_hypot_scalar(v2[0], v2[1])),
        ];
        corners.sort_by(|x, y| x.0.total_cmp(&y.0));
        let ((za, ra), (zb, rb), (zc, rc)) = (corners[0], corners[1], corners[2]);
        let span = zc - za;
        if span <= 1e-12 {
            let top = ra.max(rb).max(rc);
            [[za, rmin], [za, rmin], [za, top], [za, top], [za, top]]
        } else {
            let line = ra + (rc - ra) * (zb - za) / span;
            let mid_r = rb.max(line);
            [[za, rmin], [zc, rmin], [zc, rc], [zb, mid_r], [za, ra]]
        }
    };

    let k = SCALE;
    let mut outline: Vec<Vec<[i64; 2]>> = Vec::new();
    for lp in &model.loops {
        let mut pts: Vec<(f64, f64)> = Vec::new();
        if let Some(edges) = lp.get("edges").and_then(Value::as_array) {
            for e_val in edges {
                let Some(e) = e_val.as_object() else {
                    continue;
                };
                if e.get("kind").and_then(Value::as_str) == Some("arc") {
                    let c_arr = e.get("center_zr_mm").and_then(Value::as_array)?;
                    let cz = val_f64(c_arr.first())?;
                    let cr = val_f64(c_arr.get(1))?;
                    let radius = val_f64(e.get("radius_mm"))?;
                    let sweep = val_f64(e.get("sweep_rad"))?;
                    let ep = edge_points_zr(e);
                    let a = ep[0];
                    let t0 = (a.1 - cr).atan2(a.0 - cz);
                    let step = 2.0 * (1.0 - (d / 10.0 / radius).min(1.0)).max(-1.0).acos();
                    let n = ((sweep.abs() / step).ceil() as usize).max(2);
                    for j in 0..n {
                        let ang = t0 + sweep * (j as f64) / (n as f64);
                        pts.push((cz + radius * ang.cos(), cr + radius * ang.sin()));
                    }
                } else {
                    let ep = edge_points_zr(e);
                    if ep.len() > 1 {
                        pts.extend_from_slice(&ep[..ep.len() - 1]);
                    }
                }
            }
        }
        let int_path: Vec<[i64; 2]> = pts
            .into_iter()
            .map(|(a, b)| [py_round0(a * k).unwrap_or(0), py_round0(b * k).unwrap_or(0)])
            .collect();
        outline.push(int_path);
    }

    let mut offset = PyclipperOffset::new(2.0, d / 10.0 * k);
    offset.AddPaths(&outline, JT_ROUND, ET_CLOSEDPOLYGON);
    let executed = offset.Execute((margin_factor - 1.0) * d * k).ok()?;
    if executed.is_empty() {
        return None;
    }
    let region: Vec<Vec<[f64; 2]>> = executed
        .into_iter()
        .map(|path| {
            path.into_iter()
                .map(|[x, y]| [(x as f64) / k, (y as f64) / k])
                .collect()
        })
        .collect();

    let mut reg_a: Vec<[f64; 2]> = Vec::new();
    let mut reg_b: Vec<[f64; 2]> = Vec::new();
    for path in &region {
        let n = path.len();
        for i in 0..n {
            reg_a.push(path[i]);
            reg_b.push(path[(i + 1) % n]);
        }
    }

    // Fast path: check all coarse triangle hulls first; only if a triangle's coarse [za, rmin]..[zc, rmin]
    // box pokes outside `region` (e.g., on an internal tapered cone whose rmin is attained at only one Z
    // end — d2o#2339), exact-partition that triangle via midpoint subdivision so containment remains
    // 100% conservative without false rejections.
    let mid = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] {
        [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])]
    };
    let mut stack: Vec<([f64; 3], [f64; 3], [f64; 3], u8)> = Vec::new();
    for &[i0, i1, i2] in tris {
        let v0 = verts[i0];
        let v1 = verts[i1];
        let v2 = verts[i2];
        let h = tri_hull(v0, v1, v2);
        if _convex_inside(&[h], &region) {
            continue;
        }
        // Fail fast if any actual vertex of the triangle is outside `region`.
        let vpts = [
            [v0[2], sc_np::np_hypot_scalar(v0[0], v0[1])],
            [v1[2], sc_np::np_hypot_scalar(v1[0], v1[1])],
            [v2[2], sc_np::np_hypot_scalar(v2[0], v2[1])],
        ];
        if !_points_inside(&vpts, &reg_a, &reg_b) {
            return None;
        }
        stack.push((v0, v1, v2, 0));
    }
    const MAX_SUBDIV_DEPTH: u8 = 7;
    while let Some((v0, v1, v2, depth)) = stack.pop() {
        let h = tri_hull(v0, v1, v2);
        if _convex_inside(&[h], &region) {
            continue;
        }
        if depth >= MAX_SUBDIV_DEPTH {
            return None;
        }
        let m01 = mid(v0, v1);
        let m12 = mid(v1, v2);
        let m02 = mid(v0, v2);
        let mpts = [
            [m01[2], sc_np::np_hypot_scalar(m01[0], m01[1])],
            [m12[2], sc_np::np_hypot_scalar(m12[0], m12[1])],
            [m02[2], sc_np::np_hypot_scalar(m02[0], m02[1])],
        ];
        if !_points_inside(&mpts, &reg_a, &reg_b) {
            return None;
        }
        let next = depth + 1;
        stack.push((v0, m01, m02, next));
        stack.push((m01, v1, m12, next));
        stack.push((m02, m12, v2, next));
        stack.push((m01, m12, m02, next));
    }
    Some(margin_factor * d)
}

// py: lathe_cam/section_target.py::_points_inside @ 6c193754c8b6
pub fn _points_inside(p: &[[f64; 2]], a: &[[f64; 2]], b: &[[f64; 2]]) -> bool {
    for &[px, py] in p {
        let mut count = 0_usize;
        for (&[ax, ay], &[bx, by]) in a.iter().zip(b.iter()) {
            if (ay > py) != (by > py) {
                let x = ax + (py - ay) * (bx - ax) / (by - ay);
                if px < x {
                    count += 1;
                }
            }
        }
        if count % 2 == 0 {
            return false;
        }
    }
    true
}

// py: lathe_cam/section_target.py::_convex_inside @ 73443d4ff1e4
pub fn _convex_inside(hulls: &[[[f64; 2]; 5]], region: &[Vec<[f64; 2]>]) -> bool {
    let mut a: Vec<[f64; 2]> = Vec::new();
    let mut b: Vec<[f64; 2]> = Vec::new();
    for path in region {
        let n = path.len();
        for i in 0..n {
            a.push(path[i]);
            b.push(path[(i + 1) % n]);
        }
    }
    let edges_bb: Vec<([f64; 2], [f64; 2])> = a
        .iter()
        .zip(b.iter())
        .map(|(&pa, &pb)| {
            (
                [pa[0].min(pb[0]), pa[1].min(pb[1])],
                [pa[0].max(pb[0]), pa[1].max(pb[1])],
            )
        })
        .collect();
    let cross = |u: [f64; 2], v: [f64; 2]| -> f64 { u[0] * v[1] - u[1] * v[0] };

    for h in hulls {
        let mut lo = [f64::INFINITY, f64::INFINITY];
        let mut hi = [f64::NEG_INFINITY, f64::NEG_INFINITY];
        for &pt in h {
            lo[0] = lo[0].min(pt[0]);
            lo[1] = lo[1].min(pt[1]);
            hi[0] = hi[0].max(pt[0]);
            hi[1] = hi[1].max(pt[1]);
        }
        let near = edges_bb.iter().any(|&(elo, ehi)| {
            lo[0] <= ehi[0] && hi[0] >= elo[0] && lo[1] <= ehi[1] && hi[1] >= elo[1]
        });
        if !near {
            if !_points_inside(&[h[0]], &a, &b) {
                return false;
            }
            continue;
        }
        // (1) Every polygon corner is inside the region.
        if !_points_inside(h, &a, &b) {
            return false;
        }
        // (2) Proper crossings of the polygon edges with the region edges.
        let mut ds = [[0.0_f64; 2]; 5];
        let mut edge_lens = [0.0_f64; 5];
        let mut area_sum = 0.0_f64;
        for m in 0..5 {
            let q0 = h[m];
            let q1 = h[(m + 1) % 5];
            ds[m] = [q1[0] - q0[0], q1[1] - q0[1]];
            edge_lens[m] = sc_np::np_hypot_scalar(ds[m][0], ds[m][1]);
            area_sum += cross(q0, q1);
        }
        for m in 0..5 {
            let q0 = h[m];
            let d = ds[m];
            for (&ae, &be) in a.iter().zip(b.iter()) {
                let e = [be[0] - ae[0], be[1] - ae[1]];
                let s1 = cross(d, [ae[0] - q0[0], ae[1] - q0[1]]);
                let s2 = cross(d, [be[0] - q0[0], be[1] - q0[1]]);
                let s3 = cross(e, [q0[0] - ae[0], q0[1] - ae[1]]);
                let s4 = cross(e, [q0[0] + d[0] - ae[0], q0[1] + d[1] - ae[1]]);
                if s1 * s2 < 0.0 && s3 * s4 < 0.0 {
                    return false;
                }
            }
        }
        // (3) A region corner strictly inside a polygon of positive area.
        let area = 0.5 * area_sum.abs();
        if area > 1e-12 {
            for &corner in &a {
                let strictly_in = (0..5).all(|m| {
                    edge_lens[m] <= 1e-12
                        || cross(ds[m], [corner[0] - h[m][0], corner[1] - h[m][1]]) > 1e-12
                });
                if strictly_in {
                    return false;
                }
            }
        }
    }
    true
}

// py: lathe_cam/section_target.py::_same_line_or_circle @ 4405054651ac
pub fn _same_line_or_circle(e: &Edge, f: &Edge) -> bool {
    if e.kind != f.kind {
        return false;
    }
    if e.kind == "line" {
        let d1 = (e.b.0 - e.a.0, e.b.1 - e.a.1);
        let d2 = (f.b.0 - f.a.0, f.b.1 - f.a.1);
        let n1 = sc_py::py_hypot(d1.0, d1.1);
        let n2 = sc_py::py_hypot(d2.0, d2.1);
        let off = (f.a.0 - e.a.0, f.a.1 - e.a.1);
        return (d1.0 * d2.1 - d1.1 * d2.0).abs() <= 1e-9 * n1 * n2
            && d1.0 * d2.0 + d1.1 * d2.1 > 0.0
            && (d1.0 * off.1 - d1.1 * off.0).abs() <= 1e-9 * n1;
    }
    match (e.c, f.c, e.radius, f.radius, e.sweep, f.sweep) {
        (Some(ec), Some(fc), Some(er), Some(fr), Some(es), Some(fs)) => {
            dist2(ec, fc) <= 1e-9 && (er - fr).abs() <= 1e-9 && es * fs > 0.0
        }
        _ => false,
    }
}

// py: lathe_cam/section_target.py::_bridge @ a042da3c159f
pub fn _bridge(e: &Edge, f: &Edge) -> Option<Edge> {
    let p = e.b;
    let q = f.a;
    if p.1.abs() <= 1e-9 && q.1.abs() <= 1e-9 {
        // Material is above the axis: a loop runs along the axis toward +Z.
        return if q.0 > p.0 + 1e-9 {
            Some(Edge {
                kind: "line".to_string(),
                a: p,
                b: q,
                c: None,
                radius: None,
                sweep: None,
                face_ids: Vec::new(),
                axis: true,
            })
        } else {
            None
        };
    }
    let mut fset: BTreeSet<i64> = e.face_ids.iter().copied().collect();
    fset.extend(f.face_ids.iter().copied());
    let faces: Vec<i64> = fset.into_iter().collect();
    if !_same_line_or_circle(e, f) {
        // Also bridge a turned 90°/angled corner when a cross-hole clipped one leg right up
        // to the corner vertex: e.g. `e` ends at the corner `p` on the backward extension of
        // line `f`, or `f` starts at corner `q` on the forward extension of line `e`.
        if e.kind == "line" && f.kind == "line" {
            let g = (q.0 - p.0, q.1 - p.1);
            let glen = sc_py::py_hypot(g.0, g.1);
            if glen > 1e-9 {
                let df = (f.b.0 - f.a.0, f.b.1 - f.a.1);
                let nf = sc_py::py_hypot(df.0, df.1);
                let on_f = nf > 1e-12
                    && (g.0 * df.1 - g.1 * df.0).abs() <= 1e-6 * glen * nf
                    && (g.0 * df.0 + g.1 * df.1) > 1e-9 * glen * nf;
                let de = (e.b.0 - e.a.0, e.b.1 - e.a.1);
                let ne = sc_py::py_hypot(de.0, de.1);
                let on_e = ne > 1e-12
                    && (g.0 * de.1 - g.1 * de.0).abs() <= 1e-6 * glen * ne
                    && (g.0 * de.0 + g.1 * de.1) > 1e-9 * glen * ne;
                if on_f || on_e {
                    let bridge_faces = if on_f && !on_e {
                        f.face_ids.clone()
                    } else if on_e && !on_f {
                        e.face_ids.clone()
                    } else {
                        faces
                    };
                    return Some(Edge {
                        kind: "line".to_string(),
                        a: p,
                        b: q,
                        c: None,
                        radius: None,
                        sweep: None,
                        face_ids: bridge_faces,
                        axis: false,
                    });
                }
            }
        }
        return None;
    }
    if e.kind == "line" {
        let d = (e.b.0 - e.a.0, e.b.1 - e.a.1);
        return if (q.0 - p.0) * d.0 + (q.1 - p.1) * d.1 > 1e-9 {
            Some(Edge {
                kind: "line".to_string(),
                a: p,
                b: q,
                c: None,
                radius: None,
                sweep: None,
                face_ids: faces,
                axis: false,
            })
        } else {
            None
        };
    }
    let ec = e.c?;
    let er = e.radius?;
    let es = e.sweep?;
    let raw_sweep = (q.1 - ec.1).atan2(q.0 - ec.0) - (p.1 - ec.1).atan2(p.0 - ec.0);
    let sweep = if es > 0.0 {
        raw_sweep.rem_euclid(2.0 * PI)
    } else {
        -((-raw_sweep).rem_euclid(2.0 * PI))
    };
    if sweep.abs() > 1e-12 {
        Some(Edge {
            kind: "arc".to_string(),
            a: p,
            b: q,
            c: Some(ec),
            radius: Some(er),
            sweep: Some(sweep),
            face_ids: faces,
            axis: false,
        })
    } else {
        None
    }
}

/// Bridge a 2-leg turned corner clipped by a milled feature or cross-hole (d2o#2339):
/// - forward ray of line `e` intersecting backward ray of line `f` at a valid corner `v` (`R >= 0`),
/// - or a non-axis line pointing to/from the axis (`R = 0`) paired with an endpoint on `R = 0`
///   linked along the canonical `+Z` axis direction.
fn _bridge_corner(e: &Edge, f: &Edge) -> Option<[Edge; 2]> {
    if e.kind != "line" || f.kind != "line" {
        return None;
    }
    let p = e.b;
    let q = f.a;
    let de = (e.b.0 - e.a.0, e.b.1 - e.a.1);
    let df = (f.b.0 - f.a.0, f.b.1 - f.a.1);
    let ne = sc_py::py_hypot(de.0, de.1);
    let nf = sc_py::py_hypot(df.0, df.1);
    if ne <= 1e-12 || nf <= 1e-12 {
        return None;
    }
    // Case A: forward ray of `e` meets backward ray of `f` at corner `v`.
    let det = de.0 * df.1 - de.1 * df.0;
    if det.abs() > 1e-9 * ne * nf {
        let g = (q.0 - p.0, q.1 - p.1);
        let t = (g.0 * df.1 - g.1 * df.0) / det;
        let s = (de.0 * g.1 - de.1 * g.0) / det;
        if t > 1e-9 && s > 1e-9 {
            let mut v = (p.0 + t * de.0, p.1 + t * de.1);
            if v.1 >= -1e-7 {
                if v.1.abs() <= 1e-7 {
                    v.1 = 0.0;
                }
                if dist2(p, v) > 1e-9 && dist2(v, q) > 1e-9 {
                    let leg1 = Edge {
                        kind: "line".to_string(),
                        a: p,
                        b: v,
                        c: None,
                        radius: None,
                        sweep: None,
                        face_ids: if e.axis { Vec::new() } else { e.face_ids.clone() },
                        axis: e.axis || (p.1.abs() <= 1e-9 && v.1.abs() <= 1e-9),
                    };
                    let leg2 = Edge {
                        kind: "line".to_string(),
                        a: v,
                        b: q,
                        c: None,
                        radius: None,
                        sweep: None,
                        face_ids: if f.axis { Vec::new() } else { f.face_ids.clone() },
                        axis: f.axis || (v.1.abs() <= 1e-9 && q.1.abs() <= 1e-9),
                    };
                    return Some([leg1, leg2]);
                }
            }
        }
    }
    // Case B: `e` descends to the axis (`R = 0`) and `f` starts on the axis ahead in `+Z`.
    if q.1.abs() <= 1e-9 && p.1 > 1e-9 && !e.axis && de.1 < -1e-9 * ne {
        let t = -p.1 / de.1;
        let v = (p.0 + t * de.0, 0.0);
        if t > 1e-9 && q.0 > v.0 + 1e-9 && dist2(p, v) > 1e-9 {
            return Some([
                Edge {
                    kind: "line".to_string(),
                    a: p,
                    b: v,
                    c: None,
                    radius: None,
                    sweep: None,
                    face_ids: e.face_ids.clone(),
                    axis: false,
                },
                Edge {
                    kind: "line".to_string(),
                    a: v,
                    b: q,
                    c: None,
                    radius: None,
                    sweep: None,
                    face_ids: Vec::new(),
                    axis: true,
                },
            ]);
        }
    }
    // Case C: `e` ends on the axis (`R = 0`) and `f` ascends from the axis ahead in `+Z`.
    if p.1.abs() <= 1e-9 && q.1 > 1e-9 && !f.axis && df.1 > 1e-9 * nf {
        let s = q.1 / df.1;
        let v = (q.0 - s * df.0, 0.0);
        if s > 1e-9 && v.0 > p.0 + 1e-9 && dist2(v, q) > 1e-9 {
            return Some([
                Edge {
                    kind: "line".to_string(),
                    a: p,
                    b: v,
                    c: None,
                    radius: None,
                    sweep: None,
                    face_ids: Vec::new(),
                    axis: true,
                },
                Edge {
                    kind: "line".to_string(),
                    a: v,
                    b: q,
                    c: None,
                    radius: None,
                    sweep: None,
                    face_ids: f.face_ids.clone(),
                    axis: false,
                },
            ]);
        }
    }
    None
}

fn _reverse_section_edge(e: &Edge) -> Edge {
    Edge {
        kind: e.kind.clone(),
        a: e.b,
        b: e.a,
        c: e.c,
        radius: e.radius,
        sweep: e.sweep.map(|s| -s),
        face_ids: e.face_ids.clone(),
        axis: e.axis,
    }
}

// py: lathe_cam/section_target.py::_record_edge @ 969f1bc65859
pub fn _record_edge(record: &JsonMap<String, Value>) -> Edge {
    let points = edge_points_zr(record);
    let a = points[0];
    let b = *points.last().unwrap();
    let faces = edge_face_ids(record);
    if record.get("kind").and_then(Value::as_str) == Some("line") {
        let max_r = points.iter().map(|p| p.1.abs()).fold(0.0_f64, f64::max);
        Edge {
            kind: "line".to_string(),
            a,
            b,
            c: None,
            radius: None,
            sweep: None,
            face_ids: faces,
            axis: max_r < 1e-8,
        }
    } else {
        let c_arr = record
            .get("center_zr_mm")
            .and_then(Value::as_array)
            .unwrap();
        let c = (
            val_f64(c_arr.first()).unwrap_or(0.0),
            val_f64(c_arr.get(1)).unwrap_or(0.0),
        );
        Edge {
            kind: "arc".to_string(),
            a,
            b,
            c: Some(c),
            radius: val_f64(record.get("radius_mm")),
            sweep: val_f64(record.get("sweep_rad")),
            face_ids: faces,
            axis: false,
        }
    }
}

// py: lathe_cam/section_target.py::heal_section @ 28c48772fd59
pub fn heal_section(model: &SectionModel, avoid: &BTreeSet<i64>) -> ScResult<Vec<Vec<Edge>>> {
    let has_open_wire = model
        .issues
        .iter()
        .any(|iss| iss.get("code").and_then(Value::as_str) == Some("section_wire_not_closed"));
    let mut kept: Vec<Edge> = Vec::new();
    for lp in &model.loops {
        let Some(edges) = lp.get("edges").and_then(Value::as_array) else {
            continue;
        };
        let mut loop_kept: Vec<Edge> = Vec::new();
        let mut raw_pts: Vec<(f64, f64)> = Vec::new();
        for e_val in edges {
            let Some(record) = e_val.as_object() else {
                continue;
            };
            let pts = edge_points_zr(record);
            if pts.len() > 1 {
                raw_pts.extend_from_slice(&pts[..pts.len() - 1]);
            }
            let faces = edge_face_ids(record);
            if !faces.is_empty() && faces.iter().all(|fid| avoid.contains(fid)) {
                continue;
            }
            let kind = record.get("kind").and_then(Value::as_str).unwrap_or("");
            if kind != "line" && kind != "arc" {
                return Err(ScError::custom("Unsupported", "section_curve".to_string()));
            }
            loop_kept.push(_record_edge(record));
        }
        // Unclosed raw section wires (from a small B-Rep gap at an avoided cross-hole trim)
        // skip `_finish_model`'s CCW normalization and may arrive clockwise. Normalize outer
        // loops to CCW before bridging so axis edges consistently run toward +Z (d2o#2339).
        let is_hole = lp.get("hole") == Some(&Value::Bool(true));
        if has_open_wire && !is_hole && raw_pts.len() >= 3 && !loop_kept.is_empty() {
            let mut area2 = 0.0_f64;
            let n = raw_pts.len();
            for k in 0..n {
                let p0 = raw_pts[k];
                let p1 = raw_pts[(k + 1) % n];
                area2 += p0.0 * p1.1 - p1.0 * p0.1;
            }
            if area2 < -1e-6 {
                loop_kept = loop_kept.iter().rev().map(_reverse_section_edge).collect();
            }
        }
        kept.extend(loop_kept);
    }
    let starts: HashSet<(u64, u64)> = kept.iter().map(|e| pt_key(e.a)).collect();
    let ends: HashSet<(u64, u64)> = kept.iter().map(|e| pt_key(e.b)).collect();
    let open_ends: Vec<&Edge> = kept
        .iter()
        .filter(|e| !starts.contains(&pt_key(e.b)))
        .collect();
    let open_starts: Vec<&Edge> = kept
        .iter()
        .filter(|e| !ends.contains(&pt_key(e.a)))
        .collect();

    let mut bridges: Vec<Edge> = Vec::new();
    let mut used: HashSet<usize> = HashSet::new();
    for e in &open_ends {
        let mut best: Option<(usize, Vec<Edge>, usize, f64)> = None;
        for (si, f) in open_starts.iter().enumerate() {
            if used.contains(&si) {
                continue;
            }
            let cand: Option<Vec<Edge>> = if let Some(br) = _bridge(e, f) {
                Some(vec![br])
            } else {
                _bridge_corner(e, f).map(|pair| pair.to_vec())
            };
            if let Some(legs) = cand {
                let nlegs = legs.len();
                let len: f64 = legs.iter().map(Edge::length).sum();
                if best
                    .as_ref()
                    .is_none_or(|b| (nlegs, PyFloat(len)) < (b.2, PyFloat(b.3)))
                {
                    best = Some((si, legs, nlegs, len));
                }
            }
        }
        let Some((si, legs, _, _)) = best else {
            return Err(ScError::custom(
                "Unsupported",
                "section_gap_not_closed".to_string(),
            ));
        };
        used.insert(si);
        bridges.extend(legs);
    }
    if used.len() != open_starts.len() {
        return Err(ScError::custom(
            "Unsupported",
            "section_gap_not_closed".to_string(),
        ));
    }
    for (bi, bridge) in bridges.iter().enumerate() {
        for e in kept.iter().chain(bridges.iter().skip(bi + 1)) {
            for p in _crossings(bridge, e) {
                let u = bridge.param(p);
                let ue = e.param(p);
                if 1e-9 < u
                    && u < 1.0 - 1e-9
                    && 1e-9 < ue
                    && ue < 1.0 - 1e-9
                    && e.distance(p) <= 1e-9
                    && bridge.distance(p) <= 1e-9
                {
                    return Err(ScError::custom(
                        "Unsupported",
                        "section_gap_crosses_edge".to_string(),
                    ));
                }
            }
        }
    }

    let mut all_pieces = kept;
    all_pieces.extend(bridges.iter().cloned());
    let loops = _link(&all_pieces)?;
    let bridge_sigs: Vec<Edge> = bridges;
    let is_bridge_edge = |e: &Edge| -> bool { bridge_sigs.iter().any(|b| b == e) };

    let mut out: Vec<Vec<Edge>> = Vec::with_capacity(loops.len());
    for lp in loops {
        let mut merged: Vec<(Edge, bool)> = Vec::new();
        for e in lp {
            let e_is_br = is_bridge_edge(&e);
            if let Some(last) = merged.last_mut() {
                if (e_is_br || last.1) && _joins(&last.0, &e) {
                    last.0 = _joined(&last.0, &e);
                    last.1 = true;
                    continue;
                }
            }
            merged.push((e, e_is_br));
        }
        if merged.len() > 1 {
            let last_is_br = merged.last().unwrap().1;
            let first_is_br = merged[0].1;
            if (first_is_br || last_is_br) && _joins(&merged.last().unwrap().0, &merged[0].0) {
                let last = merged.pop().unwrap();
                merged[0].0 = _joined(&last.0, &merged[0].0);
                merged[0].1 = true;
            }
        }
        out.push(merged.into_iter().map(|(e, _)| e).collect());
    }
    Ok(out)
}

// py: lathe_cam/section_target.py::_joins @ 502f9fcfd560
pub fn _joins(e: &Edge, f: &Edge) -> bool {
    if e.axis || f.axis {
        return e.axis && f.axis;
    }
    _same_line_or_circle(e, f) && dist2(e.b, f.a) <= 1e-9
}

// py: lathe_cam/section_target.py::_joined @ fa99ededfbbf
pub fn _joined(e: &Edge, f: &Edge) -> Edge {
    let mut fset: BTreeSet<i64> = e.face_ids.iter().copied().collect();
    fset.extend(f.face_ids.iter().copied());
    let faces: Vec<i64> = fset.into_iter().collect();
    if e.kind == "line" {
        Edge {
            kind: "line".to_string(),
            a: e.a,
            b: f.b,
            c: None,
            radius: None,
            sweep: None,
            face_ids: faces,
            axis: e.axis,
        }
    } else {
        Edge {
            kind: "arc".to_string(),
            a: e.a,
            b: f.b,
            c: e.c,
            radius: e.radius,
            sweep: Some(e.sweep.unwrap_or(0.0) + f.sweep.unwrap_or(0.0)),
            face_ids: faces,
            axis: false,
        }
    }
}

// py: lathe_cam/section_target.py::_generator_lines @ cd0f686d27b4
pub fn _generator_lines(
    geometry: &StepGeometry,
    model: SectionModel,
    angle: f64,
    faces: &BTreeSet<i64>,
) -> Option<SectionModel> {
    if model.issues.is_empty() {
        return Some(model);
    }
    let by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let direction = (angle.cos(), angle.sin());
    let straight = |fid: i64| -> bool {
        let Some(&face) = by_id.get(&fid) else {
            return false;
        };
        if face.surface_type != "cylinder" && face.surface_type != "cone" {
            return false;
        }
        let (Some(origin), Some(dir)) = (face.axis_origin, face.axis_direction) else {
            return false;
        };
        if (dir.2.abs() - 1.0).abs() > 1e-9 {
            return false;
        }
        let (x, y) = (origin.0, origin.1);
        (x * direction.1 - y * direction.0).abs() <= 1e-9
            && x * direction.0 + y * direction.1 >= -1e-9
    };

    for issue in &model.issues {
        if issue.get("code").and_then(Value::as_str) != Some("section_curve_approximated") {
            return None;
        }
        let fids = edge_face_ids(issue);
        if fids.len() != 1 || !faces.contains(&fids[0]) || !straight(fids[0]) {
            return None;
        }
    }

    let mut loops: Vec<Vec<Edge>> = Vec::new();
    for lp in &model.loops {
        let mut edges: Vec<Edge> = Vec::new();
        if let Some(arr) = lp.get("edges").and_then(Value::as_array) {
            for e_val in arr {
                let record = e_val.as_object()?;
                let kind = record.get("kind").and_then(Value::as_str).unwrap_or("");
                if kind == "line" || kind == "arc" {
                    edges.push(_record_edge(record));
                    continue;
                }
                let ids = edge_face_ids(record);
                if ids.len() != 1 || !faces.contains(&ids[0]) || !straight(ids[0]) {
                    return None;
                }
                let points = edge_points_zr(record);
                if points.is_empty() {
                    return None;
                }
                edges.push(Edge {
                    kind: "line".to_string(),
                    a: points[0],
                    b: *points.last().unwrap(),
                    c: None,
                    radius: None,
                    sweep: None,
                    face_ids: ids,
                    axis: false,
                });
            }
        }
        loops.push(edges);
    }
    let healed = section_from_pieces(
        &model.source_sha256,
        CANONICAL_ORIGIN,
        CANONICAL_AXIS,
        (0.0, 1.0, 0.0),
        &_pieces(&loops),
        None,
    );
    if !healed.issues.is_empty() || healed.loops.is_empty() {
        None
    } else {
        Some(healed)
    }
}

// py: lathe_cam/section_target.py::bore_end_section @ 18dfa1bdba6f
pub fn bore_end_section(
    geometry: &StepGeometry,
    angle: f64,
    faces: &BTreeSet<i64>,
    avoid: &BTreeSet<i64>,
    z_end: f64,
) -> ScResult<SectionModel> {
    let model = extract_section_loops(
        geometry,
        CANONICAL_ORIGIN,
        CANONICAL_AXIS,
        Some((angle.cos(), angle.sin(), 0.0)),
        None,
    )?;
    if model.loops.is_empty() || !model.issues.is_empty() {
        return Err(ScError::custom(
            "Unsupported",
            "bore_end_section_issue".to_string(),
        ));
    }
    let other_avoid: BTreeSet<i64> = avoid.difference(faces).copied().collect();
    let mut kept: Vec<Edge> = Vec::new();
    for lp in &model.loops {
        if let Some(arr) = lp.get("edges").and_then(Value::as_array) {
            for e_val in arr {
                let Some(record) = e_val.as_object() else {
                    continue;
                };
                let ids = edge_face_ids(record);
                if !ids.is_empty() && ids.iter().all(|fid| faces.contains(fid)) {
                    continue;
                }
                let kind = record.get("kind").and_then(Value::as_str).unwrap_or("");
                if ids.iter().any(|fid| other_avoid.contains(fid))
                    || (kind != "line" && kind != "arc")
                {
                    return Err(ScError::custom(
                        "Unsupported",
                        "bore_end_other_face".to_string(),
                    ));
                }
                kept.push(_record_edge(record));
            }
        }
    }
    let starts: HashSet<(u64, u64)> = kept.iter().map(|e| pt_key(e.a)).collect();
    let ends: HashSet<(u64, u64)> = kept.iter().map(|e| pt_key(e.b)).collect();
    let open_ends: Vec<&Edge> = kept
        .iter()
        .filter(|e| !starts.contains(&pt_key(e.b)))
        .collect();
    let open_starts: Vec<&Edge> = kept
        .iter()
        .filter(|e| !ends.contains(&pt_key(e.a)))
        .collect();
    if open_ends.len() != 1 || open_starts.len() != 1 {
        return Err(ScError::custom("Unsupported", "bore_end_gap".to_string()));
    }
    let axis = open_ends[0];
    let bore = open_starts[0];
    let radius = bore.a.1;
    if !(axis.axis && bore.kind == "line" && (bore.b.1 - radius).abs() <= 1e-9 && radius > 1e-6) {
        return Err(ScError::custom("Unsupported", "bore_end_gap".to_string()));
    }
    let tip = z_end - radius / (BORE_END_POINT_DEG / 2.0).to_radians().tan();
    if !(axis.b.0 < tip && tip < z_end && z_end < bore.a.0) {
        return Err(ScError::custom("Unsupported", "bore_end_depth".to_string()));
    }
    let bridges = vec![
        Edge {
            kind: "line".to_string(),
            a: axis.b,
            b: (tip, 0.0),
            c: None,
            radius: None,
            sweep: None,
            face_ids: Vec::new(),
            axis: true,
        },
        Edge {
            kind: "line".to_string(),
            a: (tip, 0.0),
            b: (z_end, radius),
            c: None,
            radius: None,
            sweep: None,
            face_ids: Vec::new(),
            axis: false,
        },
        Edge {
            kind: "line".to_string(),
            a: (z_end, radius),
            b: bore.a,
            c: None,
            radius: None,
            sweep: None,
            face_ids: bore.face_ids.clone(),
            axis: false,
        },
    ];
    let mut all = kept;
    all.extend(bridges);
    let linked = _link(&all)?;
    let out_model = section_from_pieces(
        &model.source_sha256,
        CANONICAL_ORIGIN,
        CANONICAL_AXIS,
        (0.0, 1.0, 0.0),
        &_pieces(&linked),
        None,
    );
    if !out_model.issues.is_empty() || out_model.loops.is_empty() {
        return Err(ScError::custom(
            "Unsupported",
            "bore_end_section_issue".to_string(),
        ));
    }
    Ok(out_model)
}

// py: lathe_cam/section_target.py::envelope_section @ 00762946d832
pub fn envelope_section(
    geometry: &StepGeometry,
    angle: f64,
    envelope: &BTreeSet<i64>,
    avoid: &BTreeSet<i64>,
    bore_end_z: Option<f64>,
) -> ScResult<SectionModel> {
    if let Some(z_end) = bore_end_z {
        return bore_end_section(geometry, angle, envelope, avoid, z_end);
    }
    let raw = extract_section_loops(
        geometry,
        CANONICAL_ORIGIN,
        CANONICAL_AXIS,
        Some((angle.cos(), angle.sin(), 0.0)),
        None,
    )?;
    let Some(mut model) = _generator_lines(geometry, raw, angle, envelope) else {
        return Err(ScError::custom(
            "Unsupported",
            "envelope_section_issue".to_string(),
        ));
    };
    if model.loops.is_empty() || !model.issues.is_empty() {
        return Err(ScError::custom(
            "Unsupported",
            "envelope_section_issue".to_string(),
        ));
    }
    let rest: BTreeSet<i64> = avoid.difference(envelope).copied().collect();
    let needs_heal = model.loops.iter().any(|lp| {
        lp.get("edges")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_object)
            .any(|e| {
                edge_length_rec(e) > 1e-6 && edge_face_ids(e).iter().any(|fid| rest.contains(fid))
            })
    });
    if needs_heal {
        let healed_edges = heal_section(&model, &rest)?;
        model = section_from_pieces(
            &model.source_sha256,
            CANONICAL_ORIGIN,
            CANONICAL_AXIS,
            (0.0, 1.0, 0.0),
            &_pieces(&healed_edges),
            None,
        );
        if !model.issues.is_empty() || model.loops.is_empty() {
            return Err(ScError::custom(
                "Unsupported",
                "healed_section_issue".to_string(),
            ));
        }
    } else if model.loops.iter().any(|lp| {
        lp.get("edges")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_object)
            .any(|e| !matches!(e.get("kind").and_then(Value::as_str), Some("line" | "arc")))
    }) {
        return Err(ScError::custom("Unsupported", "section_curve".to_string()));
    }
    Ok(model)
}

// py: lathe_cam/section_target.py::turning_target_loops @ df189ba8a3ea
pub fn turning_target_loops(
    geometry: &StepGeometry,
    avoid_sets: &[BTreeSet<i64>],
    envelope_sections: &[(f64, Vec<i64>, Option<f64>)],
) -> ScResult<(Vec<Vec<Edge>>, f64, usize)> {
    let mut sections: BTreeMap<usize, SectionModel> = BTreeMap::new();
    let mut reason = "no_section".to_string();
    let mut outside: Option<String> = None;

    for avoid in avoid_sets {
        let mut healable: Vec<(usize, SectionModel)> = Vec::new();
        let mut tried: Vec<Vec<Vec<Edge>>> = Vec::new();

        let try_prove = |model: &SectionModel,
                         idx: usize,
                         tried: &mut Vec<Vec<Vec<Edge>>>,
                         reason: &mut String,
                         outside: &mut Option<String>|
         -> ScResult<Option<(Vec<Vec<Edge>>, f64, usize)>> {
            if !_encloses_nothing(model) {
                *reason = "section_encloses_void".to_string();
                return Ok(None);
            }
            let loops = from_section(&model.loops)?;
            if tried.iter().any(|other| same_section(&loops, other, 1e-9)) {
                return Ok(None);
            }
            tried.push(loops.clone());
            let Some(bound) = mesh_inside(geometry, model, 3.0) else {
                *reason = "part_outside_section_revolution".to_string();
                *outside = Some("part_outside_section_revolution".to_string());
                return Ok(None);
            };
            Ok(Some((loops, bound, idx)))
        };

        for i in 0..16 {
            if !sections.contains_key(&i) {
                let angle = (i as f64) * PI / 8.0;
                let s = extract_section_loops(
                    geometry,
                    CANONICAL_ORIGIN,
                    CANONICAL_AXIS,
                    Some((angle.cos(), angle.sin(), 0.0)),
                    None,
                )?;
                sections.insert(i, s);
            }
            let model = &sections[&i];
            let bad_issue = model.issues.iter().any(|issue| {
                match issue.get("code").and_then(Value::as_str) {
                    Some("section_curve_approximated") => {
                        !edge_face_ids(issue).iter().all(|fid| avoid.contains(fid))
                    }
                    // A small B-Rep gap at an avoided cross-hole trim produces an unclosed wire
                    // that closes cleanly once avoided faces are removed and bridged; `heal_section`
                    // + `try_prove` still require an issue-free closed loop passing `mesh_inside`.
                    Some("section_wire_not_closed") => false,
                    _ => true,
                }
            });
            if model.loops.is_empty() || bad_issue {
                reason = "section_issue".to_string();
                continue;
            }
            let dirty = !model.issues.is_empty()
                || model.loops.iter().any(|lp| {
                    lp.get("edges")
                        .and_then(Value::as_array)
                        .into_iter()
                        .flatten()
                        .filter_map(Value::as_object)
                        .any(|e| {
                            edge_length_rec(e) > 1e-6
                                && edge_face_ids(e).iter().any(|fid| avoid.contains(fid))
                        })
                });
            if dirty {
                healable.push((i, model.clone()));
                continue;
            }
            let non_analytic = model.loops.iter().any(|lp| {
                lp.get("edges")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_object)
                    .any(|e| !matches!(e.get("kind").and_then(Value::as_str), Some("line" | "arc")))
            });
            if non_analytic {
                reason = "section_curve".to_string();
                continue;
            }
            if let Some(found) = try_prove(model, i, &mut tried, &mut reason, &mut outside)? {
                return Ok(found);
            }
        }

        for (j, (angle, env_ids, bore_end)) in envelope_sections.iter().enumerate() {
            let env_set: BTreeSet<i64> = env_ids.iter().copied().collect();
            let model = match envelope_section(geometry, *angle, &env_set, avoid, *bore_end) {
                Ok(m) => m,
                Err(ScError::Custom { kind, message: msg }) if kind == "Unsupported" => {
                    reason = msg;
                    continue;
                }
                Err(err) => return Err(err),
            };
            if let Some(found) = try_prove(&model, 16 + j, &mut tried, &mut reason, &mut outside)? {
                return Ok(found);
            }
        }

        let mut candidates: Vec<(f64, usize, SectionModel)> = Vec::new();
        for (i, model) in healable {
            let healed_res: ScResult<SectionModel> = (|| {
                let edges = heal_section(&model, avoid)?;
                let healed = section_from_pieces(
                    &model.source_sha256,
                    CANONICAL_ORIGIN,
                    CANONICAL_AXIS,
                    (0.0, 1.0, 0.0),
                    &_pieces(&edges),
                    None,
                );
                if !healed.issues.is_empty() || healed.loops.is_empty() {
                    return Err(ScError::custom(
                        "Unsupported",
                        "healed_section_issue".to_string(),
                    ));
                }
                Ok(healed)
            })();
            match healed_res {
                Ok(healed) => {
                    let vol = section_volume(&healed);
                    candidates.push((vol, i, healed));
                }
                Err(ScError::Custom { kind, message: msg }) if kind == "Unsupported" => {
                    reason = msg;
                }
                Err(err) => return Err(err),
            }
        }
        let sorted_candidates = py_sorted_by_key(
            candidates,
            |item| (PyFloat(py_round(item.0, 6)), item.1),
            false,
        );
        for (_vol, i, model) in sorted_candidates {
            if let Some(found) = try_prove(&model, i, &mut tried, &mut reason, &mut outside)? {
                return Ok(found);
            }
        }
    }
    Err(ScError::custom("Unsupported", outside.unwrap_or(reason)))
}

#[cfg(test)]
mod bridge_corner_tests {
    use super::*;

    #[test]
    fn pt009007_bridge_closes_90deg_bore_corner_clipped_by_tangent_cross_hole() {
        // Blind bore floor at z = -29.5 ending at the r = 2.5 corner, meeting bore cylinder wall
        // restarting at z = -20.5 after a tangent Ø9 cross-hole clipped [-29.5, -20.5].
        let floor = Edge {
            kind: "line".to_string(),
            a: (-29.5, 0.0),
            b: (-29.5, 2.5),
            c: None,
            radius: None,
            sweep: None,
            face_ids: vec![10],
            axis: false,
        };
        let bore_wall = Edge {
            kind: "line".to_string(),
            a: (-20.5, 2.5),
            b: (-18.3, 2.5),
            c: None,
            radius: None,
            sweep: None,
            face_ids: vec![7],
            axis: false,
        };
        let br = _bridge(&floor, &bore_wall)
            .expect("90-degree bore corner clipped by cross-hole must bridge cleanly");
        assert_eq!(br.a, (-29.5, 2.5));
        assert_eq!(br.b, (-20.5, 2.5));
        assert_eq!(br.face_ids, vec![7]);

        // Unrelated OD line offset in Z at r = 17.0 must NOT bridge from (-29.5, 2.5).
        let od_wall = Edge {
            kind: "line".to_string(),
            a: (-24.0, 17.0),
            b: (-36.0, 17.0),
            c: None,
            radius: None,
            sweep: None,
            face_ids: vec![1],
            axis: false,
        };
        assert!(
            _bridge(&floor, &od_wall).is_none(),
            "non-collinear unrelated OD edge must NOT bridge"
        );
    }
}
