//! Independent ordered 3-D OCC ruled cutter sweeps, not target subtraction.
//!
//! Angular discretization is an explicit teaching model, not certified exact helical
//! contact. Every stock Boolean retains the original B-rep; faces stay unfinished.
//! Ported 1:1 from `lathe_cam/thread_sweep.py`.

use std::collections::{BTreeMap, BTreeSet};
use std::env;
use std::f64::consts::PI;
use std::fmt;
use std::path::Path;
use std::sync::OnceLock;
use std::time::Duration;
use sc_py::{MonotonicDeadline, MonotonicTimer};

use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{gp_Ax1, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf};
use sc_occ::BRep::{BRep_Builder, BRep_Tool};
use sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Fuse;
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_Copy, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon, BRepBuilderAPI_Transform,
};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepClass3d::BRepClass3d_SolidClassifier;
use sc_occ::BRepExtrema::BRepExtrema_DistShapeShape;
use sc_occ::BRepOffsetAPI::BRepOffsetAPI_ThruSections;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
use sc_occ::GeomAbs::GeomAbs_SurfaceType;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_State, TopAbs_VERTEX};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Compound, TopoDS_Face, TopoDS_Shape, TopoDS_Wire};
use sc_py::{
    py_ceil, py_floor, py_format, py_sha256_hex, JsonMap, PyFloat, PyFormatValue, ScError,
    ScResult, Value,
};

use crate::contact_enclosure::verify as verify_contact;
use crate::contact_evidence::{affected_faces, scene, SceneMotion};
use crate::intended_contact::{
    certify, radial_model, radial_model_common, refine, ASSOCIATION_SEMANTICS,
};
use crate::intermediate::{_bounds, _cylinder, _volume};
use crate::preparation::digest;
use crate::preparation_nc::{agreement as prep_agreement, reconstruct as prep_reconstruct};
use crate::preparation_replay::replay as prep_replay;
use crate::stock_boolean::{differences, DifferencesResult};
use crate::thread_pose::interpolant_occupancy as pose_interpolant_occupancy;
use crate::verification_timeout::{preserved_checkpoint, VerificationTimeout};
use crate::volume_check::{
    boolean_op, established_abs_volume, require_resolved_volume, shape_is_empty, unique_solids,
    VolumeUnresolved, CONSTRUCTION_HARMLESS_ALERTS,
};

pub fn verifier_digest() -> &'static str {
    "13c9bc4af39d6cb2031366a1c1bca1075edb9af868daa87ffa20d7bda325d03d"
}

#[derive(Debug, Clone)]
pub enum SweepError {
    VolumeUnresolved(VolumeUnresolved),
    Timeout(VerificationTimeout),
    Sc(ScError),
}

impl fmt::Display for SweepError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SweepError::VolumeUnresolved(e) => write!(f, "{e}"),
            SweepError::Timeout(e) => write!(f, "{e}"),
            SweepError::Sc(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for SweepError {}

impl From<VolumeUnresolved> for SweepError {
    fn from(v: VolumeUnresolved) -> Self {
        SweepError::VolumeUnresolved(v)
    }
}

impl From<VerificationTimeout> for SweepError {
    fn from(v: VerificationTimeout) -> Self {
        SweepError::Timeout(v)
    }
}

impl From<ScError> for SweepError {
    fn from(v: ScError) -> Self {
        SweepError::Sc(v)
    }
}

impl From<SweepError> for ScError {
    fn from(v: SweepError) -> Self {
        match v {
            SweepError::VolumeUnresolved(e) => e.into(),
            SweepError::Timeout(e) => e.into(),
            SweepError::Sc(e) => e,
        }
    }
}

pub trait ReplayJournalLike {
    fn path(&self) -> &Path;
    fn message(&self) -> &str;
    fn bind(
        &mut self,
        ir: &JsonMap<String, Value>,
        stock: &TopoDS_Shape,
        original: &TopoDS_Shape,
        fixtures: &[TopoDS_Shape],
        settings: &JsonMap<String, Value>,
    ) -> ScResult<()>;
    fn load(&mut self) -> ScResult<Option<(JsonMap<String, Value>, TopoDS_Shape)>>;
    fn save(
        &mut self,
        cursor: usize,
        phase: &str,
        stock: &TopoDS_Shape,
        result: &JsonMap<String, Value>,
        segment: Option<usize>,
        feed_leg: Option<usize>,
    ) -> ScResult<()>;
}

pub struct SegmentDecision {
    pub data: JsonMap<String, Value>,
    pub continuous_cutter: Option<TopoDS_Shape>,
    pub cutter: Option<TopoDS_Shape>,
    pub removal_cutter: Option<TopoDS_Shape>,
    pub volume_unresolved: Option<VolumeUnresolved>,
}

fn fmt_g(val: f64) -> String {
    py_format("g", PyFormatValue::Float(val)).unwrap_or_else(|_| format!("{val}"))
}

fn unix_now_seconds() -> f64 {
    sc_py::clock::unix_timestamp_secs_f64()
}

fn env_native_limit() -> f64 {
    let raw = env::var("LATHE_CAM_NATIVE_OPERATION_TIMEOUT_SECONDS")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(120.0);
    raw.max(0.1).min(600.0)
}

fn env_attempt_deadline() -> f64 {
    env::var("LATHE_CAM_ATTEMPT_DEADLINE_UNIX")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(f64::INFINITY)
}

fn val_f64(v: &Value) -> ScResult<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

fn val_i64(v: &Value) -> ScResult<i64> {
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
        .ok_or_else(|| ScError::TypeError(format!("expected integer, got {v}")))
}

fn parse_poly_pairs(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected polygon sequence".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for pt in arr {
        let p = pt
            .as_array()
            .ok_or_else(|| ScError::TypeError("expected 2-element point".to_string()))?;
        if p.len() != 2 {
            return Err(ScError::ValueError("expected 2-element point".to_string()));
        }
        out.push((val_f64(&p[0])?, val_f64(&p[1])?));
    }
    Ok(out)
}

fn parse_pt3(v: &Value) -> ScResult<[f64; 3]> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected 3-element point".to_string()))?;
    if arr.len() != 3 {
        return Err(ScError::ValueError("expected 3-element point".to_string()));
    }
    Ok([val_f64(&arr[0])?, val_f64(&arr[1])?, val_f64(&arr[2])?])
}

fn parse_regions_val(v: &Value) -> ScResult<Vec<Vec<Vec<(f64, f64)>>>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected regions sequence".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for f_val in arr {
        let loops = f_val
            .as_array()
            .ok_or_else(|| ScError::TypeError("expected face loop sequence".to_string()))?;
        let mut face_loops = Vec::with_capacity(loops.len());
        for lp in loops {
            face_loops.push(parse_poly_pairs(lp)?);
        }
        out.push(face_loops);
    }
    Ok(out)
}

fn ends_val(ends: [[f64; 3]; 2]) -> Value {
    Value::Array(vec![
        Value::Array(vec![
            Value::from(ends[0][0]),
            Value::from(ends[0][1]),
            Value::from(ends[0][2]),
        ]),
        Value::Array(vec![
            Value::from(ends[1][0]),
            Value::from(ends[1][1]),
            Value::from(ends[1][2]),
        ]),
    ])
}

fn boolean_many_sweep(
    kind: &str,
    a: &TopoDS_Shape,
    b: &[&TopoDS_Shape],
) -> Result<TopoDS_Shape, SweepError> {
    let result = boolean_op(kind, a, b, false, false, Some(CONSTRUCTION_HARMLESS_ALERTS))?;
    let Some(shape) = result.shape else {
        let extra = if result.reasons.is_empty() {
            String::new()
        } else {
            format!(" unresolved: {}", result.reasons.join(", "))
        };
        return Err(SweepError::Sc(ScError::ValueError(format!(
            "Thread stock {kind} Boolean failed or returned invalid geometry{extra}"
        ))));
    };
    if result.status != "resolved" {
        return Err(SweepError::VolumeUnresolved(VolumeUnresolved::__init__(
            format!(
                "Thread stock {kind} Boolean unresolved: {}",
                result.reasons.join(", ")
            ),
            Some(result.reasons),
            Some(result.alerts),
            result.volume,
        )));
    }
    Ok(shape)
}

// py: lathe_cam/thread_sweep.py::_boolean @ 4e8ad3960bbb
pub fn _boolean(kind: &str, a: &TopoDS_Shape, b: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    // Build once, preserving both input solids for independent replays.
    let result = boolean_op(
        kind,
        a,
        &[b],
        false,
        false,
        Some(CONSTRUCTION_HARMLESS_ALERTS),
    )?;
    let Some(shape) = result.shape else {
        let extra = if result.reasons.is_empty() {
            String::new()
        } else {
            format!(" unresolved: {}", result.reasons.join(", "))
        };
        return Err(ScError::ValueError(format!(
            "Thread stock {kind} Boolean failed or returned invalid geometry{extra}"
        )));
    };
    if result.status != "resolved" {
        return Err(VolumeUnresolved::__init__(
            format!(
                "Thread stock {kind} Boolean unresolved: {}",
                result.reasons.join(", ")
            ),
            Some(result.reasons),
            Some(result.alerts),
            result.volume,
        )
        .into());
    }
    Ok(shape)
}

// py: lathe_cam/thread_sweep.py::_cut @ 690d83f6df4e
pub fn _cut(a: &TopoDS_Shape, b: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    _boolean("cut", a, b)
}

// py: lathe_cam/thread_sweep.py::interpolant_occupancy @ f56f85590671
pub fn interpolant_occupancy(
    poly: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    step_deg: f64,
    max_span_deg: Option<f64>,
) -> ScResult<TopoDS_Shape> {
    // Production occupancy. Patchable alias of thread_pose.interpolant_occupancy.
    pose_interpolant_occupancy(poly, a, b, step_deg, max_span_deg)
}

// py: lathe_cam/thread_sweep.py::occupancy_solids @ 981675ff74b5
pub fn occupancy_solids(occupancy: &TopoDS_Shape) -> Vec<TopoDS_Shape> {
    // Cutter solids for sequential occupancy queries. One dense loft stays one solid.
    match unique_solids(occupancy) {
        Ok(parts) if !parts.is_empty() => parts,
        _ => vec![occupancy.clone()],
    }
}

// py: lathe_cam/thread_sweep.py::occupancy_common_volume @ 9d0248115cae
pub fn occupancy_common_volume(
    protected: &TopoDS_Shape,
    occupancy: &TopoDS_Shape,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> Result<f64, SweepError> {
    let tools = occupancy_solids(occupancy);
    let mut total = 0.0_f64;
    for (i, tool) in tools.iter().enumerate() {
        if let Some(cb) = progress.as_mut() {
            cb(&format!(
                "OCC original_common cell {}/{} started",
                i + 1,
                tools.len()
            ));
        }
        let op = boolean_op("common", protected, &[tool], true, true, None)?;
        total += require_resolved_volume(&op, "common")?;
    }
    Ok(total)
}

// py: lathe_cam/thread_sweep.py::occupancy_distance @ 5c1287088a82
pub fn occupancy_distance(
    occupancy: &TopoDS_Shape,
    other: &TopoDS_Shape,
    witness: Option<&mut JsonMap<String, Value>>,
    required_clearance: Option<f64>,
    deadline: Option<MonotonicDeadline>,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> Result<f64, SweepError> {
    let mut best: Option<f64> = None;
    let mut chosen = JsonMap::new();
    let tools = occupancy_solids(occupancy);
    for (i, tool) in tools.iter().enumerate() {
        if let Some(cb) = progress.as_mut() {
            cb(&format!(
                "OCC original_distance cell {}/{} started",
                i + 1,
                tools.len()
            ));
        }
        let mut local = JsonMap::new();
        let value = distance(tool, other, Some(&mut local), required_clearance, deadline)?;
        if best.is_none_or(|b| value < b) {
            best = Some(value);
            chosen = local;
        }
    }
    let Some(best_val) = best else {
        return Err(SweepError::Sc(ScError::ValueError(
            "Empty interpolant occupancy has no distance".to_string(),
        )));
    };
    if let Some(w) = witness {
        for (k, v) in chosen {
            w.insert(k, v);
        }
    }
    Ok(best_val)
}

// py: lathe_cam/thread_sweep.py::occupancy_associated_gouge @ 0e857e6cfa1c
#[allow(clippy::too_many_arguments)]
pub fn occupancy_associated_gouge(
    original: &TopoDS_Shape,
    occupancy: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    mut progress: Option<&mut dyn FnMut(&str)>,
    contact_certificate: Option<&JsonMap<String, Value>>,
    volume_tol: f64,
) -> Result<f64, VolumeUnresolved> {
    let tools = occupancy_solids(occupancy);
    let mut total = 0.0_f64;
    for (i, tool) in tools.iter().enumerate() {
        if let Some(cb) = progress.as_mut() {
            cb(&format!(
                "OCC associated_gouge cell {}/{} started",
                i + 1,
                tools.len()
            ));
        }
        total += radial_model_common(
            original,
            tool,
            polygon,
            endpoints,
            contact_certificate,
            volume_tol,
        )?;
    }
    Ok(total)
}

// py: lathe_cam/thread_sweep.py::clip_occupancy @ 6561e8fb5387
pub fn clip_occupancy(
    occupancy: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    radial_padding_mm: f64,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<TopoDS_Shape> {
    // Tool-radial clip of each occupancy cell. Empty clips are dropped, not treated as zero gouge.
    let mut pieces: Vec<TopoDS_Shape> = Vec::new();
    let tools = occupancy_solids(occupancy);
    for (i, tool) in tools.iter().enumerate() {
        if let Some(cb) = progress.as_mut() {
            cb(&format!(
                "OCC occupancy_clip cell {}/{} started",
                i + 1,
                tools.len()
            ));
        }
        let clipped = radial_model(tool, polygon, endpoints, radial_padding_mm)?;
        if !shape_is_empty(Some(&clipped))? {
            pieces.push(clipped);
        }
    }
    if pieces.is_empty() {
        return Err(ScError::ValueError(
            "Interpolant occupancy has no material inside the tool radial bounds".to_string(),
        ));
    }
    if pieces.len() == 1 {
        Ok(pieces.remove(0))
    } else {
        _compound(&pieces)
    }
}

// py: lathe_cam/thread_sweep.py::_cells_entering_stock @ dce4bcf9467e
pub fn _cells_entering_stock(
    cells: &[TopoDS_Shape],
    stock: &TopoDS_Shape,
) -> ScResult<Vec<TopoDS_Shape>> {
    // Cells with a vertex strictly inside the stock.
    let mut classifier = BRepClass3d_SolidClassifier::new(stock)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut entering: Vec<TopoDS_Shape> = Vec::new();
    for cell in cells {
        let mut explorer = TopExp_Explorer::new(cell, TopAbs_VERTEX)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut inside = false;
        while explorer.More() {
            let cur = explorer
                .Current()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let vert = topods::Vertex(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let xyz = BRep_Tool::Pnt(&vert).map_err(|e| ScError::RuntimeError(e.to_string()))?;
            classifier
                .Perform(&gp_Pnt::new(xyz.X(), xyz.Y(), xyz.Z()), 1e-7)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            if classifier.State() == TopAbs_State::TopAbs_IN {
                inside = true;
                break;
            }
            explorer.Next();
        }
        if inside {
            entering.push(cell.clone());
        }
    }
    Ok(entering)
}

// py: lathe_cam/thread_sweep.py::cut_occupancy @ ffb15de3046d
pub fn cut_occupancy(
    stock: &TopoDS_Shape,
    occupancy: &TopoDS_Shape,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> Result<TopoDS_Shape, SweepError> {
    // Actual stock removal by bounded compounds of interpolant occupancy cells.
    let mut remaining = stock.clone();
    let tools = occupancy_solids(occupancy);
    if tools.is_empty() {
        return Err(SweepError::Sc(ScError::ValueError(
            "Empty interpolant occupancy cannot cut stock".to_string(),
        )));
    }
    let batch_size = 32usize;
    let batches: Vec<&[TopoDS_Shape]> = tools.chunks(batch_size).collect();
    for (i, batch) in batches.iter().enumerate() {
        let entering = _cells_entering_stock(batch, &remaining)?;
        if entering.is_empty() {
            if let Some(cb) = progress.as_mut() {
                cb(&format!(
                    "OCC stock_cut batch {}/{} skipped; no cell enters the stock",
                    i + 1,
                    batches.len()
                ));
            }
            continue;
        }
        if let Some(cb) = progress.as_mut() {
            cb(&format!(
                "OCC stock_cut batch {}/{} ({} cells) started",
                i + 1,
                batches.len(),
                entering.len()
            ));
        }
        let refs: Vec<&TopoDS_Shape> = entering.iter().collect();
        remaining = boolean_many_sweep("cut", &remaining, &refs)?;
    }
    Ok(remaining)
}

// py: lathe_cam/thread_sweep.py::_subdivisions @ a33b694be941
pub fn _subdivisions(angle: f64, step: f64) -> ScResult<usize> {
    // Executable decimal NC can reconstruct 360 degrees as 360 +/- a few
    // ulps. A floating-point ceiling must not change three chunks into four.
    // The error bound below still uses the actual angle / resulting count.
    Ok(py_ceil(angle.abs() / step - 1e-8)?.max(1) as usize)
}

// py: lathe_cam/thread_sweep.py::wire @ f17e302cf62a
pub fn wire(points: &[[f64; 3]]) -> ScResult<TopoDS_Wire> {
    let mut p = BRepBuilderAPI_MakePolygon::new();
    for &[x, y, z] in points {
        p.Add(&gp_Pnt::new(x, y, z))
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    p.Close()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    p.Wire().map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/thread_sweep.py::revolved_regions @ 6abe3f5b1690
pub fn revolved_regions(regions: &[Vec<Vec<(f64, f64)>>]) -> ScResult<TopoDS_Shape> {
    let mut result: Option<TopoDS_Shape> = None;
    let axis_dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &axis_dir);
    for f in regions {
        if f.len() != 1 {
            return Err(ScError::ValueError(
                "Preparation replay region with inner wires is not supported by threading stock import"
                    .to_string(),
            ));
        }
        let pts: Vec<[f64; 3]> = f[0].iter().map(|&(z, r)| [r, 0.0, z]).collect();
        let w = wire(&pts)?;
        let mut mk_face = BRepBuilderAPI_MakeFace::from_wire(&w, false)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let face = mk_face
            .Face()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut rev = BRepPrimAPI_MakeRevol::new(&face, &axis, 2.0 * PI, false)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let shape = rev
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        result = match result {
            None => Some(shape),
            Some(prev) => {
                let mut fuse = BRepAlgoAPI_Fuse::new(&prev, &shape)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                fuse.Build()
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                Some(
                    fuse.Shape()
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?,
                )
            }
        };
    }
    result.ok_or_else(|| ScError::ValueError("Empty preparation stock".to_string()))
}

// py: lathe_cam/thread_sweep.py::from_preparation @ 37d268fa1818
pub fn from_preparation(prep: &JsonMap<String, Value>) -> ScResult<TopoDS_Shape> {
    if !prep
        .get("simulation_eligible")
        .and_then(Value::as_bool)
        .unwrap_or(false)
    {
        return Err(ScError::ValueError(
            "Passing preparation replay required".to_string(),
        ));
    }
    let ir = prep
        .get("ir")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("ir".to_string()))?;
    let contract = prep
        .get("contract")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("contract".to_string()))?;
    let r = prep_replay(ir, contract, None)?;
    let prep_replay_map = prep
        .get("replay")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("replay".to_string()))?;
    let r_final = r
        .get("final_regions")
        .ok_or_else(|| ScError::KeyError("final_regions".to_string()))?;
    let expected_final = prep_replay_map
        .get("final_regions")
        .ok_or_else(|| ScError::KeyError("final_regions".to_string()))?;
    if !r.get("ok").and_then(Value::as_bool).unwrap_or(false)
        || digest(r_final) != digest(expected_final)
    {
        return Err(ScError::ValueError(
            "Preparation stock differs on independent replay".to_string(),
        ));
    }
    let regions = parse_regions_val(r_final)?;
    let stock = revolved_regions(&regions)?;
    let r_vol = val_f64(
        r.get("final_volume_mm3")
            .ok_or_else(|| ScError::KeyError("final_volume_mm3".to_string()))?,
    )?;
    if (_volume(&stock)? - r_vol).abs() > 1e-4 {
        return Err(ScError::ValueError(
            "Preparation stock revolution lost material".to_string(),
        ));
    }
    Ok(stock)
}

// py: lathe_cam/thread_sweep.py::from_preparation_nc @ 9c54842d3778
pub fn from_preparation_nc(prep: &JsonMap<String, Value>) -> ScResult<TopoDS_Shape> {
    // Reconstruct the incoming stock from executable preparation NC bytes.
    if !prep
        .get("teaching_nc_eligible")
        .and_then(Value::as_bool)
        .unwrap_or(false)
    {
        return Err(ScError::ValueError(
            "Verified preparation NC required for independent pipeline reconstruction".to_string(),
        ));
    }
    let nc = prep
        .get("nc")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("nc".to_string()))?;
    let contract = prep
        .get("contract")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("contract".to_string()))?;
    let prep_ir = prep
        .get("ir")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("ir".to_string()))?;
    let tools = prep_ir
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    let ir = prep_reconstruct(nc, contract, tools)?;
    if !prep_agreement(prep_ir, &ir) {
        return Err(ScError::ValueError(
            "Preparation NC differs from verified preparation motions".to_string(),
        ));
    }
    let r = prep_replay(&ir, contract, None)?;
    if !r.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        return Err(ScError::ValueError(
            "Preparation NC stock differs on independent replay".to_string(),
        ));
    }
    let r_final = r
        .get("final_regions")
        .ok_or_else(|| ScError::KeyError("final_regions".to_string()))?;
    let stock = revolved_regions(&parse_regions_val(r_final)?)?;
    let r_vol = val_f64(
        r.get("final_volume_mm3")
            .ok_or_else(|| ScError::KeyError("final_volume_mm3".to_string()))?,
    )?;
    if (_volume(&stock)? - r_vol).abs() > 1e-4 {
        return Err(ScError::ValueError(
            "Preparation NC stock revolution lost material".to_string(),
        ));
    }
    let expected_regions = prep
        .get("replay")
        .and_then(Value::as_object)
        .and_then(|m| m.get("final_regions"))
        .ok_or_else(|| ScError::KeyError("final_regions".to_string()))?;
    let expected_stock = revolved_regions(&parse_regions_val(expected_regions)?)?;
    let cmp = compare_stock(&stock, &expected_stock, 1e-4, false)?;
    if !cmp.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        return Err(ScError::ValueError(
            "Preparation NC stock differs from verified preparation stock".to_string(),
        ));
    }
    Ok(stock)
}

// py: lathe_cam/thread_sweep.py::frame_original @ 6b8fd8fab583
pub fn frame_original(
    geometry: &StepGeometry,
    v: &JsonMap<String, Value>,
) -> ScResult<TopoDS_Shape> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::TypeError("geometry.shape is None".to_string()))?;
    let axis = v
        .get("axis")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
    let orig = parse_pt3(
        axis.get("origin")
            .ok_or_else(|| ScError::KeyError("origin".to_string()))?,
    )?;
    let dir = parse_pt3(
        axis.get("direction")
            .ok_or_else(|| ScError::KeyError("direction".to_string()))?,
    )?;
    let u = parse_pt3(
        v.get("frame_u")
            .ok_or_else(|| ScError::KeyError("frame_u".to_string()))?,
    )?;
    let mut tr = gp_Trsf::new();
    let ax3 = gp_Ax3::new(
        &gp_Pnt::new(orig[0], orig[1], orig[2]),
        &gp_Dir::new(dir[0], dir[1], dir[2]).map_err(|e| ScError::RuntimeError(e.to_string()))?,
        &gp_Dir::new(u[0], u[1], u[2]).map_err(|e| ScError::RuntimeError(e.to_string()))?,
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    tr.SetTransformationFrom(&ax3)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut tf = BRepBuilderAPI_Transform::new(shape, &tr, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    tf.Shape().map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/thread_sweep.py::screw_sweep @ 57a020a4ba6e
pub fn screw_sweep(
    poly: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    step_deg: f64,
    max_span_deg: Option<f64>,
) -> ScResult<TopoDS_Shape> {
    let span = (b[2] - a[2]).abs();
    if let Some(limit) = max_span_deg {
        if span > limit + 1e-8 {
            return Err(ScError::ValueError(format!(
                "Thread sweep span {} deg exceeds limit {} deg before loft construction",
                fmt_g(span),
                fmt_g(limit),
            )));
        }
    }
    let n = _subdivisions(b[2] - a[2], step_deg)?;
    let mut loft = BRepOffsetAPI_ThruSections::new(true, true, 1e-7);
    loft.CheckCompatibility(false);
    for i in 0..=n {
        let t = (i as f64) / (n as f64);
        let z = a[0] + t * (b[0] - a[0]);
        let r = a[1] + t * (b[1] - a[1]);
        let angle = a[2] + t * (b[2] - a[2]);
        let theta = angle.to_radians();
        if poly.iter().any(|&(_dz, dr)| r + dr <= 0.0) {
            return Err(ScError::ValueError(
                "Tool crosses axis; unsupported signed-radius solid sweep".to_string(),
            ));
        }
        let pts: Vec<[f64; 3]> = poly
            .iter()
            .map(|&(dz, dr)| [(r + dr) * theta.cos(), (r + dr) * theta.sin(), z + dz])
            .collect();
        let w = wire(&pts)?;
        loft.AddWire(&w)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    loft.Build()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !loft.IsDone() {
        return Err(ScError::ValueError(
            "Thread sweep Boolean/loft invalid".to_string(),
        ));
    }
    let shape = loft
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?
        .IsValid()
    {
        return Err(ScError::ValueError(
            "Thread sweep Boolean/loft invalid".to_string(),
        ));
    }
    Ok(shape)
}

// py: lathe_cam/thread_sweep.py::envelope @ a49df9a0333f
pub fn envelope(poly: &[(f64, f64)], a: [f64; 3], b: [f64; 3]) -> ScResult<TopoDS_Shape> {
    // Conservative full-rotation box for rapid/infeed travel.
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut r_min = f64::INFINITY;
    let mut r_max = f64::NEG_INFINITY;
    for p in [a, b] {
        for &(z, r) in poly {
            z_min = z_min.min(p[0] + z);
            z_max = z_max.max(p[0] + z);
            r_min = r_min.min(p[1] + r);
            r_max = r_max.max(p[1] + r);
        }
    }
    if r_min <= 0.0 {
        return Err(ScError::ValueError(
            "Rapid tool envelope crosses spindle axis".to_string(),
        ));
    }
    revolved_regions(&[vec![vec![
        (z_min, r_min),
        (z_max, r_min),
        (z_max, r_max),
        (z_min, r_max),
    ]]])
}

// py: lathe_cam/thread_sweep.py::common_volume @ 497162f13108
pub fn common_volume(a: &TopoDS_Shape, b: &TopoDS_Shape) -> ScResult<f64> {
    let op = boolean_op("common", a, &[b], true, true, None)?;
    Ok(require_resolved_volume(&op, "common")?)
}

fn common_volume_sweep(a: &TopoDS_Shape, b: &TopoDS_Shape) -> Result<f64, SweepError> {
    let op = boolean_op("common", a, &[b], true, true, None)?;
    Ok(require_resolved_volume(&op, "common")?)
}

// py: lathe_cam/thread_sweep.py::region_leftover_volume @ 6deb2d3be793
pub fn region_leftover_volume(
    stock: &TopoDS_Shape,
    original: &TopoDS_Shape,
    region: &TopoDS_Shape,
    label: &str,
) -> Result<f64, SweepError> {
    // Owned leftover as (stock ∩ region) − (original ∩ region).
    let owned_stock = boolean_many_sweep("common", stock, &[region])?;
    let owned_original = boolean_many_sweep("common", original, &[region])?;
    let leftover = boolean_many_sweep("cut", &owned_stock, &[&owned_original])?;
    Ok(established_abs_volume(Some(&leftover), label)?)
}

pub struct ProtectedWindow {
    pub original: TopoDS_Shape,
    pub width: f64,
    pub cache: BTreeMap<(PyFloat, PyFloat), Option<TopoDS_Shape>>,
    pub radius: f64,
}

impl ProtectedWindow {
    // py: lathe_cam/thread_sweep.py::ProtectedWindow.__init__ @ 6bc305187815
    pub fn __init__(original: &TopoDS_Shape, width: f64) -> ScResult<Self> {
        if !width.is_finite() || width <= 0.0 {
            return Err(ScError::ValueError(
                "Invalid protected-window width".to_string(),
            ));
        }
        let b = _bounds(original)?;
        let radius = sc_py::py_hypot(b.0.abs().max(b.3.abs()), b.1.abs().max(b.4.abs())) + 1.0;
        Ok(Self {
            original: original.clone(),
            width,
            cache: BTreeMap::new(),
            radius,
        })
    }

    // py: lathe_cam/thread_sweep.py::ProtectedWindow.get @ 50a6c77d890a
    pub fn get(&mut self, cutter: &TopoDS_Shape, clearance: f64) -> ScResult<Option<TopoDS_Shape>> {
        let b = _bounds(cutter)?;
        let pad = clearance + 1e-4;
        let lo = (py_floor((b.2 - pad) / self.width)? as f64) * self.width;
        let hi = (py_ceil((b.5 + pad) / self.width)? as f64) * self.width;
        let key = (PyFloat(lo), PyFloat(hi));
        if !self.cache.contains_key(&key) {
            // Quantizing onto the measured lead can place a cap on a helical
            // vertex. OCC then acquires a self-intersection. Extending both
            // caps keeps every face the cutter can reach and moves the cut
            // off that vertex. A failed clip is not an empty window.
            let cyl = _cylinder(self.radius, lo - 0.05, hi + 0.05)?;
            let shape = _boolean("common", &self.original, &cyl)?;
            let has_face = TopExp_Explorer::new(&shape, TopAbs_FACE)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?
                .More();
            self.cache
                .insert(key, if has_face { Some(shape) } else { None });
        }
        Ok(self.cache.get(&key).cloned().flatten())
    }
}

// py: lathe_cam/thread_sweep.py::compare_stock @ 289ff307ae5e
pub fn compare_stock(
    stock: &TopoDS_Shape,
    original: &TopoDS_Shape,
    volume_tol: f64,
    shared_comparisons: bool,
) -> ScResult<JsonMap<String, Value>> {
    // Bidirectional whole-solid comparison, independent of planner coverage.
    let (excess, missing) = if shared_comparisons {
        let diff = differences::<fn(&str, &mut dyn FnMut() -> ScResult<()>) -> ScResult<()>>(
            stock, original, None, false,
        )?;
        match diff {
            DifferencesResult::Both(extra, lost) => (_volume(&extra)?, _volume(&lost)?),
            DifferencesResult::RightOnly(_) => unreachable!(),
        }
    } else {
        (
            _volume(&_cut(stock, original)?)?,
            _volume(&_cut(original, stock)?)?,
        )
    };
    let mut out = JsonMap::new();
    out.insert(
        "ok".to_string(),
        Value::Bool(excess <= volume_tol && missing <= volume_tol),
    );
    out.insert("excess_mm3".to_string(), Value::from(excess));
    out.insert("missing_mm3".to_string(), Value::from(missing));
    out.insert("volume_limit_mm3".to_string(), Value::from(volume_tol));
    out.insert(
        "scope".to_string(),
        Value::String(
            "Whole original STEP versus accumulated nominal OCC stock; not manufacturing conformity"
                .to_string(),
        ),
    );
    Ok(out)
}

// py: lathe_cam/thread_sweep.py::thread_completion_region @ 57cc1936ac92
pub fn thread_completion_region(
    ir: &JsonMap<String, Value>,
    stock: &TopoDS_Shape,
) -> ScResult<(TopoDS_Shape, TopoDS_Shape, JsonMap<String, Value>)> {
    // Material region owned by this thread operation, excluding later work.
    let parameters = ir
        .get("parameters")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("parameters".to_string()))?;
    let side = parameters
        .get("side")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("side".to_string()))?;
    let ext = parameters
        .get("axial_extent_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?;
    if ext.len() != 2 {
        return Err(ScError::ValueError("invalid axial_extent_mm".to_string()));
    }
    let low = val_f64(&ext[0])?;
    let high = val_f64(&ext[1])?;
    let bounds = _bounds(stock)?;
    let outer = sc_py::py_hypot(
        bounds.0.abs().max(bounds.3.abs()),
        bounds.1.abs().max(bounds.4.abs()),
    ) + 1.0;
    let axial = _cylinder(outer, low, high)?;
    let mut required_low = low;
    let mut required_high = high;
    let passes = ir
        .get("passes")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let all_sync = !passes.is_empty()
        && passes.iter().all(|p| {
            p.as_object()
                .and_then(|m| m.get("entry_mode"))
                .and_then(Value::as_str)
                == Some("synchronized")
        });
    if side == "external" && all_sync {
        let prof = parse_poly_pairs(
            ir.get("tool")
                .and_then(Value::as_object)
                .and_then(|t| t.get("profile_zr_mm"))
                .ok_or_else(|| ScError::KeyError("profile_zr_mm".to_string()))?,
        )?;
        let half = prof.iter().map(|&(z, _r)| z.abs()).fold(0.0_f64, f64::max);
        let mut max_p1 = f64::NEG_INFINITY;
        let mut min_p2 = f64::INFINITY;
        for p_val in &passes {
            let pts = p_val
                .as_object()
                .and_then(|m| m.get("points"))
                .and_then(Value::as_array)
                .ok_or_else(|| ScError::KeyError("points".to_string()))?;
            let p1 = parse_pt3(&pts[1])?;
            let p2 = parse_pt3(&pts[2])?;
            max_p1 = max_p1.max(p1[0] + half);
            min_p2 = min_p2.min(p2[0] - half);
        }
        required_low = low.max(max_p1);
        required_high = high.min(min_p2);
        if required_high <= required_low {
            return Err(ScError::ValueError(
                "No full-depth axial interval remains after synchronized entry/pullout reserves"
                    .to_string(),
            ));
        }
    }
    let required_axial = _cylinder(outer, required_low, required_high)?;
    let (owned, radial_scope, deferred_scope) = if side == "external" {
        let root = val_f64(
            parameters
                .get("minor_diameter_mm")
                .ok_or_else(|| ScError::KeyError("minor_diameter_mm".to_string()))?,
        )? / 2.0;
        let owned = _cut(
            &required_axial,
            &_cylinder(root, required_low - 1.0, required_high + 1.0)?,
        )?;
        (owned, [root, outer], [0.0, root])
    } else if side == "internal" {
        let crest = val_f64(
            parameters
                .get("major_diameter_mm")
                .ok_or_else(|| ScError::KeyError("major_diameter_mm".to_string()))?,
        )? / 2.0;
        let owned = _boolean(
            "common",
            &required_axial,
            &_cylinder(crest, required_low - 1.0, required_high + 1.0)?,
        )?;
        (owned, [0.0, crest], [crest, outer])
    } else {
        return Err(ScError::ValueError("Unresolved thread side".to_string()));
    };
    let mut scope = JsonMap::new();
    scope.insert("side".to_string(), Value::String(side.to_string()));
    scope.insert(
        "axial_extent_mm".to_string(),
        Value::Array(vec![Value::from(low), Value::from(high)]),
    );
    scope.insert(
        "modeled_axial_extent_mm".to_string(),
        Value::Array(vec![Value::from(low), Value::from(high)]),
    );
    scope.insert(
        "required_axial_scope_mm".to_string(),
        Value::Array(vec![Value::from(required_low), Value::from(required_high)]),
    );
    scope.insert(
        "required_radial_scope_mm".to_string(),
        Value::Array(vec![
            Value::from(radial_scope[0]),
            Value::from(radial_scope[1]),
        ]),
    );
    scope.insert(
        "deferred_radial_scope_mm".to_string(),
        Value::Array(vec![
            Value::from(deferred_scope[0]),
            Value::from(deferred_scope[1]),
        ]),
    );
    Ok((owned, axial, scope))
}

// py: lathe_cam/thread_sweep.py::sweep_error_bound_breakdown @ 129067df537d
pub fn sweep_error_bound_breakdown(
    poly: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    step_deg: f64,
) -> ScResult<JsonMap<String, Value>> {
    // Chord interpolant bound; quadratic in angular step, not a cutter dimension.
    let construction = 1e-7_f64;
    let theta = (b[2] - a[2]).to_radians().abs();
    let radius = [a, b]
        .iter()
        .flat_map(|p| poly.iter().map(move |&(_z, r)| (p[1] + r).abs()))
        .fold(0.0_f64, f64::max);
    let formula = "(rmax + 2|dr/dtheta|) * (Delta theta / n)^2 / 8 + 1e-7";
    if theta == 0.0 {
        let mut out = JsonMap::new();
        out.insert("error_bound_mm".to_string(), Value::from(construction));
        out.insert("span_rad".to_string(), Value::from(0.0));
        out.insert("subdivisions".to_string(), Value::from(1_i64));
        out.insert("section_count".to_string(), Value::from(2_i64));
        out.insert("rmax_mm".to_string(), Value::from(radius));
        out.insert("dr_dtheta_mm_per_rad".to_string(), Value::from(0.0));
        out.insert("chord_term_mm".to_string(), Value::from(0.0));
        out.insert(
            "loft_construction_tol_mm".to_string(),
            Value::from(construction),
        );
        out.insert("formula".to_string(), Value::String(formula.to_string()));
        out.insert("scales_linearly_with_step".to_string(), Value::Bool(false));
        out.insert("nominal_step_deg".to_string(), Value::from(step_deg));
        out.insert("actual_step_deg".to_string(), Value::from(0.0));
        return Ok(out);
    }
    let n = _subdivisions(b[2] - a[2], step_deg)?;
    let dr_dtheta = (b[1] - a[1]).abs() / theta;
    let chord = (radius + 2.0 * dr_dtheta) * (theta / (n as f64)).powi(2) / 8.0;
    let mut out = JsonMap::new();
    out.insert(
        "error_bound_mm".to_string(),
        Value::from(chord + construction),
    );
    out.insert("span_rad".to_string(), Value::from(theta));
    out.insert("subdivisions".to_string(), Value::from(n as i64));
    out.insert("section_count".to_string(), Value::from((n + 1) as i64));
    out.insert("rmax_mm".to_string(), Value::from(radius));
    out.insert("dr_dtheta_mm_per_rad".to_string(), Value::from(dr_dtheta));
    out.insert("chord_term_mm".to_string(), Value::from(chord));
    out.insert(
        "loft_construction_tol_mm".to_string(),
        Value::from(construction),
    );
    out.insert("formula".to_string(), Value::String(formula.to_string()));
    out.insert("scales_linearly_with_step".to_string(), Value::Bool(false));
    out.insert("nominal_step_deg".to_string(), Value::from(step_deg));
    out.insert(
        "actual_step_deg".to_string(),
        Value::from((b[2] - a[2]).abs() / (n as f64)),
    );
    Ok(out)
}

// py: lathe_cam/thread_sweep.py::sweep_error_bound @ b7742ae758ac
pub fn sweep_error_bound(
    poly: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    step_deg: f64,
) -> ScResult<f64> {
    let bd = sweep_error_bound_breakdown(poly, a, b, step_deg)?;
    Ok(bd
        .get("error_bound_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0))
}

// py: lathe_cam/thread_sweep.py::box_gap @ 89f6bb486d88
pub fn box_gap(a: &TopoDS_Shape, b: &TopoDS_Shape) -> ScResult<f64> {
    // Lower bound on distance from OCC boxes of the trimmed shapes.
    let at = _bounds(a)?;
    let bt = _bounds(b)?;
    let aa = [at.0, at.1, at.2, at.3, at.4, at.5];
    let bb = [bt.0, bt.1, bt.2, bt.3, bt.4, bt.5];
    let mut sum_sq = 0.0_f64;
    for i in 0..3 {
        let d = (0.0_f64).max(aa[i] - bb[i + 3]).max(bb[i] - aa[i + 3]);
        sum_sq += d * d;
    }
    Ok(sum_sq.sqrt())
}

// py: lathe_cam/thread_sweep.py::_faces @ ef8d021c83a9
pub fn _faces(shape: &TopoDS_Shape) -> ScResult<Vec<TopoDS_Face>> {
    let mut faces: Vec<TopoDS_Face> = Vec::new();
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_FACE)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    while explorer.More() {
        let cur = explorer
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        faces.push(topods::Face(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?);
        explorer.Next();
    }
    Ok(faces)
}

// py: lathe_cam/thread_sweep.py::_compound @ 2337484ee64b
pub fn _compound(shapes: &[TopoDS_Shape]) -> ScResult<TopoDS_Shape> {
    let mut compound = TopoDS_Compound::new();
    let builder = BRep_Builder::new();
    builder
        .MakeCompound(&mut compound)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    for shape in shapes {
        builder
            .Add(&mut compound, shape)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    Ok(compound)
}

// py: lathe_cam/thread_sweep.py::_exact_distance @ 347f0a74a8eb
pub fn _exact_distance(
    a: &TopoDS_Shape,
    b: &TopoDS_Shape,
    witness: Option<&mut JsonMap<String, Value>>,
) -> ScResult<f64> {
    let mut check = BRepExtrema_DistShapeShape::empty();
    check.LoadS1(a);
    check.LoadS2(b);
    check.SetMultiThread(true);
    check
        .Perform()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !check.IsDone() {
        return Err(ScError::ValueError("OCC distance check failed".to_string()));
    }
    if let Some(w) = witness {
        if check.NbSolution() > 0 {
            let p1 = check
                .PointOnShape1(1)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let p2 = check
                .PointOnShape2(1)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            w.insert(
                "cutter_point_mm".to_string(),
                Value::Array(vec![
                    Value::from(p1.X()),
                    Value::from(p1.Y()),
                    Value::from(p1.Z()),
                ]),
            );
            w.insert(
                "target_point_mm".to_string(),
                Value::Array(vec![
                    Value::from(p2.X()),
                    Value::from(p2.Y()),
                    Value::from(p2.Z()),
                ]),
            );
        }
    }
    check
        .Value()
        .map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/thread_sweep.py::distance @ f1da8b418e1d
pub fn distance(
    a: &TopoDS_Shape,
    b: &TopoDS_Shape,
    witness: Option<&mut JsonMap<String, Value>>,
    required_clearance: Option<f64>,
    deadline: Option<MonotonicDeadline>,
) -> Result<f64, SweepError> {
    // Minimum boundary distance, with conservative box rejection.
    let boundary = |shape: &TopoDS_Shape| -> ScResult<TopoDS_Shape> {
        let faces = TopExp_Explorer::new(shape, TopAbs_FACE)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !faces.More() {
            return Ok(shape.clone());
        }
        _compound(&_faces(shape)?)
    };
    let timed_out = |unresolved: Value| -> SweepError {
        let mut details = JsonMap::new();
        details.insert(
            "last_check".to_string(),
            Value::String("original_distance".to_string()),
        );
        details.insert("unresolved".to_string(), unresolved);
        SweepError::Timeout(VerificationTimeout::__init__(
            "Distance check exceeded its native budget before extrema",
            Some(details),
        ))
    };
    if let Some(dl) = deadline {
        if time_expired(dl) {
            return Err(timed_out(Value::String("all faces".to_string())));
        }
    }
    let overall = box_gap(a, b)?;
    if let Some(req) = required_clearance {
        if overall > req + 1e-7 {
            return Ok(overall);
        }
    }
    let targets = _faces(b)?;
    if targets.is_empty() {
        if let Some(dl) = deadline {
            if time_expired(dl) {
                return Err(timed_out(Value::String("boundary extrema".to_string())));
            }
        }
        return Ok(_exact_distance(&boundary(a)?, &boundary(b)?, witness)?);
    }
    let mut candidates: Vec<TopoDS_Face> = Vec::new();
    let mut separated: Vec<f64> = Vec::new();
    for face in targets.iter() {
        if let Some(dl) = deadline {
            if time_expired(dl) {
                let mut u = JsonMap::new();
                u.insert(
                    "unresolved_faces".to_string(),
                    Value::from((targets.len() - candidates.len() - separated.len()) as i64),
                );
                u.insert(
                    "candidate_faces".to_string(),
                    Value::from(candidates.len() as i64),
                );
                u.insert(
                    "box_separated_faces".to_string(),
                    Value::from(separated.len() as i64),
                );
                return Err(timed_out(Value::Object(u)));
            }
        }
        let gap = box_gap(a, face)?;
        if required_clearance.is_some_and(|req| gap > req + 1e-7) {
            separated.push(gap);
        } else {
            candidates.push(face.clone());
        }
    }
    if candidates.is_empty() {
        return Ok(separated.into_iter().reduce(f64::min).unwrap_or(overall));
    }
    if let Some(dl) = deadline {
        if time_expired(dl) {
            let mut u = JsonMap::new();
            u.insert(
                "unresolved_faces".to_string(),
                Value::from(candidates.len() as i64),
            );
            return Err(timed_out(Value::Object(u)));
        }
    }
    let target_shape = if candidates.len() > 1 {
        _compound(&candidates)?
    } else {
        candidates.remove(0)
    };
    let value = _exact_distance(&boundary(a)?, &target_shape, witness)?;
    if !separated.is_empty() {
        let min_sep = separated.into_iter().reduce(f64::min).unwrap_or(value);
        return Ok(value.min(min_sep));
    }
    Ok(value)
}

// py: lathe_cam/thread_sweep.py::time_expired @ 0fd1b62abf32
pub fn time_expired(deadline: MonotonicDeadline) -> bool {
    deadline.is_expired()
}

// py: lathe_cam/thread_sweep.py::annular_bounds @ 2abbc69dbd4c
pub fn annular_bounds(shape: &TopoDS_Shape) -> ScResult<Option<(f64, f64)>> {
    // Recognize an exact coaxial annulus for a conservative distance shortcut.
    let mut radii: Vec<f64> = Vec::new();
    let mut faces = TopExp_Explorer::new(shape, TopAbs_FACE)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    while faces.More() {
        let cur = faces
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let surface =
            BRepAdaptor_Surface::new(&face).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        match surface.GetType() {
            GeomAbs_SurfaceType::GeomAbs_Cylinder => {
                let c = surface
                    .Cylinder()
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                let axis = c.Axis();
                if axis.Direction().Z().abs() < 1.0 - 1e-9
                    || axis.Location().X().abs() + axis.Location().Y().abs() > 1e-8
                {
                    return Ok(None);
                }
                radii.push(c.Radius());
            }
            GeomAbs_SurfaceType::GeomAbs_Plane => {
                let pln = surface
                    .Plane()
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                if pln.Axis().Direction().Z().abs() < 1.0 - 1e-9 {
                    return Ok(None);
                }
            }
            _ => return Ok(None),
        }
        faces.Next();
    }
    if radii.len() != 1 && radii.len() != 2 {
        return Ok(None);
    }
    let lo = if radii.len() == 1 {
        0.0
    } else {
        radii.iter().copied().fold(f64::INFINITY, f64::min)
    };
    let hi = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let b = _bounds(shape)?;
    let expected = PI * (hi * hi - lo * lo) * (b.5 - b.2);
    if (expected - _volume(shape)?).abs() > (1e-4_f64).max(expected * 1e-6) {
        return Ok(None);
    }
    Ok(Some((lo, hi)))
}

// py: lathe_cam/thread_sweep.py::radial_envelope @ 77185b77194e
pub fn radial_envelope(shape: &TopoDS_Shape) -> ScResult<(f64, f64)> {
    // Conservative radial enclosure for arbitrary original/remaining solids.
    if let Some(simple) = annular_bounds(shape)? {
        return Ok(simple);
    }
    let b = _bounds(shape)?;
    let mut mk_axis = BRepBuilderAPI_MakeEdge::from_pnts(
        &gp_Pnt::new(0.0, 0.0, b.2 - 1.0),
        &gp_Pnt::new(0.0, 0.0, b.5 + 1.0),
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let axis = mk_axis
        .Edge()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let inner = (0.0_f64).max(distance(shape, &axis, None, None, None)? - 1e-6);
    let outer = sc_py::py_hypot(b.0.abs().max(b.3.abs()), b.1.abs().max(b.4.abs()));
    Ok((inner, outer))
}

// py: lathe_cam/thread_sweep.py::validate @ b037aca0fbc8
pub fn validate(ir: &JsonMap<String, Value>) -> ScResult<()> {
    let v = ir
        .get("parameters")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("parameters".to_string()))?;
    let lead = val_f64(
        v.get("lead_mm")
            .ok_or_else(|| ScError::KeyError("lead_mm".to_string()))?,
    )?;
    let side = v.get("side").and_then(Value::as_str).unwrap_or("");
    let handedness = v.get("handedness").and_then(Value::as_str).unwrap_or("");
    let signed = lead * if handedness == "right" { 1.0 } else { -1.0 };
    let axial_val = v.get("axial_direction");
    let axial: i64 = match axial_val {
        None => 1,
        Some(av) if !av.is_boolean() => av
            .as_i64()
            .ok_or_else(|| ScError::ValueError("Invalid axial thread direction".to_string()))?,
        _ => {
            return Err(ScError::ValueError(
                "Invalid axial thread direction".to_string(),
            ))
        }
    };
    if axial != -1 && axial != 1 {
        return Err(ScError::ValueError(
            "Invalid axial thread direction".to_string(),
        ));
    }
    if (side != "internal" && side != "external") || (handedness != "right" && handedness != "left")
    {
        return Err(ScError::ValueError(
            "Unresolved thread side or hand".to_string(),
        ));
    }
    let starts_val = v
        .get("starts")
        .ok_or_else(|| ScError::KeyError("starts".to_string()))?;
    let starts = if starts_val.is_boolean() {
        -1
    } else {
        starts_val.as_i64().unwrap_or(-1)
    };
    let pitch = val_f64(
        v.get("pitch_mm")
            .ok_or_else(|| ScError::KeyError("pitch_mm".to_string()))?,
    )?;
    if starts <= 0 || !lead.is_finite() || lead <= 0.0 || !pitch.is_finite() || pitch <= 0.0 {
        return Err(ScError::ValueError(
            "Invalid thread lead, pitch or starts".to_string(),
        ));
    }
    let passes = ir
        .get("passes")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("passes".to_string()))?;
    if passes.is_empty() || passes.len() > 256 {
        return Err(ScError::ValueError(
            "Thread pass work budget exceeded".to_string(),
        ));
    }
    if (lead - pitch * (starts as f64)).abs() > 0.005 {
        return Err(ScError::ValueError(
            "Pitch versus lead/start mismatch".to_string(),
        ));
    }
    let phase_z = val_f64(
        v.get("phase_z_mm")
            .ok_or_else(|| ScError::KeyError("phase_z_mm".to_string()))?,
    )?;
    let mut previous: BTreeMap<i64, (i64, f64)> = BTreeMap::new();
    for p_val in passes {
        let p = p_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("pass must be dict".to_string()))?;
        let start_index = val_i64(
            p.get("start_index")
                .ok_or_else(|| ScError::KeyError("start_index".to_string()))?,
        )?;
        if start_index < 0 || start_index >= starts {
            return Err(ScError::ValueError("Invalid start index".to_string()));
        }
        let p_signed = val_f64(
            p.get("signed_lead_mm")
                .ok_or_else(|| ScError::KeyError("signed_lead_mm".to_string()))?,
        )?;
        let p_lead = val_f64(
            p.get("lead_mm")
                .ok_or_else(|| ScError::KeyError("lead_mm".to_string()))?,
        )?;
        if (p_signed - signed).abs() > 1e-7 || (p_lead - lead).abs() > 1e-7 {
            return Err(ScError::ValueError("Wrong lead/handedness".to_string()));
        }
        let pts_arr = p
            .get("points")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("points".to_string()))?;
        let mut pts: Vec<[f64; 3]> = Vec::with_capacity(pts_arr.len());
        for pt_v in pts_arr {
            let pt = parse_pt3(pt_v)?;
            pts.push(pt);
        }
        if pts.len() == 4 && (pts[3][2] - pts[0][2]).abs() > 72000.0 {
            return Err(ScError::ValueError(
                "Thread angular travel exceeds replay work budget".to_string(),
            ));
        }
        let ret_matches = p
            .get("return_point")
            .and_then(|rv| parse_pt3(rv).ok())
            .is_some_and(|rp| !pts.is_empty() && rp == pts[0]);
        if !ret_matches {
            return Err(ScError::ValueError(
                "Missing safe return to pass entry".to_string(),
            ));
        }
        if pts.len() != 4 || pts.iter().any(|pt| pt.iter().any(|x| !x.is_finite())) {
            return Err(ScError::ValueError(
                "Invalid synchronized motion".to_string(),
            ));
        }
        let entry_mode = p
            .get("entry_mode")
            .and_then(Value::as_str)
            .unwrap_or("rapid");
        if entry_mode != "rapid" && entry_mode != "synchronized" {
            return Err(ScError::ValueError("Invalid entry mode".to_string()));
        }
        if entry_mode == "rapid"
            && ((pts[0][0] - pts[1][0]).abs() > 1e-8 || (pts[0][2] - pts[1][2]).abs() > 1e-8)
        {
            return Err(ScError::ValueError("Invalid infeed".to_string()));
        }
        let phase = phase_z + (start_index as f64) * pitch;
        for a in &pts {
            if (a[0] - signed * a[2] / 360.0 - phase).abs() > 1e-5 {
                return Err(ScError::ValueError(
                    "Phase discontinuity between passes".to_string(),
                ));
            }
        }
        let feed_points = if entry_mode == "synchronized" {
            &pts[..]
        } else {
            &pts[1..]
        };
        for pair in feed_points.windows(2) {
            let a = pair[0];
            let b = pair[1];
            if ((b[0] - a[0]) - signed * (b[2] - a[2]) / 360.0).abs() > 1e-5
                || (axial as f64) * (b[0] - a[0]) <= 0.0
            {
                return Err(ScError::ValueError("Unsynchronized motion".to_string()));
            }
        }
        let pass_index = val_i64(
            p.get("pass_index")
                .ok_or_else(|| ScError::KeyError("pass_index".to_string()))?,
        )?;
        let old = previous.get(&start_index).copied();
        let expected_pi = match old {
            None => 0,
            Some((prev_pi, _)) => prev_pi + 1,
        };
        if pass_index != expected_pi {
            return Err(ScError::ValueError("Unordered thread passes".to_string()));
        }
        let sign = if side == "external" { 1.0 } else { -1.0 };
        if let Some((_, prev_r)) = old {
            if sign * (pts[1][1] - prev_r) >= 0.0 {
                return Err(ScError::ValueError(
                    "Nonprogressive radial depth".to_string(),
                ));
            }
        }
        previous.insert(start_index, (pass_index, pts[1][1]));
    }
    let expected_starts: BTreeSet<i64> = (0..starts).collect();
    let actual_starts: BTreeSet<i64> = previous.keys().copied().collect();
    if actual_starts != expected_starts {
        return Err(ScError::ValueError("Missing thread starts".to_string()));
    }
    Ok(())
}

pub struct MeasureState<'a> {
    pub timings: &'a mut JsonMap<String, Value>,
    pub call_counts: Option<&'a mut JsonMap<String, Value>>,
    pub native_limit: f64,
    pub attempt_deadline: f64,
    pub location: &'a JsonMap<String, Value>,
    pub current_check: Option<&'a mut Option<String>>,
    pub timeout_context: Option<&'a JsonMap<String, Value>>,
}

impl<'a> MeasureState<'a> {
    fn run<T, F>(
        &mut self,
        name: &str,
        progress: &mut Option<&mut dyn FnMut(&str)>,
        f: F,
    ) -> Result<T, SweepError>
    where
        F: FnOnce(Option<&mut dyn FnMut(&str)>, MonotonicDeadline) -> Result<T, SweepError>,
    {
        if let Some(ref mut cur) = self.current_check {
            **cur = Some(name.to_string());
        }
        if unix_now_seconds() >= self.attempt_deadline {
            let mut details = if let Some(ctx) = self.timeout_context {
                ctx.clone()
            } else {
                let mut d = JsonMap::new();
                d.insert(
                    "remaining_cuts".to_string(),
                    Value::String("unverified".to_string()),
                );
                d.insert(
                    "timeout_means".to_string(),
                    Value::String("incomplete".to_string()),
                );
                d.insert(
                    "worker_budget_seconds".to_string(),
                    Value::from(self.native_limit),
                );
                for (k, v) in self.location {
                    d.insert(k.clone(), v.clone());
                }
                d
            };
            details.insert("last_check".to_string(), Value::String(name.to_string()));
            if self.timeout_context.is_some() {
                details.insert(
                    "unresolved".to_string(),
                    Value::String("attempt budget".to_string()),
                );
            }
            return Err(SweepError::Timeout(VerificationTimeout::__init__(
                "Verification exceeded the bounded overall attempt budget",
                Some(details),
            )));
        }
        if let Some(cb) = progress.as_mut() {
            cb(&format!("OCC {name} started"));
        }
        if let Some(ref mut counts) = self.call_counts {
            let prev = counts.get(name).and_then(Value::as_i64).unwrap_or(0);
            counts.insert(name.to_string(), Value::from(prev + 1));
        }
        let started = MonotonicTimer::now();
        let call_deadline = MonotonicDeadline::after_secs_f64(self.native_limit);
        let p_reborrow = progress
            .as_mut()
            .map(|cb| &mut **cb as &mut dyn FnMut(&str));
        let res = f(p_reborrow, call_deadline);
        let elapsed = started.elapsed().as_secs_f64();
        let prev_t = self
            .timings
            .get(name)
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        self.timings
            .insert(name.to_string(), Value::from(prev_t + elapsed));
        match &res {
            Err(SweepError::Timeout(_)) => {
                if let Some(cb) = progress.as_mut() {
                    cb(&format!("OCC {name} unresolved after {elapsed:.3}s"));
                }
            }
            _ => {
                if let Some(cb) = progress.as_mut() {
                    cb(&format!("OCC {name} completed in {elapsed:.3}s"));
                }
            }
        }
        res
    }
}

fn volume_unresolved_map(exc: &VolumeUnresolved) -> Value {
    let mut m = JsonMap::new();
    m.insert(
        "reasons".to_string(),
        Value::Array(exc.reasons.iter().cloned().map(Value::String).collect()),
    );
    m.insert(
        "alerts".to_string(),
        Value::Array(exc.alerts.iter().cloned().map(Value::String).collect()),
    );
    m.insert(
        "volume".to_string(),
        exc.volume.clone().map(Value::Object).unwrap_or(Value::Null),
    );
    Value::Object(m)
}

// py: lathe_cam/thread_sweep.py::evaluate_segment_contact @ bd91f8e358ef
#[allow(clippy::too_many_arguments)]
pub fn evaluate_segment_contact(
    original: &TopoDS_Shape,
    cutter: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    ends: [[f64; 3]; 2],
    mut bound: f64,
    mut angular_step: f64,
    protected: Option<&TopoDS_Shape>,
    target_annulus: Option<(f64, f64)>,
    fixtures: &[TopoDS_Shape],
    profile_error: f64,
    volume_tol: f64,
    remaining_loss_budget: Option<f64>,
    finishing_pass: bool,
    mut progress: Option<&mut dyn FnMut(&str)>,
    measured: Option<&mut MeasureState<'_>>,
    diagnostics: bool,
    tool_basis: &str,
    location: Option<&JsonMap<String, Value>>,
) -> Result<SegmentDecision, SweepError> {
    // Production cutter-to-original decision for one helical segment.
    let loc = location.cloned().unwrap_or_default();
    let remaining_loss_budget = remaining_loss_budget.unwrap_or(volume_tol);
    let mut local_timings = JsonMap::new();
    let mut meas_owned = match measured {
        Some(m) => MeasureState {
            timings: m.timings,
            call_counts: m.call_counts.as_deref_mut(),
            native_limit: m.native_limit,
            attempt_deadline: m.attempt_deadline,
            location: &loc,
            current_check: m.current_check.as_deref_mut(),
            timeout_context: m.timeout_context,
        },
        None => MeasureState {
            timings: &mut local_timings,
            call_counts: None,
            native_limit: env_native_limit(),
            attempt_deadline: env_attempt_deadline(),
            location: &loc,
            current_check: None,
            timeout_context: None,
        },
    };
    let meas = &mut meas_owned;
    let location = &loc;
    let progress = &mut progress;
    let pack = |verdict: &str,
                timings: &JsonMap<String, Value>,
                angular_step: f64,
                bound: f64,
                extra: JsonMap<String, Value>,
                continuous_cutter: Option<TopoDS_Shape>,
                cutter: Option<TopoDS_Shape>,
                removal_cutter: Option<TopoDS_Shape>,
                vol_unres: Option<VolumeUnresolved>|
     -> SegmentDecision {
        let mut payload = JsonMap::new();
        payload.insert("verdict".to_string(), Value::String(verdict.to_string()));
        payload.insert(
            "finished_thread_geometry_verified".to_string(),
            Value::Bool(false),
        );
        payload.insert("whole_operation_verified".to_string(), Value::Bool(false));
        payload.insert(
            "contact_association_revision".to_string(),
            Value::String(ASSOCIATION_SEMANTICS.to_string()),
        );
        payload.insert(
            "timings_seconds".to_string(),
            Value::Object(timings.clone()),
        );
        payload.insert("angular_step_deg".to_string(), Value::from(angular_step));
        payload.insert("error_bound_mm".to_string(), Value::from(bound));
        payload.insert(
            "stock_removal".to_string(),
            Value::String("not_evaluated".to_string()),
        );
        payload.insert(
            "intended_contact_established".to_string(),
            Value::Bool(false),
        );
        for (k, v) in location {
            payload.insert(k.clone(), v.clone());
        }
        for (k, v) in extra {
            payload.insert(k, v);
        }
        SegmentDecision {
            data: payload,
            continuous_cutter,
            cutter,
            removal_cutter,
            volume_unresolved: vol_unres,
        }
    };

    // Clearance starts unmeasured. A default 0 would skip intended contact and
    // treat an inconclusive gap as a coarse-sweep intersection.
    let mut margin: Option<f64> = None;
    if let Some((ta_lo, ta_hi)) = target_annulus {
        let mut min_r = f64::INFINITY;
        let mut max_r = f64::NEG_INFINITY;
        for p in ends {
            for &(_dz, dr) in polygon {
                let r = p[1] + dr;
                min_r = min_r.min(r);
                max_r = max_r.max(r);
            }
        }
        margin = Some((min_r * (angular_step.to_radians() / 2.0).cos() - ta_hi).max(ta_lo - max_r));
    }
    if protected.is_none() {
        margin = Some(bound + 1e-4);
    }
    let mut coarse_common_unresolved: Option<VolumeUnresolved> = None;
    let mut gouge = if margin.is_some_and(|m| m > bound) {
        0.0
    } else {
        let prot = protected.unwrap();
        match meas.run("original_common", progress, |p, _dl| {
            occupancy_common_volume(prot, cutter, p)
        }) {
            Ok(g) => g,
            Err(SweepError::VolumeUnresolved(exc)) => {
                // A tiny coarse-cell common with an integration interval spanning
                // zero is not a gouge and not a pass. Route it through the same
                // continuous-contact certificate/refinement path below.
                coarse_common_unresolved = Some(exc);
                margin = Some(0.0);
                0.0
            }
            Err(other) => return Err(other),
        }
    };

    let mut current_cutter = cutter.clone();
    let mut continuous_cutter = cutter.clone();
    let mut contact_accepted = false;
    let mut proof = JsonMap::new();
    let mut witness = JsonMap::new();
    let mut occupancy = gouge > volume_tol;
    if occupancy {
        // Shared points cannot be cleared by extrema.
        margin = Some(0.0);
    } else if margin.is_none_or(|m| m <= bound) {
        let prot = protected.unwrap();
        let m = meas.run("original_distance", progress, |p, dl| {
            occupancy_distance(
                &current_cutter,
                prot,
                Some(&mut witness),
                Some(bound),
                Some(dl),
                p,
            )
        })?;
        margin = Some(m);
    }
    let mut clearance_resolved = !occupancy && margin.is_some_and(|m| m > bound);
    let inconclusive = !occupancy && margin.is_some_and(|m| m > 1e-12 && m <= bound);

    if occupancy || !clearance_resolved {
        let remaining_budget = remaining_loss_budget;
        let measured_zero = margin.is_some_and(|m| m <= 1e-12) && target_annulus.is_none();
        if measured_zero && !occupancy {
            // A measured zero coarse-sweep gap cannot pass a positive error bound.
            proof = JsonMap::new();
            proof.insert("ok".to_string(), Value::Bool(false));
            proof.insert(
                "reason".to_string(),
                Value::String("coarse sweep boundary intersects target".to_string()),
            );
        } else {
            proof = meas.run("intended_contact", progress, |p, _dl| {
                Ok(certify(
                    original,
                    &current_cutter,
                    polygon,
                    ends,
                    bound,
                    profile_error,
                    remaining_budget,
                    p,
                    None,
                    0.0,
                )?)
            })?;
        }
        if occupancy && !proof.get("ok").and_then(Value::as_bool).unwrap_or(false) {
            let prev = proof;
            proof = JsonMap::new();
            proof.insert("ok".to_string(), Value::Bool(false));
            proof.insert(
                "reason".to_string(),
                Value::String("coarse sweep occupies original".to_string()),
            );
            proof.insert("analytic_attempt".to_string(), Value::Object(prev));
        }
        if !proof.get("ok").and_then(Value::as_bool).unwrap_or(false) && !clearance_resolved {
            let (refined, refinement) = meas.run("contact_refinement", progress, |p, _dl| {
                Ok(refine(
                    original,
                    polygon,
                    ends,
                    angular_step,
                    profile_error,
                    remaining_budget,
                    fixtures,
                    p,
                )?)
            })?;
            proof.insert("refinement".to_string(), Value::Object(refinement.clone()));
            if let Some(ref_shape) = refined {
                continuous_cutter = ref_shape;
                bound = refinement
                    .get("error_bound_mm")
                    .and_then(Value::as_f64)
                    .unwrap_or(bound);
                proof = refinement;
                occupancy = false;
                margin = Some(bound + 1.0);
                clearance_resolved = true;
            } else if inconclusive && !occupancy {
                // Intended-contact needs a contact face. Roughing may instead
                // become strictly clear once the ruled-sweep error bound drops
                // below the measured gap. Rebuild the coarsest such sweep.
                let ref_attempts = refinement
                    .get("attempts")
                    .and_then(Value::as_array)
                    .cloned()
                    .unwrap_or_default();
                for att_val in ref_attempts {
                    let Some(att) = att_val.as_object() else {
                        continue;
                    };
                    let has_unresolved = att
                        .get("proof")
                        .and_then(Value::as_object)
                        .and_then(|pr| pr.get("unresolved_faces"))
                        .and_then(Value::as_array)
                        .is_some_and(|a| !a.is_empty());
                    if has_unresolved {
                        continue;
                    }
                    let Some(step) = att.get("angular_step_deg").and_then(Value::as_f64) else {
                        continue;
                    };
                    if step == 0.0 {
                        continue;
                    }
                    let trial = meas.run("refinement_clearance_loft", progress, |_p, _dl| {
                        Ok(interpolant_occupancy(
                            polygon, ends[0], ends[1], step, None,
                        )?)
                    })?;
                    let trial_bound =
                        sweep_error_bound(polygon, ends[0], ends[1], step)? + profile_error;
                    let prot = protected.unwrap();
                    let trial_margin =
                        meas.run("refinement_clearance_distance", progress, |p, dl| {
                            occupancy_distance(
                                &trial,
                                prot,
                                Some(&mut witness),
                                Some(trial_bound),
                                Some(dl),
                                p,
                            )
                        })?;
                    if trial_margin > trial_bound {
                        continuous_cutter = trial.clone();
                        current_cutter = trial;
                        bound = trial_bound;
                        angular_step = step;
                        margin = Some(trial_margin);
                        clearance_resolved = true;
                        let mut pmap = JsonMap::new();
                        pmap.insert("ok".to_string(), Value::Bool(false));
                        pmap.insert(
                            "reason".to_string(),
                            Value::String(
                                "refined interpolant occupancy is strictly clear".to_string(),
                            ),
                        );
                        pmap.insert("clearance_mm".to_string(), Value::from(trial_margin));
                        pmap.insert("error_bound_mm".to_string(), Value::from(trial_bound));
                        pmap.insert("angular_step_deg".to_string(), Value::from(step));
                        pmap.insert("refinement".to_string(), Value::Object(refinement.clone()));
                        proof = pmap;
                        break;
                    }
                }
            }
        }
        if !proof.get("ok").and_then(Value::as_bool).unwrap_or(false)
            && !clearance_resolved
            && target_annulus.is_none()
        {
            let analytic_proof = proof;
            proof = meas.run("continuous_contact_enclosure", progress, |p, _dl| {
                Ok(verify_contact(
                    polygon,
                    ends,
                    original,
                    angular_step,
                    remaining_budget,
                    profile_error,
                    p,
                    8,
                )?)
            })?;
            proof.insert(
                "analytic_attempt".to_string(),
                Value::Object(analytic_proof),
            );
            if proof.get("ok").and_then(Value::as_bool).unwrap_or(false) {
                angular_step = proof
                    .get("minimum_step_deg")
                    .and_then(Value::as_f64)
                    .unwrap_or(angular_step);
                continuous_cutter = meas.run("contact_model_loft", progress, |_p, _dl| {
                    Ok(interpolant_occupancy(
                        polygon,
                        ends[0],
                        ends[1],
                        angular_step,
                        None,
                    )?)
                })?;
                bound = sweep_error_bound(polygon, ends[0], ends[1], angular_step)? + profile_error;
            }
        }
        if proof.get("ok").and_then(Value::as_bool).unwrap_or(false) {
            current_cutter = meas.run("tool_radial_sweep_bounds", progress, |p, _dl| {
                Ok(clip_occupancy(&continuous_cutter, polygon, ends, 0.0, p)?)
            })?;
            let prot = protected.unwrap();
            match meas.run("contact_model_original_common", progress, |p, _dl| {
                occupancy_associated_gouge(
                    prot,
                    &continuous_cutter,
                    polygon,
                    ends,
                    p,
                    Some(&proof),
                    remaining_budget,
                )
                .map_err(SweepError::VolumeUnresolved)
            }) {
                Ok(g) => {
                    gouge = g;
                }
                Err(SweepError::VolumeUnresolved(exc)) => {
                    let mut failed = JsonMap::new();
                    failed.insert(
                        "check".to_string(),
                        Value::String("associated_gouge_unresolved".to_string()),
                    );
                    failed.insert(
                        "reasons".to_string(),
                        Value::Array(exc.reasons.iter().cloned().map(Value::String).collect()),
                    );
                    failed.insert("error_bound_mm".to_string(), Value::from(bound));
                    failed.insert("contact_proof".to_string(), Value::Object(proof.clone()));
                    failed.insert(
                        "tool_basis".to_string(),
                        Value::String(tool_basis.to_string()),
                    );
                    for (k, v) in location {
                        failed.insert(k.clone(), v.clone());
                    }
                    let mut extra = JsonMap::new();
                    extra.insert("contact_accepted".to_string(), Value::Bool(false));
                    extra.insert("gouge_mm3".to_string(), Value::Null);
                    extra.insert(
                        "clearance_mm".to_string(),
                        margin.map(Value::from).unwrap_or(Value::Null),
                    );
                    extra.insert("failed_check".to_string(), Value::Object(failed));
                    extra.insert("proof".to_string(), Value::Object(proof));
                    extra.insert("volume_unresolved".to_string(), volume_unresolved_map(&exc));
                    extra.insert(
                        "inconclusive_clearance".to_string(),
                        Value::Bool(inconclusive),
                    );
                    return Ok(pack(
                        "contact_unresolved",
                        meas.timings,
                        angular_step,
                        bound,
                        extra,
                        None,
                        None,
                        None,
                        Some(exc),
                    ));
                }
                Err(other) => return Err(other),
            }
            contact_accepted = true;
            occupancy = gouge > volume_tol;
        }
    } else if finishing_pass && gouge <= volume_tol && margin.is_some_and(|m| m > bound) {
        let remaining_budget = remaining_loss_budget;
        let (refined, refinement) =
            meas.run("finishing_contact_refinement", progress, |p, _dl| {
                Ok(refine(
                    original,
                    polygon,
                    ends,
                    angular_step,
                    profile_error,
                    remaining_budget,
                    fixtures,
                    p,
                )?)
            })?;
        if let Some(ref_shape) = refined {
            let prot = protected.unwrap();
            let trial_gouge = match meas.run(
                "finishing_contact_model_original_common",
                progress,
                |p, _dl| {
                    occupancy_associated_gouge(
                        prot,
                        &ref_shape,
                        polygon,
                        ends,
                        p,
                        Some(&refinement),
                        remaining_budget,
                    )
                    .map_err(SweepError::VolumeUnresolved)
                },
            ) {
                Ok(g) => g,
                Err(SweepError::VolumeUnresolved(exc)) => {
                    let mut failed = JsonMap::new();
                    failed.insert(
                        "check".to_string(),
                        Value::String("associated_gouge_unresolved".to_string()),
                    );
                    failed.insert(
                        "reasons".to_string(),
                        Value::Array(exc.reasons.iter().cloned().map(Value::String).collect()),
                    );
                    failed.insert("error_bound_mm".to_string(), Value::from(bound));
                    failed.insert(
                        "contact_proof".to_string(),
                        Value::Object(refinement.clone()),
                    );
                    failed.insert(
                        "tool_basis".to_string(),
                        Value::String(tool_basis.to_string()),
                    );
                    for (k, v) in location {
                        failed.insert(k.clone(), v.clone());
                    }
                    let mut extra = JsonMap::new();
                    extra.insert("contact_accepted".to_string(), Value::Bool(false));
                    extra.insert("failed_check".to_string(), Value::Object(failed));
                    extra.insert("proof".to_string(), Value::Object(refinement));
                    extra.insert("volume_unresolved".to_string(), volume_unresolved_map(&exc));
                    return Ok(pack(
                        "contact_unresolved",
                        meas.timings,
                        angular_step,
                        bound,
                        extra,
                        None,
                        None,
                        None,
                        Some(exc),
                    ));
                }
                Err(other) => return Err(other),
            };
            if trial_gouge <= volume_tol {
                continuous_cutter = ref_shape;
                bound = refinement
                    .get("error_bound_mm")
                    .and_then(Value::as_f64)
                    .unwrap_or(bound);
                current_cutter =
                    meas.run("finishing_radial_sweep_bounds", progress, |p, _dl| {
                        Ok(clip_occupancy(&continuous_cutter, polygon, ends, 0.0, p)?)
                    })?;
                gouge = trial_gouge;
                contact_accepted = true;
                proof = refinement;
            }
        }
    }

    let mut removal_cutter = current_cutter.clone();
    if contact_accepted {
        let removal_step = proof
            .get("angular_step_deg")
            .and_then(Value::as_f64)
            .unwrap_or(angular_step);
        let proved = meas.run("contact_removal_occupancy", progress, |_p, _dl| {
            Ok(interpolant_occupancy(
                polygon,
                ends[0],
                ends[1],
                removal_step,
                None,
            )?)
        })?;
        removal_cutter = meas.run("contact_removal_bounds", progress, |p, _dl| {
            Ok(clip_occupancy(&proved, polygon, ends, 0.0, p)?)
        })?;
    }

    if gouge > volume_tol {
        let mut failed = JsonMap::new();
        failed.insert(
            "check".to_string(),
            Value::String("original_STEP_gouge".to_string()),
        );
        failed.insert("missing_mm3".to_string(), Value::from(gouge));
        failed.insert("limit_mm3".to_string(), Value::from(volume_tol));
        failed.insert("error_bound_mm".to_string(), Value::from(bound));
        failed.insert("angular_step_deg".to_string(), Value::from(angular_step));
        failed.insert(
            "target_basis".to_string(),
            Value::String("unchanged original STEP B-rep".to_string()),
        );
        failed.insert(
            "tool_basis".to_string(),
            Value::String(tool_basis.to_string()),
        );
        failed.insert("contact_proof".to_string(), Value::Object(proof.clone()));
        for (k, v) in location {
            failed.insert(k.clone(), v.clone());
        }
        if diagnostics {
            let contact = match boolean_many_sweep("common", original, &[&current_cutter]) {
                Ok(c) => Some(c),
                Err(SweepError::VolumeUnresolved(exc)) => {
                    let mut sbu = JsonMap::new();
                    sbu.insert(
                        "reasons".to_string(),
                        Value::Array(exc.reasons.into_iter().map(Value::String).collect()),
                    );
                    sbu.insert(
                        "alerts".to_string(),
                        Value::Array(exc.alerts.into_iter().map(Value::String).collect()),
                    );
                    failed.insert("scene_boolean_unresolved".to_string(), Value::Object(sbu));
                    None
                }
                Err(other) => return Err(other),
            };
            if let Some(ref contact_shape) = contact {
                let af = affected_faces(original, &current_cutter)?;
                failed.insert(
                    "original_surfaces".to_string(),
                    Value::Array(af.into_iter().map(Value::Object).collect()),
                );
                let sc = scene(
                    &[
                        ("Original STEP", original, "lightgray", 0.15),
                        (
                            "Candidate cutter sweep (assumed)",
                            &current_cutter,
                            "orange",
                            0.5,
                        ),
                        ("STEP material gouged", contact_shape, "red", 1.0),
                    ],
                    Some(SceneMotion::Helical(ends[0], ends[1])),
                )?;
                failed.insert("scene".to_string(), Value::Object(sc));
            }
        }
        let mut extra = JsonMap::new();
        extra.insert("contact_accepted".to_string(), Value::Bool(false));
        extra.insert("gouge_mm3".to_string(), Value::from(gouge));
        extra.insert(
            "clearance_mm".to_string(),
            if occupancy {
                Value::from(0.0)
            } else {
                margin.map(Value::from).unwrap_or(Value::Null)
            },
        );
        extra.insert("failed_check".to_string(), Value::Object(failed));
        extra.insert("proof".to_string(), Value::Object(proof));
        extra.insert(
            "intended_contact_established".to_string(),
            Value::Bool(false),
        );
        extra.insert(
            "inconclusive_clearance".to_string(),
            Value::Bool(inconclusive),
        );
        return Ok(pack(
            "collision_established",
            meas.timings,
            angular_step,
            bound,
            extra,
            Some(continuous_cutter),
            Some(current_cutter),
            Some(removal_cutter),
            None,
        ));
    }

    if contact_accepted {
        margin = Some(bound + 1.0);
    }
    if margin.is_none_or(|m| m <= bound) {
        if let Some(exc) = coarse_common_unresolved {
            let mut failed = JsonMap::new();
            failed.insert(
                "check".to_string(),
                Value::String("coarse_common_unresolved".to_string()),
            );
            failed.insert(
                "reasons".to_string(),
                Value::Array(exc.reasons.iter().cloned().map(Value::String).collect()),
            );
            failed.insert("error_bound_mm".to_string(), Value::from(bound));
            failed.insert("contact_proof".to_string(), Value::Object(proof.clone()));
            failed.insert(
                "tool_basis".to_string(),
                Value::String(tool_basis.to_string()),
            );
            for (k, v) in &witness {
                failed.insert(k.clone(), v.clone());
            }
            for (k, v) in location {
                failed.insert(k.clone(), v.clone());
            }
            let mut extra = JsonMap::new();
            extra.insert("contact_accepted".to_string(), Value::Bool(false));
            extra.insert("gouge_mm3".to_string(), Value::Null);
            extra.insert(
                "clearance_mm".to_string(),
                margin.map(Value::from).unwrap_or(Value::Null),
            );
            extra.insert("failed_check".to_string(), Value::Object(failed));
            extra.insert("proof".to_string(), Value::Object(proof));
            extra.insert("volume_unresolved".to_string(), volume_unresolved_map(&exc));
            extra.insert(
                "intended_contact_established".to_string(),
                Value::Bool(false),
            );
            extra.insert("inconclusive_clearance".to_string(), Value::Bool(true));
            return Ok(pack(
                "contact_unresolved",
                meas.timings,
                angular_step,
                bound,
                extra,
                Some(continuous_cutter),
                Some(current_cutter),
                Some(removal_cutter),
                Some(exc),
            ));
        }
        let mut failed = JsonMap::new();
        failed.insert(
            "check".to_string(),
            Value::String("continuous_cut_clearance".to_string()),
        );
        failed.insert(
            "clearance_mm".to_string(),
            margin.map(Value::from).unwrap_or(Value::Null),
        );
        failed.insert("error_bound_mm".to_string(), Value::from(bound));
        failed.insert("contact_proof".to_string(), Value::Object(proof.clone()));
        for (k, v) in &witness {
            failed.insert(k.clone(), v.clone());
        }
        for (k, v) in location {
            failed.insert(k.clone(), v.clone());
        }
        let mut extra = JsonMap::new();
        extra.insert("contact_accepted".to_string(), Value::Bool(false));
        extra.insert("gouge_mm3".to_string(), Value::from(gouge));
        extra.insert(
            "clearance_mm".to_string(),
            margin.map(Value::from).unwrap_or(Value::Null),
        );
        extra.insert("failed_check".to_string(), Value::Object(failed));
        extra.insert("proof".to_string(), Value::Object(proof));
        extra.insert(
            "intended_contact_established".to_string(),
            Value::Bool(false),
        );
        extra.insert("inconclusive_clearance".to_string(), Value::Bool(true));
        return Ok(pack(
            "contact_unresolved",
            meas.timings,
            angular_step,
            bound,
            extra,
            Some(continuous_cutter),
            Some(current_cutter),
            Some(removal_cutter),
            None,
        ));
    }

    for fixture in fixtures {
        let fixture_margin = meas.run("fixture_distance", progress, |p, dl| {
            occupancy_distance(&continuous_cutter, fixture, None, Some(bound), Some(dl), p)
        })?;
        if fixture_margin <= bound {
            let mut failed = JsonMap::new();
            failed.insert(
                "check".to_string(),
                Value::String("continuous_fixture_clearance".to_string()),
            );
            failed.insert("clearance_mm".to_string(), Value::from(fixture_margin));
            failed.insert("error_bound_mm".to_string(), Value::from(bound));
            for (k, v) in location {
                failed.insert(k.clone(), v.clone());
            }
            let mut extra = JsonMap::new();
            extra.insert(
                "contact_accepted".to_string(),
                Value::Bool(contact_accepted),
            );
            extra.insert("gouge_mm3".to_string(), Value::from(gouge));
            extra.insert("clearance_mm".to_string(), Value::from(fixture_margin));
            extra.insert("failed_check".to_string(), Value::Object(failed));
            extra.insert("proof".to_string(), Value::Object(proof));
            extra.insert(
                "intended_contact_established".to_string(),
                Value::Bool(contact_accepted),
            );
            return Ok(pack(
                "contact_unresolved",
                meas.timings,
                angular_step,
                bound,
                extra,
                Some(continuous_cutter),
                Some(current_cutter),
                Some(removal_cutter),
                None,
            ));
        }
    }

    let intended_ok = contact_accepted && proof.get("ok").and_then(Value::as_bool).unwrap_or(false);
    let mut extra = JsonMap::new();
    extra.insert(
        "contact_accepted".to_string(),
        Value::Bool(contact_accepted),
    );
    extra.insert(
        "intended_contact_established".to_string(),
        Value::Bool(intended_ok),
    );
    extra.insert("gouge_mm3".to_string(), Value::from(gouge));
    extra.insert(
        "clearance_mm".to_string(),
        margin.map(Value::from).unwrap_or(Value::Null),
    );
    extra.insert("proof".to_string(), Value::Object(proof));
    extra.insert("inconclusive_clearance".to_string(), Value::Bool(false));
    extra.insert(
        "stock_removal".to_string(),
        Value::String("pending_valid_preceding_stock".to_string()),
    );
    Ok(pack(
        "segment_verified",
        meas.timings,
        angular_step,
        bound,
        extra,
        Some(continuous_cutter),
        Some(current_cutter),
        Some(removal_cutter),
        None,
    ))
}

// py: lathe_cam/thread_sweep.py::replay @ 95f58c05eaa0
#[allow(clippy::too_many_arguments)]
pub fn replay(
    ir: &JsonMap<String, Value>,
    stock: &TopoDS_Shape,
    original: &TopoDS_Shape,
    fixtures: &[TopoDS_Shape],
    step_deg: f64,
    volume_tol: f64,
    error_mm: f64,
    mut progress: Option<&mut dyn FnMut(&str)>,
    diagnostics: bool,
    protected_windows: bool,
    mut checkpoint: Option<&mut dyn FnMut(&JsonMap<String, Value>, &JsonMap<String, Value>)>,
    mut journal: Option<&mut dyn ReplayJournalLike>,
    shared_comparisons: bool,
    stop_before: Option<&JsonMap<String, Value>>,
) -> (JsonMap<String, Value>, TopoDS_Shape) {
    // Fixtures are protected solids already expanded by declared clearance.
    let mut result = JsonMap::new();
    result.insert("ok".to_string(), Value::Bool(false));
    result.insert("issues".to_string(), Value::Array(Vec::new()));
    result.insert("history".to_string(), Value::Array(Vec::new()));
    result.insert("step_deg".to_string(), Value::from(step_deg));
    result.insert(
        "original_faces_finished".to_string(),
        Value::Array(Vec::new()),
    );
    result.insert(
        "continuous_sweep_error_bound_verified".to_string(),
        Value::Bool(false),
    );
    result.insert("finished_thread_verified".to_string(), Value::Bool(false));
    result.insert(
        "finished_thread_geometry_verified".to_string(),
        Value::Bool(false),
    );
    result.insert(
        "contact_association_revision".to_string(),
        Value::String(ASSOCIATION_SEMANTICS.to_string()),
    );
    result.insert(
        "scope".to_string(),
        Value::String(
            "Ordered 3-D ruled/smooth-section finite-cutter teaching model; no exact-helical or manufacturing conformity claim"
                .to_string(),
        ),
    );
    let mut timings = JsonMap::new();
    let mut call_counts = JsonMap::new();
    let native_limit = env_native_limit();
    let attempt_deadline = env_attempt_deadline();

    let mut cur_start: Option<i64> = None;
    let mut cur_pass: Option<i64> = None;
    let mut cur_segment: Option<i64> = None;
    let mut cur_segments: Option<i64> = None;
    let mut cur_feed_leg: Option<i64> = None;
    let mut cur_check: Option<String> = None;

    let mut current_stock = stock.clone();
    let mut current_original = original.clone();

    let side_str = ir
        .get("parameters")
        .and_then(Value::as_object)
        .and_then(|p| p.get("side"))
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let kind_str = if ir.get("allowance_mm").and_then(Value::as_f64) == Some(0.0) {
        "finishing"
    } else {
        "roughing"
    };

    let build_timeout_details = |check: &str,
                                 unresolved: Option<&str>,
                                 cs: Option<i64>,
                                 cp: Option<i64>,
                                 cseg: Option<i64>,
                                 csegs: Option<i64>,
                                 cfl: Option<i64>,
                                 jpath: Option<&Path>|
     -> JsonMap<String, Value> {
        let mut d = JsonMap::new();
        d.insert(
            "operation_side".to_string(),
            Value::String(side_str.clone()),
        );
        d.insert(
            "start".to_string(),
            cs.map(Value::from).unwrap_or(Value::Null),
        );
        d.insert(
            "pass".to_string(),
            cp.map(Value::from).unwrap_or(Value::Null),
        );
        d.insert(
            "segment".to_string(),
            cseg.map(Value::from).unwrap_or(Value::Null),
        );
        d.insert(
            "segments".to_string(),
            csegs.map(Value::from).unwrap_or(Value::Null),
        );
        d.insert(
            "feed_leg".to_string(),
            cfl.map(Value::from).unwrap_or(Value::Null),
        );
        d.insert("last_check".to_string(), Value::String(check.to_string()));
        d.insert(
            "remaining_cuts".to_string(),
            Value::String("unverified".to_string()),
        );
        d.insert(
            "worker_budget_seconds".to_string(),
            Value::from(native_limit),
        );
        d.insert(
            "timeout_means".to_string(),
            Value::String("incomplete".to_string()),
        );
        if let Some(u) = unresolved {
            d.insert("unresolved".to_string(), Value::String(u.to_string()));
        }
        if let Some(jp) = jpath {
            d.insert(
                "journal_path".to_string(),
                Value::String(jp.to_string_lossy().into_owned()),
            );
        }
        d
    };

    let mut prefix_stopped = false;

    let run: Result<(), SweepError> = (|| {
        validate(ir)?;
        // Identity uses the caller solids. Copy is only isolation for OCC
        // mutation; hashing the copy made in-process resume reject a valid prefix.
        if let Some(ref mut j) = journal {
            let mut settings = JsonMap::new();
            settings.insert("step_deg".to_string(), Value::from(step_deg));
            settings.insert("volume_tol".to_string(), Value::from(volume_tol));
            settings.insert("error_mm".to_string(), Value::from(error_mm));
            settings.insert(
                "protected_windows".to_string(),
                Value::Bool(protected_windows),
            );
            settings.insert(
                "shared_comparisons".to_string(),
                Value::Bool(shared_comparisons),
            );
            let ctx = build_timeout_details(
                "checkpoint_identity",
                None,
                cur_start,
                cur_pass,
                cur_segment,
                cur_segments,
                cur_feed_leg,
                Some(j.path()),
            );
            let empty_loc = JsonMap::new();
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("checkpoint_identity", &mut progress, |_p, _dl| {
                Ok(j.bind(ir, &current_stock, &current_original, fixtures, &settings)?)
            })?;
        }
        current_stock = BRepBuilderAPI_Copy::new(&current_stock, true, false)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        current_original = BRepBuilderAPI_Copy::new(&current_original, true, false)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !(step_deg > 0.0 && step_deg <= 15.0) {
            return Err(SweepError::Sc(ScError::ValueError(
                "Unsupported angular discretization".to_string(),
            )));
        }
        if !error_mm.is_finite() || error_mm <= 1e-7 {
            return Err(SweepError::Sc(ScError::ValueError(
                "Invalid sweep error budget".to_string(),
            )));
        }
        let tool = ir
            .get("tool")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("tool".to_string()))?;
        let profile_error = tool
            .get("profile_error_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        if !profile_error.is_finite() || !(0.0 <= profile_error && profile_error < error_mm - 1e-7)
        {
            return Err(SweepError::Sc(ScError::ValueError(
                "Cutter profile error consumes the helical error budget".to_string(),
            )));
        }
        result.insert("profile_error_mm".to_string(), Value::from(profile_error));

        let incoming_missing = if shared_comparisons {
            let mut err_holder: Option<SweepError> = None;
            let mut m_fn = |n: &str, f: &mut dyn FnMut() -> ScResult<()>| -> ScResult<()> {
                let cname = format!("incoming_{n}");
                let jpath = journal.as_deref().map(|j| j.path());
                let ctx = build_timeout_details(
                    &cname,
                    None,
                    cur_start,
                    cur_pass,
                    cur_segment,
                    cur_segments,
                    cur_feed_leg,
                    jpath,
                );
                let empty_loc = JsonMap::new();
                let mut meas = MeasureState {
                    timings: &mut timings,
                    call_counts: Some(&mut call_counts),
                    native_limit,
                    attempt_deadline,
                    location: &empty_loc,
                    current_check: Some(&mut cur_check),
                    timeout_context: Some(&ctx),
                };
                match meas.run(&cname, &mut progress, |_p, _dl| Ok(f()?)) {
                    Ok(()) => Ok(()),
                    Err(e) => {
                        let sc: ScError = e.clone().into();
                        err_holder = Some(e);
                        Err(sc)
                    }
                }
            };
            let res = differences(&current_stock, &current_original, Some(&mut m_fn), true);
            if let Some(e) = err_holder {
                return Err(e);
            }
            match res? {
                DifferencesResult::RightOnly(sh) => sh,
                DifferencesResult::Both(_, lost) => lost,
            }
        } else {
            let jpath = journal.as_deref().map(|j| j.path());
            let ctx = build_timeout_details(
                "incoming_missing_cut",
                None,
                cur_start,
                cur_pass,
                cur_segment,
                cur_segments,
                cur_feed_leg,
                jpath,
            );
            let empty_loc = JsonMap::new();
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("incoming_missing_cut", &mut progress, |_p, _dl| {
                boolean_many_sweep("cut", &current_original, &[&current_stock])
            })?
        };
        if established_abs_volume(Some(&incoming_missing), "incoming_missing")? > volume_tol {
            return Err(SweepError::Sc(ScError::ValueError(
                "Incoming stock does not contain original STEP".to_string(),
            )));
        }

        let protected_radial = radial_envelope(&current_original)?;
        result.insert(
            "protected_radial_enclosure_mm".to_string(),
            Value::Array(vec![
                Value::from(protected_radial.0),
                Value::from(protected_radial.1),
            ]),
        );

        let profile_zr = parse_poly_pairs(
            tool.get("profile_zr_mm")
                .ok_or_else(|| ScError::KeyError("profile_zr_mm".to_string()))?,
        )?;
        let holder_zr = parse_poly_pairs(
            tool.get("holder_zr_mm")
                .ok_or_else(|| ScError::KeyError("holder_zr_mm".to_string()))?,
        )?;
        let tool_basis = tool
            .get("basis")
            .and_then(Value::as_str)
            .unwrap_or("declared geometry");

        let passes = ir
            .get("passes")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("passes".to_string()))?;

        // A holder intersecting protected finished material can never be made
        // safe by earlier rough cuts. Detect that necessary failure before
        // constructing a progressively more complex threaded stock solid.
        for p_val in passes {
            let p = p_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("pass must be dict".to_string()))?;
            let pts = p
                .get("points")
                .and_then(Value::as_array)
                .ok_or_else(|| ScError::KeyError("points".to_string()))?;
            let ends = [parse_pt3(&pts[1])?, parse_pt3(&pts[2])?];
            let mut r_min = f64::INFINITY;
            let mut r_max = f64::NEG_INFINITY;
            for pt in ends {
                for &(_z, r) in &holder_zr {
                    r_min = r_min.min(pt[1] + r);
                    r_max = r_max.max(pt[1] + r);
                }
            }
            if r_max < protected_radial.0 - 1e-7 || r_min > protected_radial.1 + 1e-7 {
                continue;
            }
            let holder = envelope(&holder_zr, ends[0], ends[1])?;
            let hit = common_volume_sweep(&holder, &current_original)?;
            if hit > volume_tol {
                let mut fc = JsonMap::new();
                fc.insert(
                    "check".to_string(),
                    Value::String("holder_original_STEP_collision".to_string()),
                );
                fc.insert("intersection_mm3".to_string(), Value::from(hit));
                fc.insert("limit_mm3".to_string(), Value::from(volume_tol));
                fc.insert(
                    "start".to_string(),
                    p.get("start_index").cloned().unwrap_or(Value::Null),
                );
                fc.insert(
                    "pass".to_string(),
                    p.get("pass_index").cloned().unwrap_or(Value::Null),
                );
                fc.insert("motion_endpoints".to_string(), ends_val(ends));
                result.insert("failed_check".to_string(), Value::Object(fc));
                return Err(SweepError::Sc(ScError::ValueError(format!(
                    "Noncutting holder intersects protected original STEP: {hit:.6} mm3 > {} mm3",
                    fmt_g(volume_tol)
                ))));
            }
        }

        let initial = _volume(&current_stock)?;
        let mut pos: Option<[f64; 3]> = None;
        let target_annulus = annular_bounds(&current_original)?;
        let lead_mm = val_f64(
            ir.get("parameters")
                .and_then(Value::as_object)
                .and_then(|p| p.get("lead_mm"))
                .ok_or_else(|| ScError::KeyError("lead_mm".to_string()))?,
        )?;
        let mut windows = if protected_windows && target_annulus.is_none() {
            Some(ProtectedWindow::__init__(&current_original, lead_mm)?)
        } else {
            None
        };

        let mut material_bounds: Vec<(f64, f64, f64, f64, f64, f64)> =
            Vec::with_capacity(1 + fixtures.len());
        material_bounds.push(_bounds(&current_stock)?);
        for f in fixtures {
            material_bounds.push(_bounds(f)?);
        }
        let stock_annulus = radial_envelope(&current_stock)?;
        let outside_initial_stock = |poly: &[(f64, f64)], a: [f64; 3], b: [f64; 3]| -> bool {
            let mut z_min = f64::INFINITY;
            let mut z_max = f64::NEG_INFINITY;
            let mut r_min = f64::INFINITY;
            let mut r_max = f64::NEG_INFINITY;
            for p in [a, b] {
                for &(z, r) in poly {
                    z_min = z_min.min(p[0] + z);
                    z_max = z_max.max(p[0] + z);
                    r_min = r_min.min(p[1] + r);
                    r_max = r_max.max(p[1] + r);
                }
            }
            if z_max < material_bounds[0].2 - 1e-7 || z_min > material_bounds[0].5 + 1e-7 {
                return true;
            }
            r_min > stock_annulus.1 + 1e-7 || r_max < stock_annulus.0 - 1e-7
        };
        let min_axial_off = profile_zr
            .iter()
            .chain(holder_zr.iter())
            .map(|&(z, _r)| z)
            .fold(f64::INFINITY, f64::min);
        let max_axial_off = profile_zr
            .iter()
            .chain(holder_zr.iter())
            .map(|&(z, _r)| z)
            .fold(f64::NEG_INFINITY, f64::max);

        result.insert("air_segments".to_string(), Value::from(0_i64));
        result.insert("maximum_sweep_error_mm".to_string(), Value::from(0.0));
        result.insert(
            "continuous_contact_loss_bound_mm3".to_string(),
            Value::from(0.0),
        );

        let mut cursor: usize = 0;
        let mut resume_return = false;
        let mut resume_cut = false;
        let mut resume_feed: usize = 0;
        let mut resume_segment: i64 = -1;

        if let Some(ref mut j) = journal {
            let ctx = build_timeout_details(
                "checkpoint_load",
                None,
                cur_start,
                cur_pass,
                cur_segment,
                cur_segments,
                cur_feed_leg,
                Some(j.path()),
            );
            let empty_loc = JsonMap::new();
            let saved = {
                let mut meas = MeasureState {
                    timings: &mut timings,
                    call_counts: Some(&mut call_counts),
                    native_limit,
                    attempt_deadline,
                    location: &empty_loc,
                    current_check: Some(&mut cur_check),
                    timeout_context: Some(&ctx),
                };
                meas.run("checkpoint_load", &mut progress, |_p, _dl| Ok(j.load()?))?
            };
            if let Some((payload, saved_stock)) = saved {
                let p_cursor = val_i64(
                    payload
                        .get("cursor")
                        .ok_or_else(|| ScError::KeyError("cursor".to_string()))?,
                )? as usize;
                let p_phase = payload.get("phase").and_then(Value::as_str).unwrap_or("");
                if p_cursor > passes.len() || (p_phase == "return" && p_cursor == passes.len()) {
                    return Err(SweepError::Sc(ScError::ValueError(
                        "Replay checkpoint cursor outside motion".to_string(),
                    )));
                }
                if p_phase == "cut" && p_cursor >= passes.len() {
                    return Err(SweepError::Sc(ScError::ValueError(
                        "Replay checkpoint cursor outside motion".to_string(),
                    )));
                }
                cursor = p_cursor;
                resume_return = p_phase == "return";
                resume_cut = p_phase == "cut";
                if let Some(saved_res) = payload.get("result").and_then(Value::as_object) {
                    for (k, v) in saved_res {
                        if k == "timings_seconds" {
                            if let Some(tm) = v.as_object() {
                                timings = tm.clone();
                            }
                        } else if k == "native_call_counts" {
                            if let Some(cc) = v.as_object() {
                                call_counts = cc.clone();
                            }
                        } else {
                            result.insert(k.clone(), v.clone());
                        }
                    }
                }
                current_stock = saved_stock;
                if resume_cut {
                    resume_feed =
                        payload.get("feed_leg").and_then(Value::as_u64).unwrap_or(0) as usize;
                    resume_segment = payload.get("segment").and_then(Value::as_i64).unwrap_or(-1);
                    if let Some(ends_arr) = payload
                        .get("result")
                        .and_then(Value::as_object)
                        .and_then(|r| r.get("verified_prefix"))
                        .and_then(Value::as_object)
                        .and_then(|vp| vp.get("motion_endpoints"))
                        .and_then(Value::as_array)
                    {
                        if let Some(last_pt) = ends_arr.last() {
                            if let Ok(pt) = parse_pt3(last_pt) {
                                pos = Some(pt);
                            }
                        }
                    }
                } else if cursor > 0 {
                    if let Some(rp) = passes[cursor - 1]
                        .as_object()
                        .and_then(|m| m.get("return_point"))
                    {
                        pos = Some(parse_pt3(rp)?);
                    }
                }
            }
            let msg = j.message().to_string();
            result.insert("checkpoint_status".to_string(), Value::String(msg.clone()));
            if let Some(cb) = progress.as_mut() {
                cb(&msg);
            }
        }

        let mut air_segments = result
            .get("air_segments")
            .and_then(Value::as_i64)
            .unwrap_or(0);
        let mut max_sweep_err = result
            .get("maximum_sweep_error_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let mut loss_bound_acc = result
            .get("continuous_contact_loss_bound_mm3")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);

        for (pass_cursor, p_val) in passes.iter().enumerate() {
            if pass_cursor < cursor {
                continue;
            }
            let p = p_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("pass must be dict".to_string()))?;
            let start_idx = val_i64(
                p.get("start_index")
                    .ok_or_else(|| ScError::KeyError("start_index".to_string()))?,
            )?;
            let pass_idx = val_i64(
                p.get("pass_index")
                    .ok_or_else(|| ScError::KeyError("pass_index".to_string()))?,
            )?;
            if let Some(cb) = progress.as_mut() {
                cb(&format!(
                    "{side_str} thread replay: start {}, pass {}",
                    start_idx + 1,
                    pass_idx + 1
                ));
            }
            let pts_arr = p
                .get("points")
                .and_then(Value::as_array)
                .ok_or_else(|| ScError::KeyError("points".to_string()))?;
            let points: Vec<[f64; 3]> = pts_arr
                .iter()
                .map(parse_pt3)
                .collect::<ScResult<Vec<_>>>()?;
            let return_point = parse_pt3(
                p.get("return_point")
                    .ok_or_else(|| ScError::KeyError("return_point".to_string()))?,
            )?;

            // Return/approach/infeed must be outside rotating material.
            let ramped = p.get("entry_mode").and_then(Value::as_str) == Some("synchronized");
            let mut travels: Vec<([f64; 3], [f64; 3])> =
                vec![(points[0], if ramped { points[0] } else { points[1] })];
            if let Some(prev_pos) = pos {
                travels.insert(0, (prev_pos, points[0]));
            }
            if (resume_return || resume_cut) && pass_cursor == cursor {
                travels.clear();
            }
            for (a, b) in travels {
                for poly in [&profile_zr, &holder_zr] {
                    let env_shape = envelope(poly, a, b)?;
                    if !outside_initial_stock(poly, a, b)
                        && common_volume_sweep(&env_shape, &current_stock)? > volume_tol
                    {
                        return Err(SweepError::Sc(ScError::ValueError(
                            "Entry/return collides with replayed stock; thread blank/access preparation required"
                                .to_string(),
                        )));
                    }
                    for f in fixtures {
                        if common_volume_sweep(&env_shape, f)? > volume_tol {
                            return Err(SweepError::Sc(ScError::ValueError(
                                "Entry intersects retained grip/fixture".to_string(),
                            )));
                        }
                    }
                }
            }

            let feed_points: Vec<[f64; 3]> = if resume_return && pass_cursor == cursor {
                Vec::new()
            } else if ramped {
                points.clone()
            } else {
                points[1..].to_vec()
            };

            for (feed_leg, pair) in feed_points.windows(2).enumerate() {
                let a = pair[0];
                let b = pair[1];
                let count = _subdivisions(b[2] - a[2], 120.0)?;
                for k in 0..count {
                    if resume_cut
                        && pass_cursor == cursor
                        && (feed_leg < resume_feed
                            || (feed_leg == resume_feed && (k as i64) <= resume_segment))
                    {
                        continue;
                    }
                    cur_start = Some(start_idx + 1);
                    cur_pass = Some(pass_idx + 1);
                    cur_segment = Some((k + 1) as i64);
                    cur_segments = Some(count as i64);
                    cur_feed_leg = Some(feed_leg as i64);

                    if let Some(sb) = stop_before {
                        let sb_start = sb.get("start").and_then(Value::as_i64);
                        let sb_pass = sb.get("pass").and_then(Value::as_i64);
                        let sb_seg = sb.get("segment").and_then(Value::as_i64);
                        let mut same =
                            cur_start == sb_start && cur_pass == sb_pass && cur_segment == sb_seg;
                        if same {
                            if let Some(sb_fl) = sb.get("feed_leg").and_then(Value::as_i64) {
                                same = cur_feed_leg == Some(sb_fl);
                            }
                        }
                        if same {
                            result.insert("ok".to_string(), Value::Bool(false));
                            result.insert("prefix_stopped".to_string(), Value::Bool(true));
                            result.insert(
                                "finished_thread_geometry_verified".to_string(),
                                Value::Bool(false),
                            );
                            result
                                .insert("finished_thread_verified".to_string(), Value::Bool(false));
                            let mut next_seg = JsonMap::new();
                            next_seg.insert(
                                "start".to_string(),
                                cur_start.map(Value::from).unwrap_or(Value::Null),
                            );
                            next_seg.insert(
                                "pass".to_string(),
                                cur_pass.map(Value::from).unwrap_or(Value::Null),
                            );
                            next_seg.insert(
                                "segment".to_string(),
                                cur_segment.map(Value::from).unwrap_or(Value::Null),
                            );
                            next_seg.insert(
                                "segments".to_string(),
                                cur_segments.map(Value::from).unwrap_or(Value::Null),
                            );
                            next_seg.insert(
                                "feed_leg".to_string(),
                                cur_feed_leg.map(Value::from).unwrap_or(Value::Null),
                            );
                            next_seg.insert(
                                "check".to_string(),
                                cur_check.clone().map(Value::String).unwrap_or(Value::Null),
                            );
                            result.insert(
                                "next_unverified_segment".to_string(),
                                Value::Object(next_seg),
                            );
                            if let Some(iss) =
                                result.get_mut("issues").and_then(Value::as_array_mut)
                            {
                                iss.push(Value::String(format!(
                                    "Stopped before start {}, pass {}, segment {}/{}; later motion is unverified.",
                                    start_idx + 1,
                                    pass_idx + 1,
                                    k + 1,
                                    count
                                )));
                            }
                            result.insert(
                                "scope".to_string(),
                                Value::String(
                                    "Verified cut prefix only; remaining motion is unverified. This stop is not a collision or a successful later cut."
                                        .to_string(),
                                ),
                            );
                            prefix_stopped = true;
                            return Ok(());
                        }
                    }

                    if unix_now_seconds() >= attempt_deadline {
                        let jpath = journal.as_deref().map(|j| j.path());
                        return Err(SweepError::Timeout(VerificationTimeout::__init__(
                            "Verification exceeded the bounded overall attempt budget",
                            Some(build_timeout_details(
                                "segment start",
                                Some("attempt budget"),
                                cur_start,
                                cur_pass,
                                cur_segment,
                                cur_segments,
                                cur_feed_leg,
                                jpath,
                            )),
                        )));
                    }

                    if let Some(cb) = progress.as_mut() {
                        cb(&format!(
                            "{side_str} helical verification: start {}, pass {}, segment {}/{count}",
                            start_idx + 1,
                            pass_idx + 1,
                            k + 1
                        ));
                    }

                    let t0 = (k as f64) / (count as f64);
                    let t1 = ((k + 1) as f64) / (count as f64);
                    let ends: [[f64; 3]; 2] = [
                        [
                            a[0] + (b[0] - a[0]) * t0,
                            a[1] + (b[1] - a[1]) * t0,
                            a[2] + (b[2] - a[2]) * t0,
                        ],
                        [
                            a[0] + (b[0] - a[0]) * t1,
                            a[1] + (b[1] - a[1]) * t1,
                            a[2] + (b[2] - a[2]) * t1,
                        ],
                    ];
                    let low_z = ends[0][0].min(ends[1][0]) + min_axial_off;
                    let high_z = ends[0][0].max(ends[1][0]) + max_axial_off;
                    if material_bounds
                        .iter()
                        .all(|mb| high_z < mb.2 - 1e-6 || low_z > mb.5 + 1e-6)
                    {
                        air_segments += 1;
                        result.insert("air_segments".to_string(), Value::from(air_segments));
                        continue; // Entire finite tool is provably outside stock and fixtures.
                    }

                    let mut angular_step = step_deg;
                    let mut bound = sweep_error_bound(&profile_zr, ends[0], ends[1], angular_step)?
                        + profile_error;
                    while bound > error_mm {
                        angular_step *= 0.999
                            * ((error_mm - profile_error - 1e-7) / (bound - profile_error - 1e-7))
                                .sqrt();
                        if angular_step < 0.05 {
                            return Err(SweepError::Sc(ScError::ValueError(
                                "Sweep error budget exceeds numerical work limit".to_string(),
                            )));
                        }
                        bound = sweep_error_bound(&profile_zr, ends[0], ends[1], angular_step)?
                            + profile_error;
                    }
                    max_sweep_err = max_sweep_err.max(bound);
                    result.insert(
                        "maximum_sweep_error_mm".to_string(),
                        Value::from(max_sweep_err),
                    );

                    let jpath = journal.as_deref().map(|j| j.path());
                    let ctx = build_timeout_details(
                        "helical_loft",
                        None,
                        cur_start,
                        cur_pass,
                        cur_segment,
                        cur_segments,
                        cur_feed_leg,
                        jpath,
                    );
                    let empty_loc = JsonMap::new();
                    let cutter = {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &empty_loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        meas.run("helical_loft", &mut progress, |_p, _dl| {
                            Ok(interpolant_occupancy(
                                &profile_zr,
                                ends[0],
                                ends[1],
                                angular_step,
                                None,
                            )?)
                        })?
                    };

                    let holder = envelope(&holder_zr, ends[0], ends[1])?;
                    let holder_hit = if outside_initial_stock(&holder_zr, ends[0], ends[1]) {
                        0.0
                    } else {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &empty_loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        meas.run("holder_stock_common", &mut progress, |_p, _dl| {
                            common_volume_sweep(&holder, &current_stock)
                        })?
                    };
                    if holder_hit > volume_tol {
                        let mut fc = JsonMap::new();
                        fc.insert(
                            "check".to_string(),
                            Value::String("holder_stock_collision".to_string()),
                        );
                        fc.insert("intersection_mm3".to_string(), Value::from(holder_hit));
                        fc.insert("limit_mm3".to_string(), Value::from(volume_tol));
                        fc.insert("start".to_string(), Value::from(start_idx));
                        fc.insert("pass".to_string(), Value::from(pass_idx));
                        fc.insert("segment".to_string(), Value::from(k as i64));
                        fc.insert("motion_endpoints".to_string(), ends_val(ends));
                        result.insert("failed_check".to_string(), Value::Object(fc));
                        return Err(SweepError::Sc(ScError::ValueError(format!(
                            "Noncutting holder intersects actual stock: {holder_hit:.6} mm3 > {} mm3; pre-thread blank or tool access required",
                            fmt_g(volume_tol)
                        ))));
                    }

                    for f in fixtures {
                        if occupancy_common_volume(f, &cutter, None)? > volume_tol
                            || common_volume_sweep(&holder, f)? > volume_tol
                        {
                            return Err(SweepError::Sc(ScError::ValueError(
                                "Thread cutter/holder intersects protected grip clearance"
                                    .to_string(),
                            )));
                        }
                    }

                    let protected_opt: Option<TopoDS_Shape> = if let Some(ref mut w) = windows {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &empty_loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        meas.run("original_window", &mut progress, |_p, _dl| {
                            Ok(w.get(&cutter, bound)?)
                        })?
                    } else {
                        Some(current_original.clone())
                    };

                    let mut loc = JsonMap::new();
                    loc.insert("start".to_string(), Value::from(start_idx));
                    loc.insert("pass".to_string(), Value::from(pass_idx));
                    loc.insert("segment".to_string(), Value::from(k as i64));
                    loc.insert("segments".to_string(), Value::from(count as i64));
                    loc.insert("feed_leg".to_string(), Value::from(feed_leg as i64));
                    loc.insert("motion_endpoints".to_string(), ends_val(ends));

                    let decision = {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        evaluate_segment_contact(
                            &current_original,
                            &cutter,
                            &profile_zr,
                            ends,
                            bound,
                            angular_step,
                            protected_opt.as_ref(),
                            target_annulus,
                            fixtures,
                            profile_error,
                            volume_tol,
                            Some(volume_tol - loss_bound_acc),
                            ir.get("allowance_mm").and_then(Value::as_f64) == Some(0.0),
                            progress
                                .as_mut()
                                .map(|cb| &mut **cb as &mut dyn FnMut(&str)),
                            Some(&mut meas),
                            diagnostics,
                            tool_basis,
                            Some(&loc),
                        )?
                    };

                    let mut lsd = JsonMap::new();
                    for key in [
                        "verdict",
                        "intended_contact_established",
                        "clearance_mm",
                        "error_bound_mm",
                        "gouge_mm3",
                        "inconclusive_clearance",
                        "stock_removal",
                        "angular_step_deg",
                    ] {
                        if let Some(v) = decision.data.get(key) {
                            lsd.insert(key.to_string(), v.clone());
                        }
                    }
                    result.insert("last_segment_decision".to_string(), Value::Object(lsd));
                    result.insert(
                        "finished_thread_geometry_verified".to_string(),
                        Value::Bool(false),
                    );

                    if decision
                        .data
                        .get("contact_accepted")
                        .and_then(Value::as_bool)
                        .unwrap_or(false)
                    {
                        if let Some(proof_obj) =
                            decision.data.get("proof").and_then(Value::as_object)
                        {
                            if !proof_obj.is_empty() {
                                let inner_proof = proof_obj
                                    .get("proof")
                                    .and_then(Value::as_object)
                                    .unwrap_or(proof_obj);
                                let loss = inner_proof
                                    .get("possible_loss_bound_mm3")
                                    .and_then(Value::as_f64)
                                    .unwrap_or(0.0)
                                    + decision
                                        .data
                                        .get("gouge_mm3")
                                        .and_then(Value::as_f64)
                                        .unwrap_or(0.0);
                                loss_bound_acc += loss;
                                result.insert(
                                    "continuous_contact_loss_bound_mm3".to_string(),
                                    Value::from(loss_bound_acc),
                                );
                                if loss_bound_acc > volume_tol {
                                    return Err(SweepError::Sc(ScError::ValueError(
                                        "Accumulated continuous-contact loss bound exceeds the unchanged volume limit"
                                            .to_string(),
                                    )));
                                }
                                let proofs_arr = result
                                    .entry("intended_contact_proofs".to_string())
                                    .or_insert_with(|| Value::Array(Vec::new()));
                                if let Some(arr) = proofs_arr.as_array_mut() {
                                    arr.push(Value::Object(proof_obj.clone()));
                                }
                                let sm = proof_obj
                                    .get("stock_model")
                                    .and_then(Value::as_str)
                                    .unwrap_or("Nominal ruled sweep");
                                result.insert(
                                    "contact_stock_model".to_string(),
                                    Value::String(format!(
                                        "{sm} intersected with tool-derived continuous radial bounds; not exact helicoidal stock"
                                    )),
                                );
                                result.insert(
                                    "contact_association_revision".to_string(),
                                    Value::String(ASSOCIATION_SEMANTICS.to_string()),
                                );
                            }
                        }
                    }

                    bound = decision
                        .data
                        .get("error_bound_mm")
                        .and_then(Value::as_f64)
                        .unwrap_or(bound);
                    let removal_cutter = decision.removal_cutter.unwrap_or(cutter);

                    if let Some(exc) = decision.volume_unresolved {
                        if let Some(fc) = decision.data.get("failed_check") {
                            result.insert("failed_check".to_string(), fc.clone());
                        }
                        result.insert(
                            "verification_verdict".to_string(),
                            Value::String("contact_unresolved".to_string()),
                        );
                        return Err(SweepError::VolumeUnresolved(exc));
                    }
                    let verdict = decision
                        .data
                        .get("verdict")
                        .and_then(Value::as_str)
                        .unwrap_or("");
                    if verdict == "collision_established" {
                        if let Some(fc) = decision.data.get("failed_check") {
                            result.insert("failed_check".to_string(), fc.clone());
                        }
                        result.insert(
                            "verification_verdict".to_string(),
                            Value::String("collision_established".to_string()),
                        );
                        let gouge = decision
                            .data
                            .get("gouge_mm3")
                            .and_then(Value::as_f64)
                            .unwrap_or(0.0);
                        return Err(SweepError::Sc(ScError::ValueError(format!(
                            "Thread cutter gouges original STEP: {gouge:.6} mm3 > {} mm3",
                            fmt_g(volume_tol)
                        ))));
                    }
                    if verdict == "contact_unresolved" {
                        if let Some(fc) = decision.data.get("failed_check") {
                            result.insert("failed_check".to_string(), fc.clone());
                        }
                        result.insert(
                            "verification_verdict".to_string(),
                            Value::String("contact_unresolved".to_string()),
                        );
                        let shown = decision
                            .data
                            .get("clearance_mm")
                            .and_then(Value::as_f64)
                            .unwrap_or(0.0);
                        let fc_check = decision
                            .data
                            .get("failed_check")
                            .and_then(Value::as_object)
                            .and_then(|m| m.get("check"))
                            .and_then(Value::as_str);
                        if fc_check == Some("continuous_fixture_clearance") {
                            return Err(SweepError::Sc(ScError::ValueError(format!(
                                "Continuous fixture clearance unresolved: {shown:.6} mm <= {bound:.6} mm"
                            ))));
                        }
                        return Err(SweepError::Sc(ScError::ValueError(format!(
                            "Continuous cutter clearance unresolved: {shown:.6} mm <= sweep error {bound:.6} mm"
                        ))));
                    }

                    let next_stock = {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &empty_loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        meas.run("stock_cut", &mut progress, |p, _dl| {
                            cut_occupancy(&current_stock, &removal_cutter, p)
                        })?
                    };
                    if let Some(lsd) = result
                        .get_mut("last_segment_decision")
                        .and_then(Value::as_object_mut)
                    {
                        lsd.insert(
                            "stock_removal".to_string(),
                            Value::String("accepted".to_string()),
                        );
                    }
                    let before = _volume(&current_stock)?;
                    let after = _volume(&next_stock)?;
                    if after > before + volume_tol {
                        return Err(SweepError::Sc(ScError::ValueError(
                            "Nonmonotone stock Boolean".to_string(),
                        )));
                    }
                    let mut hist_entry = JsonMap::new();
                    hist_entry.insert("start".to_string(), Value::from(start_idx));
                    hist_entry.insert("pass".to_string(), Value::from(pass_idx));
                    hist_entry.insert("stock_volume_mm3".to_string(), Value::from(after));
                    hist_entry.insert("removed_mm3".to_string(), Value::from(before - after));
                    let hist_len =
                        if let Some(h) = result.get_mut("history").and_then(Value::as_array_mut) {
                            h.push(Value::Object(hist_entry));
                            h.len()
                        } else {
                            0
                        };
                    current_stock = next_stock;

                    let mut vp = JsonMap::new();
                    vp.insert("cut_segments".to_string(), Value::from(hist_len as i64));
                    vp.insert("stock_volume_mm3".to_string(), Value::from(after));
                    vp.insert("start_index".to_string(), Value::from(start_idx));
                    vp.insert("pass_index".to_string(), Value::from(pass_idx));
                    vp.insert("motion_endpoints".to_string(), ends_val(ends));
                    vp.insert(
                        "scope".to_string(),
                        Value::String(
                            "Verified cut prefix only; operation/return and NC are not yet verified"
                                .to_string(),
                        ),
                    );
                    result.insert("verified_prefix".to_string(), Value::Object(vp.clone()));
                    result.insert(
                        "timings_seconds".to_string(),
                        Value::Object(timings.clone()),
                    );
                    result.insert(
                        "native_call_counts".to_string(),
                        Value::Object(call_counts.clone()),
                    );
                    if let Some(cb) = checkpoint.as_mut() {
                        cb(&vp, &timings);
                    }
                    if let Some(ref mut j) = journal {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &empty_loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        meas.run("checkpoint_save", &mut progress, |_p, _dl| {
                            Ok(j.save(
                                pass_cursor,
                                "cut",
                                &current_stock,
                                &result,
                                Some(k),
                                Some(feed_leg),
                            )?)
                        })?;
                    }
                }
            }

            let jpath = journal.as_deref().map(|j| j.path());
            let ctx = build_timeout_details(
                "checkpoint_save",
                None,
                cur_start,
                cur_pass,
                cur_segment,
                cur_segments,
                cur_feed_leg,
                jpath,
            );
            let empty_loc = JsonMap::new();
            if let Some(ref mut j) = journal {
                result.insert(
                    "timings_seconds".to_string(),
                    Value::Object(timings.clone()),
                );
                result.insert(
                    "native_call_counts".to_string(),
                    Value::Object(call_counts.clone()),
                );
                let mut meas = MeasureState {
                    timings: &mut timings,
                    call_counts: Some(&mut call_counts),
                    native_limit,
                    attempt_deadline,
                    location: &empty_loc,
                    current_check: Some(&mut cur_check),
                    timeout_context: Some(&ctx),
                };
                meas.run("checkpoint_save", &mut progress, |_p, _dl| {
                    Ok(j.save(pass_cursor, "return", &current_stock, &result, None, None)?)
                })?;
            }

            let last_pt = *points.last().unwrap();
            for poly in [&profile_zr, &holder_zr] {
                let env_shape = envelope(poly, last_pt, return_point)?;
                if !outside_initial_stock(poly, last_pt, return_point) {
                    let hit = {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &empty_loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        meas.run("return_stock_common", &mut progress, |_p, _dl| {
                            common_volume_sweep(&env_shape, &current_stock)
                        })?
                    };
                    if hit > volume_tol {
                        return Err(SweepError::Sc(ScError::ValueError(
                            "Final return collides with replayed stock".to_string(),
                        )));
                    }
                }
                for f in fixtures {
                    let hit = {
                        let mut meas = MeasureState {
                            timings: &mut timings,
                            call_counts: Some(&mut call_counts),
                            native_limit,
                            attempt_deadline,
                            location: &empty_loc,
                            current_check: Some(&mut cur_check),
                            timeout_context: Some(&ctx),
                        };
                        meas.run("return_fixture_common", &mut progress, |_p, _dl| {
                            common_volume_sweep(&env_shape, f)
                        })?
                    };
                    if hit > volume_tol {
                        return Err(SweepError::Sc(ScError::ValueError(
                            "Final return intersects retained grip/fixture".to_string(),
                        )));
                    }
                }
            }
            pos = Some(return_point);
            if let Some(ref mut j) = journal {
                result.insert(
                    "timings_seconds".to_string(),
                    Value::Object(timings.clone()),
                );
                result.insert(
                    "native_call_counts".to_string(),
                    Value::Object(call_counts.clone()),
                );
                let mut meas = MeasureState {
                    timings: &mut timings,
                    call_counts: Some(&mut call_counts),
                    native_limit,
                    attempt_deadline,
                    location: &empty_loc,
                    current_check: Some(&mut cur_check),
                    timeout_context: Some(&ctx),
                };
                meas.run("checkpoint_save", &mut progress, |_p, _dl| {
                    Ok(j.save(pass_cursor + 1, "next", &current_stock, &result, None, None)?)
                })?;
            }
        }

        let removed = initial - _volume(&current_stock)?;
        if removed <= volume_tol {
            return Err(SweepError::Sc(ScError::ValueError(
                "Thread motion removed no stock".to_string(),
            )));
        }

        let jpath = journal.as_deref().map(|j| j.path());
        let ctx = build_timeout_details(
            "final_excess_cut",
            None,
            cur_start,
            cur_pass,
            cur_segment,
            cur_segments,
            cur_feed_leg,
            jpath,
        );
        let empty_loc = JsonMap::new();
        let excess_shape = {
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("final_excess_cut", &mut progress, |_p, _dl| {
                boolean_many_sweep("cut", &current_stock, &[&current_original])
            })?
        };
        let missing_shape = {
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("final_missing_cut", &mut progress, |_p, _dl| {
                boolean_many_sweep("cut", &current_original, &[&current_stock])
            })?
        };
        let excess = established_abs_volume(Some(&excess_shape), "remaining_to_original")?;
        let missing = established_abs_volume(Some(&missing_shape), "original_missing")?;
        let final_vol = _volume(&current_stock)?;
        result.insert("ok".to_string(), Value::Bool(true));
        result.insert("initial_volume_mm3".to_string(), Value::from(initial));
        result.insert("final_volume_mm3".to_string(), Value::from(final_vol));
        result.insert("removed_volume_mm3".to_string(), Value::from(removed));
        result.insert(
            "continuous_sweep_error_bound_verified".to_string(),
            Value::Bool(true),
        );
        result.insert("remaining_to_original_mm3".to_string(), Value::from(excess));
        result.insert("original_missing_mm3".to_string(), Value::from(missing));
        result.insert(
            "final_comparison_method".to_string(),
            Value::String("explicit validated bidirectional OCC differences".to_string()),
        );
        if missing > volume_tol {
            return Err(SweepError::Sc(ScError::ValueError(format!(
                "Accumulated original STEP loss: {missing:.6} mm3 > {} mm3",
                fmt_g(volume_tol)
            ))));
        }

        let (region, axial_region, scope) = thread_completion_region(ir, &current_stock)?;
        let reg_excess = {
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("region_excess_common", &mut progress, |_p, _dl| {
                region_leftover_volume(&current_stock, &current_original, &region, "region_excess")
            })?
        };
        let reg_missing = {
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("region_missing_common", &mut progress, |_p, _dl| {
                region_leftover_volume(&current_original, &current_stock, &region, "region_missing")
            })?
        };
        let axial_excess = {
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("region_axial_excess_common", &mut progress, |_p, _dl| {
                region_leftover_volume(
                    &current_stock,
                    &current_original,
                    &axial_region,
                    "region_axial_excess",
                )
            })?
        };
        let deferred = (0.0_f64).max(axial_excess - reg_excess);
        let mod_ext = scope["modeled_axial_extent_mm"].as_array().unwrap();
        let low = val_f64(&mod_ext[0])?;
        let high = val_f64(&mod_ext[1])?;
        let scope_side = scope["side"].as_str().unwrap_or("");
        let req_rad = scope["required_radial_scope_mm"].as_array().unwrap();
        let modeled_thread_region = if scope_side == "external" {
            let root = val_f64(&req_rad[0])?;
            _cut(&axial_region, &_cylinder(root, low - 1.0, high + 1.0)?)?
        } else {
            let crest = val_f64(&req_rad[1])?;
            _boolean(
                "common",
                &axial_region,
                &_cylinder(crest, low - 1.0, high + 1.0)?,
            )?
        };
        let modeled_thread_excess = {
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run(
                "region_modeled_thread_excess_common",
                &mut progress,
                |_p, _dl| {
                    region_leftover_volume(
                        &current_stock,
                        &current_original,
                        &modeled_thread_region,
                        "region_modeled_thread_excess",
                    )
                },
            )?
        };
        let later_excess = (0.0_f64).max(axial_excess - modeled_thread_excess);
        let deferred_thread_excess = (0.0_f64).max(axial_excess - reg_excess - later_excess);

        let tc_ok = reg_excess <= volume_tol && reg_missing <= volume_tol;
        let mut tc = JsonMap::new();
        tc.insert("ok".to_string(), Value::Bool(tc_ok));
        tc.insert("excess_mm3".to_string(), Value::from(reg_excess));
        tc.insert("missing_mm3".to_string(), Value::from(reg_missing));
        tc.insert("volume_limit_mm3".to_string(), Value::from(volume_tol));
        tc.insert("volume_established".to_string(), Value::Bool(true));
        tc.insert(
            "deferred_to_later_operations_mm3".to_string(),
            Value::from(deferred),
        );
        tc.insert(
            "reserved_other_operation_material_mm3".to_string(),
            Value::from(later_excess),
        );
        tc.insert(
            "reserved_thread_end_material_mm3".to_string(),
            Value::from(deferred_thread_excess),
        );
        for (k, v) in &scope {
            tc.insert(k.clone(), v.clone());
        }
        tc.insert(
            "scope".to_string(),
            Value::String(
                "Original STEP within operation-owned axial/radial region; nominal OCC solids, not manufacturing tolerance conformity"
                    .to_string(),
            ),
        );
        result.insert("target_comparison".to_string(), Value::Object(tc));

        let synchronized = !passes.is_empty()
            && passes.iter().all(|p| {
                p.as_object()
                    .and_then(|m| m.get("entry_mode"))
                    .and_then(Value::as_str)
                    == Some("synchronized")
            });
        let req_ax = scope["required_axial_scope_mm"].as_array().unwrap();
        let req_lo = val_f64(&req_ax[0])?;
        let req_hi = val_f64(&req_ax[1])?;
        let end_scope_expected = synchronized && (req_lo > low + 1e-9 || req_hi < high - 1e-9);

        let check_direct = tc_ok;
        let check_err = true;
        let check_gouge = missing <= volume_tol;
        let check_end = deferred_thread_excess <= volume_tol || end_scope_expected;
        let mut checks = JsonMap::new();
        checks.insert(
            "direct_geometry_replay".to_string(),
            Value::Bool(check_direct),
        );
        checks.insert(
            "continuous_sweep_error_bound".to_string(),
            Value::Bool(check_err),
        );
        checks.insert("original_STEP_gouge".to_string(), Value::Bool(check_gouge));
        checks.insert(
            "modeled_thread_end_material".to_string(),
            Value::Bool(check_end),
        );
        checks.insert(
            "independent_NC_reconstruction".to_string(),
            Value::Bool(false),
        );
        result.insert("finished_thread_checks".to_string(), Value::Object(checks));

        let geom_verified = check_direct && check_err && check_gouge && check_end;
        result.insert(
            "finished_thread_geometry_verified".to_string(),
            Value::Bool(geom_verified),
        );
        result.insert(
            "full_modeled_thread_geometry_verified".to_string(),
            Value::Bool(geom_verified && deferred_thread_excess <= volume_tol),
        );
        result.insert("finished_thread_verified".to_string(), Value::Bool(false));

        if let Some(ref mut j) = journal {
            result.insert(
                "timings_seconds".to_string(),
                Value::Object(timings.clone()),
            );
            result.insert(
                "native_call_counts".to_string(),
                Value::Object(call_counts.clone()),
            );
            let mut meas = MeasureState {
                timings: &mut timings,
                call_counts: Some(&mut call_counts),
                native_limit,
                attempt_deadline,
                location: &empty_loc,
                current_check: Some(&mut cur_check),
                timeout_context: Some(&ctx),
            };
            meas.run("checkpoint_save", &mut progress, |_p, _dl| {
                Ok(j.save(
                    passes.len(),
                    "complete",
                    &current_stock,
                    &result,
                    None,
                    None,
                )?)
            })?;
        }
        Ok(())
    })();

    let blocking_operation = |res: &JsonMap<String, Value>| -> String {
        if let (Some(st), Some(pa), Some(seg), Some(segs)) =
            (cur_start, cur_pass, cur_segment, cur_segments)
        {
            return format!("{side_str} {kind_str} start {st}, pass {pa}, segment {seg} of {segs}");
        }
        let check = res
            .get("failed_check")
            .and_then(Value::as_object)
            .and_then(|m| m.get("check"))
            .and_then(Value::as_str);
        if check == Some("holder_original_STEP_collision") {
            return format!("{side_str} {kind_str} holder against original STEP");
        }
        format!("{side_str} {kind_str}")
    };

    if let Err(err) = run {
        match err {
            SweepError::Timeout(e) => {
                result.insert("ok".to_string(), Value::Bool(false));
                result.insert(
                    "finished_thread_geometry_verified".to_string(),
                    Value::Bool(false),
                );
                result.insert("finished_thread_verified".to_string(), Value::Bool(false));
                let mut details = e.details.clone();
                details
                    .entry("start".to_string())
                    .or_insert_with(|| cur_start.map(Value::from).unwrap_or(Value::Null));
                details
                    .entry("pass".to_string())
                    .or_insert_with(|| cur_pass.map(Value::from).unwrap_or(Value::Null));
                details
                    .entry("segment".to_string())
                    .or_insert_with(|| cur_segment.map(Value::from).unwrap_or(Value::Null));
                details
                    .entry("segments".to_string())
                    .or_insert_with(|| cur_segments.map(Value::from).unwrap_or(Value::Null));
                details.entry("last_check".to_string()).or_insert_with(|| {
                    Value::String(
                        cur_check
                            .clone()
                            .unwrap_or_else(|| "original_distance".to_string()),
                    )
                });
                details.insert(
                    "timeout_means".to_string(),
                    Value::String("incomplete".to_string()),
                );
                details.insert(
                    "remaining_cuts".to_string(),
                    Value::String("unverified".to_string()),
                );
                result.insert("verification_timeout".to_string(), Value::Object(details));
                result.insert(
                    "verification_verdict".to_string(),
                    Value::String("timeout".to_string()),
                );
                let msg = e.message;
                if let Some(iss) = result.get_mut("issues").and_then(Value::as_array_mut) {
                    iss.push(Value::String(msg.clone()));
                }
                let blk = blocking_operation(&result);
                result.insert("blocking_operation".to_string(), Value::String(blk));
                result.insert(
                    "blocking_reason".to_string(),
                    Value::String(format!(
                        "{msg} Timeout is incomplete verification, not a collision or a successful cut."
                    )),
                );
                result.insert(
                    "scope".to_string(),
                    Value::String(
                        "Verified cut prefix only; remaining motion is unverified. Timeout is not a collision or a successful cut."
                            .to_string(),
                    ),
                );
            }
            SweepError::VolumeUnresolved(e) => {
                result.insert("ok".to_string(), Value::Bool(false));
                result.insert(
                    "finished_thread_geometry_verified".to_string(),
                    Value::Bool(false),
                );
                result.insert("finished_thread_verified".to_string(), Value::Bool(false));
                let msg = e.message.clone();
                if let Some(iss) = result.get_mut("issues").and_then(Value::as_array_mut) {
                    iss.push(Value::String(msg.clone()));
                }
                let blk = blocking_operation(&result);
                result.insert("blocking_operation".to_string(), Value::String(blk));
                result.insert("blocking_reason".to_string(), Value::String(msg));
                result.insert(
                    "last_check".to_string(),
                    cur_check.clone().map(Value::String).unwrap_or(Value::Null),
                );
                result.insert("volume_unresolved".to_string(), volume_unresolved_map(&e));
                let tc_entry = result
                    .entry("target_comparison".to_string())
                    .or_insert_with(|| Value::Object(JsonMap::new()));
                if let Some(tc_map) = tc_entry.as_object_mut() {
                    tc_map.insert("volume_established".to_string(), Value::Bool(false));
                    tc_map.insert("ok".to_string(), Value::Bool(false));
                }
            }
            SweepError::Sc(e) => {
                result.insert("ok".to_string(), Value::Bool(false));
                result.insert(
                    "finished_thread_geometry_verified".to_string(),
                    Value::Bool(false),
                );
                result.insert("finished_thread_verified".to_string(), Value::Bool(false));
                let msg = e.message().to_string();
                if let Some(iss) = result.get_mut("issues").and_then(Value::as_array_mut) {
                    iss.push(Value::String(msg.clone()));
                }
                let blk = blocking_operation(&result);
                result.insert("blocking_operation".to_string(), Value::String(blk));
                result.insert("blocking_reason".to_string(), Value::String(msg));
                result.insert(
                    "last_check".to_string(),
                    cur_check.clone().map(Value::String).unwrap_or(Value::Null),
                );
            }
        }
    }

    result.insert("timings_seconds".to_string(), Value::Object(timings));
    result.insert("native_call_counts".to_string(), Value::Object(call_counts));

    if prefix_stopped || !result.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        result.insert(
            "finished_thread_geometry_verified".to_string(),
            Value::Bool(false),
        );
    }
    if let Some(j) = journal {
        let jpath = j.path();
        result.insert(
            "journal_path".to_string(),
            Value::String(jpath.to_string_lossy().into_owned()),
        );
        result.insert(
            "preserved_checkpoint".to_string(),
            preserved_checkpoint(Some(jpath)).unwrap_or(Value::Null),
        );
    }
    (result, current_stock)
}
