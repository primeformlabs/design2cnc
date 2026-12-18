//! Full-revolution turning replay on the meridian section (step-classifier#52).
//!
//! A full spindle revolution of a cutter or holder section about the spindle axis is a
//! solid of revolution. When the stock and the protected target are solids of revolution
//! too, every occupancy test and every cut of turning_solid_replay.replay equals the same
//! test on the half-plane (Z, R) sections: volume = 2*pi * first moment of area about the
//! axis (Pappus). This module runs those tests in 2D and revolves the final section once.
//!
//! It answers only when every occupancy is clearly empty and every Boolean succeeds without
//! warnings. On any doubt it returns None and the caller runs the 3D replay, so a failed
//! check keeps the verdict and issue text of the 3D replay. A section is known only for a
//! cylinder blank, for stock that this module produced, and for a target whose section
//! reconstruction was verified (registry keyed by the B-rep checksum).
//! Ported 1:1 from `lathe_cam/meridian_replay.py`.

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::sync::{LazyLock, Mutex};

use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Common, BRepAlgoAPI_Cut};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepTools::breptools;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::GProp::GProp_GProps;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sha256_hex, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64, MotionStream, ToolContract};
use crate::geometry_service::{
    register_meridian_compare, GeometryServiceResult, ACCEPTANCE_BUDGETS,
};
use crate::material_regions::revolve_section;
use crate::region_replay::sweep_polygon;
use crate::teaching_replay::rectangle;
use crate::tooling::known;
use crate::turning_arcs::{
    circular_nose_radius, positive_radius_section, rounded_insert_geometry, sweep_arc_polygon,
    sweep_cutting_tool,
};
use crate::turning_solid_replay::{holder_section, SolidReplayResult};
use crate::turning_strategies::cutting_polygon;
use crate::volume_check::{BooleanAlgo, _alerts, ACCEPTANCE_MM3};

// The 3D replay accepts up to 1e-6 mm3 of common volume; the 2D path decides clear cases only.
pub const EMPTY_MM3: f64 = 1e-9;
pub const BALANCE_RELATIVE: f64 = 1e-10;
/// Relative balance bound for 3D adaptive solid quadrature (`volume_check::REFINE_EPS` refines to 1e-7,
/// so summing 3 solid uncertainty bounds can legitimately reach ~2e-7 * V even when |balance| ~ 1e-9 mm3).
pub const SOLID_BALANCE_RELATIVE: f64 = 5e-7;
pub const SCOPE: &str = "finite_full_revolution_cutter_on_actual_3d_stock";
pub const _LIMIT: usize = 512;

// OCC reports BadPositioning when a section has edges shorter than its tolerance range (the polygon of a nose
// radius sweep has 0.014 mm edges), and NotSplittableEdge for such an edge on a shared boundary. The result can
// still be exact: a cut with only these warnings is accepted when the Pappus balance proves it
// (step-classifier#186, the aluminium collar).
pub const _BALANCE_PROVED_ALERTS: [&str; 2] = [
    "BOPAlgo_AlertBadPositioning",
    "BOPAlgo_AlertNotSplittableEdge",
];

pub type MeridianBasis = ((f64, f64, f64), (f64, f64, f64));
pub type MeridianEntry = (TopoDS_Shape, MeridianBasis, String);

struct RegistryState {
    objects: Vec<(TopoDS_Shape, TopoDS_Shape, MeridianBasis, String)>,
    texts: IndexMap<String, MeridianEntry>,
    meridian: i64,
    no_section: i64,
    meridian_conservation: i64,
    meridian_compare: i64,
    balance_proved_cuts: i64,
    doubt: IndexMap<String, i64>,
}

static STATE: LazyLock<Mutex<RegistryState>> = LazyLock::new(|| {
    Mutex::new(RegistryState {
        objects: Vec::new(),
        texts: IndexMap::new(),
        meridian: 0,
        no_section: 0,
        meridian_conservation: 0,
        meridian_compare: 0,
        balance_proved_cuts: 0,
        doubt: IndexMap::new(),
    })
});

/// Snapshot of diagnostic counts mirroring `meridian_replay.STATS`.
pub fn stats_snapshot() -> JsonMap<String, Value> {
    let guard = STATE.lock().unwrap();
    let mut doubt_map = JsonMap::new();
    for (k, &v) in &guard.doubt {
        doubt_map.insert(k.clone(), Value::from(v));
    }
    let mut out = JsonMap::new();
    out.insert("meridian".to_string(), Value::from(guard.meridian));
    out.insert("no_section".to_string(), Value::from(guard.no_section));
    out.insert("doubt".to_string(), Value::Object(doubt_map));
    if guard.meridian_conservation > 0 {
        out.insert(
            "meridian_conservation".to_string(),
            Value::from(guard.meridian_conservation),
        );
    }
    if guard.meridian_compare > 0 {
        out.insert(
            "meridian_compare".to_string(),
            Value::from(guard.meridian_compare),
        );
    }
    if guard.balance_proved_cuts > 0 {
        out.insert(
            "balance_proved_cuts".to_string(),
            Value::from(guard.balance_proved_cuts),
        );
    }
    out
}

/// The 2D path cannot decide; the 3D replay decides.
#[derive(Debug, Clone)]
pub struct _Doubt(pub String);

impl std::fmt::Display for _Doubt {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl From<ScError> for _Doubt {
    fn from(exc: ScError) -> Self {
        let msg = match exc {
            ScError::ValueError(m)
            | ScError::RuntimeError(m)
            | ScError::KeyError(m)
            | ScError::TypeError(m) => m,
            ScError::Custom { kind, message } if kind == "OccError" => message,
            other => other.to_string(),
        };
        Self(msg)
    }
}

fn parse_holder_polygon(v: &Value) -> Result<Vec<(f64, f64)>, _Doubt> {
    let arr = v
        .as_array()
        .ok_or_else(|| _Doubt("holder polygon must be array".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for p in arr {
        let pair = p
            .as_array()
            .ok_or_else(|| _Doubt("holder point must be array".to_string()))?;
        if pair.len() < 2 {
            return Err(_Doubt("holder point length < 2".to_string()));
        }
        let z = pair[0]
            .as_f64()
            .ok_or_else(|| _Doubt("holder z must be float".to_string()))?;
        let r = pair[1]
            .as_f64()
            .ok_or_else(|| _Doubt("holder r must be float".to_string()))?;
        out.push((z, r));
    }
    Ok(out)
}

// py: lathe_cam/meridian_replay.py::enabled @ 62f0d88eebd4
pub fn enabled() -> bool {
    register_meridian_compare(compare);
    std::env::var("LATHE_CAM_MERIDIAN_REPLAY")
        .map(|v| v != "0")
        .unwrap_or(true)
}

// py: lathe_cam/meridian_replay.py::_key @ 4f857186d9db
pub fn _key(shape: &TopoDS_Shape) -> ScResult<String> {
    let text =
        breptools::WriteToString(shape).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    Ok(py_sha256_hex(text.as_bytes()))
}

// py: lathe_cam/meridian_replay.py::_basis @ ab58dfd3d353
pub fn _basis(origin: (f64, f64, f64), axis: (f64, f64, f64)) -> MeridianBasis {
    (origin, axis)
}

// py: lathe_cam/meridian_replay.py::_remember @ 0986de223225
pub fn _remember(shape: &TopoDS_Shape, section: &TopoDS_Shape, basis: MeridianBasis, kind: &str) {
    let mut guard = STATE.lock().unwrap();
    guard
        .objects
        .push((shape.clone(), section.clone(), basis, kind.to_string()));
    if guard.objects.len() > _LIMIT {
        let drop_n = guard.objects.len() - _LIMIT;
        guard.objects.drain(0..drop_n);
    }
}

// py: lathe_cam/meridian_replay.py::register @ 4ee6113d4758
pub fn register(
    shape: &TopoDS_Shape,
    section: &TopoDS_Shape,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    kind: &str,
) -> ScResult<String> {
    // Record that `shape` is exactly the revolution of `section` about this axis.
    //
    // `kind` 'target' marks the original part (from a verified section reconstruction);
    // a comparison with the target always stays in 3D (compare).
    register_meridian_compare(compare);
    let basis = _basis(origin, axis);
    _remember(shape, section, basis, kind);
    let key = _key(shape)?;
    let mut guard = STATE.lock().unwrap();
    guard.texts.shift_remove(&key);
    guard
        .texts
        .insert(key.clone(), (section.clone(), basis, kind.to_string()));
    while guard.texts.len() > _LIMIT {
        guard.texts.shift_remove_index(0);
    }
    Ok(key)
}

// py: lathe_cam/meridian_replay.py::_known @ 52cf28f71d8e
pub fn _known(shape: &TopoDS_Shape) -> Option<MeridianEntry> {
    // A mesh added later (volume or comparison checks) changes the B-rep text but not the
    // shape object, so the object test comes first.
    let guard = STATE.lock().unwrap();
    for (known_shape, section, basis, kind) in guard.objects.iter().rev() {
        if known_shape.IsSame(shape) {
            return Some((section.clone(), *basis, kind.clone()));
        }
    }
    None
}

// py: lathe_cam/meridian_replay.py::section_of @ 06b2ba81e268
pub fn section_of(
    shape: Option<&TopoDS_Shape>,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
) -> Option<TopoDS_Shape> {
    let shape = shape?;
    let entry = _known(shape).or_else(|| {
        let key = _key(shape).ok()?;
        let guard = STATE.lock().unwrap();
        guard.texts.get(&key).cloned()
    })?;
    if entry.1 != _basis(origin, axis) {
        return None;
    }
    Some(entry.0)
}

// py: lathe_cam/meridian_replay.py::remember_text @ f7a73bccef66
pub fn remember_text(shape: &TopoDS_Shape, text_sha256: &str) -> bool {
    // The artifact store wrote `shape` as this text (StockArtifacts.put).
    let entry = _known(shape);
    if let Some(entry) = entry {
        let mut guard = STATE.lock().unwrap();
        guard.texts.shift_remove(text_sha256);
        guard.texts.insert(text_sha256.to_string(), entry);
        return true;
    }
    false
}

// py: lathe_cam/meridian_replay.py::remember_read @ 58ab9798accb
pub fn remember_read(shape: &TopoDS_Shape, text_sha256: &str) -> bool {
    // The artifact store read `shape` from this verified text (StockArtifacts.get).
    let entry = {
        let guard = STATE.lock().unwrap();
        guard.texts.get(text_sha256).cloned()
    };
    if let Some((sec, basis, kind)) = entry {
        _remember(shape, &sec, basis, &kind);
        return true;
    }
    false
}

// py: lathe_cam/meridian_replay.py::conservation @ ceb93e3b0d25
pub fn conservation(
    before: Option<&TopoDS_Shape>,
    after: Option<&TopoDS_Shape>,
) -> Option<JsonMap<String, Value>> {
    // verify_material_conservation for two registered stocks on one axis: no added material, and
    // V(before) - V(after) - V(before - after) = 0 on the sections (Pappus).
    //
    // Returns None (the 3D check decides) for an unknown shape or anything but a clear pass.
    if !enabled() {
        return None;
    }
    let (Some(before), Some(after)) = (before, after) else {
        return None;
    };
    let lookup = |s: &TopoDS_Shape| -> Option<MeridianEntry> {
        _known(s).or_else(|| {
            let k = _key(s).ok()?;
            let guard = STATE.lock().unwrap();
            guard.texts.get(&k).cloned()
        })
    };
    let run = (|| -> Result<Option<JsonMap<String, Value>>, _Doubt> {
        let first = lookup(before);
        let second = lookup(after);
        let (Some(first), Some(second)) = (first, second) else {
            return Ok(None);
        };
        if first.1 != second.1 || first.2 == "target" || second.2 == "target" {
            return Ok(None);
        }
        let initial = revolved_volume(&first.0)?;
        let final_v = revolved_volume(&second.0)?;
        let removed = revolved_volume(&_boolean("cut", &first.0, &second.0)?)?;
        let added = revolved_volume(&_boolean("cut", &second.0, &first.0)?)?;
        let balance = initial - final_v - removed;
        // Three revolved volumes of a large part carry a float error near 1e-11 of the volume: the limit grows
        // with it, so a 0.1 m3 part is not sent to the slower, noisier 3D check (step-classifier#175, L1-403).
        // A loose slug or a missing ring is many orders larger.
        let limit = ACCEPTANCE_MM3.max(BALANCE_RELATIVE * initial);
        if added > EMPTY_MM3 || balance.abs() > limit {
            return Ok(None);
        }
        {
            let mut guard = STATE.lock().unwrap();
            guard.meridian_conservation += 1;
        }
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(true));
        out.insert("status".to_string(), Value::String("passed".to_string()));
        out.insert("balance_mm3".to_string(), Value::from(balance));
        out.insert("uncertainty_mm3".to_string(), Value::from(0.0));
        out.insert("added_mm3".to_string(), Value::from(added));
        out.insert("limit_mm3".to_string(), Value::from(limit));
        out.insert(
            "scope".to_string(),
            Value::String("meridian_section_balance".to_string()),
        );
        out.insert(
            "method".to_string(),
            Value::String("meridian_section".to_string()),
        );
        Ok(Some(out))
    })();
    run.ok().flatten()
}

// py: lathe_cam/meridian_replay.py::compare @ 3bc5df90e5cc
pub fn compare(
    original: &TopoDS_Shape,
    reconstructed: &TopoDS_Shape,
) -> Option<GeometryServiceResult> {
    // compare_solids for two registered stocks on one axis, when their sections agree.
    //
    // Returns None (the 3D comparison decides) for a target, an unknown shape, or any
    // difference above the empty-volume budget: only clear agreement is decided here.
    if !enabled() || original.IsNull() || reconstructed.IsNull() {
        return None;
    }
    let lookup = |s: &TopoDS_Shape| -> Option<MeridianEntry> {
        _known(s).or_else(|| {
            let k = _key(s).ok()?;
            let guard = STATE.lock().unwrap();
            guard.texts.get(&k).cloned()
        })
    };
    let run = (|| -> Result<Option<GeometryServiceResult>, _Doubt> {
        let first = lookup(original);
        let second = lookup(reconstructed);
        let (Some(first), Some(second)) = (first, second) else {
            return Ok(None);
        };
        if first.1 != second.1 || first.2 != "stock" || second.2 != "stock" {
            return Ok(None);
        }
        let empty = ACCEPTANCE_BUDGETS
            .iter()
            .find(|&&(k, _)| k == "boolean_empty_volume_mm3")
            .map(|&(_, v)| v)
            .unwrap_or(1e-3);
        let missing = revolved_volume(&_boolean("cut", &first.0, &second.0)?)?;
        let excess = revolved_volume(&_boolean("cut", &second.0, &first.0)?)?;
        if missing > empty || excess > empty {
            return Ok(None);
        }
        {
            let mut guard = STATE.lock().unwrap();
            guard.meridian_compare += 1;
        }
        let side = |volume: f64| -> Value {
            let mut m = JsonMap::new();
            m.insert("op_status".to_string(), Value::String("ok".to_string()));
            m.insert("volume_mm3".to_string(), Value::from(volume));
            m.insert("max_extent_mm".to_string(), Value::from(0.0));
            m.insert(
                "method".to_string(),
                Value::String("meridian_section".to_string()),
            );
            Value::Object(m)
        };
        let mut budgets = JsonMap::new();
        for (k, v) in ACCEPTANCE_BUDGETS {
            budgets.insert(k.to_string(), Value::from(v));
        }
        let mut res =
            GeometryServiceResult::new("ok", "boolean_within_acceptance_or_empty_agreement");
        res.diagnostics.insert(
            "original_volume_mm3".to_string(),
            Value::from(revolved_volume(&first.0)?),
        );
        res.diagnostics.insert("missing".to_string(), side(missing));
        res.diagnostics.insert("excess".to_string(), side(excess));
        res.diagnostics
            .insert("missing_empty_agreement".to_string(), Value::Bool(true));
        res.diagnostics
            .insert("excess_empty_agreement".to_string(), Value::Bool(true));
        res.diagnostics
            .insert("acceptance_budgets".to_string(), Value::Object(budgets));
        res.diagnostics.insert(
            "method".to_string(),
            Value::String("meridian_section".to_string()),
        );
        res.payload
            .insert("agreement".to_string(), Value::Bool(true));
        Ok(Some(res))
    })();
    run.ok().flatten()
}

// py: lathe_cam/meridian_replay.py::register_cylinder @ 40de6371bc04
pub fn register_cylinder(
    shape: &TopoDS_Shape,
    z_min: f64,
    z_max: f64,
    radius: f64,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
) -> ScResult<String> {
    let rect = rectangle(z_min, z_max, 0.0, radius)?;
    register(shape, &rect, origin, axis, "stock")
}

// py: lathe_cam/meridian_replay.py::revolved_volume @ c3c40a3020da
pub fn revolved_volume(section: &TopoDS_Shape) -> Result<f64, _Doubt> {
    // Volume of the full revolution of a section with R >= 0 (Pappus).
    let mut props = GProp_GProps::new();
    brepgprop::SurfaceProperties(section, &mut props).map_err(|e| _Doubt(e.to_string()))?;
    let area = props.Mass().abs();
    if area == 0.0 {
        return Ok(0.0);
    }
    let com = props.CentreOfMass().map_err(|e| _Doubt(e.to_string()))?;
    let radius = com.Y();
    if radius < -1e-9 {
        return Err(_Doubt("negative-radius section".to_string()));
    }
    Ok(2.0 * PI * area * radius.max(0.0))
}

// py: lathe_cam/meridian_replay.py::_build @ b7cb050851ef
pub fn _build(
    kind: &str,
    a: &TopoDS_Shape,
    b: &TopoDS_Shape,
) -> Result<(TopoDS_Shape, BTreeSet<String>), _Doubt> {
    if kind == "common" {
        let mut op = BRepAlgoAPI_Common::new(a, b).map_err(|e| _Doubt(e.to_string()))?;
        op.Build().map_err(|e| _Doubt(e.to_string()))?;
        if !op.IsDone() || op.HasErrors() {
            return Err(_Doubt(format!("2D Boolean {kind} unresolved")));
        }
        let shape = op.Shape().map_err(|e| _Doubt(e.to_string()))?;
        let warnings: BTreeSet<String> = if op.HasWarnings() {
            _alerts(BooleanAlgo::Common(&op)).into_iter().collect()
        } else {
            BTreeSet::new()
        };
        Ok((shape, warnings))
    } else {
        let mut op = BRepAlgoAPI_Cut::new(a, b).map_err(|e| _Doubt(e.to_string()))?;
        op.Build().map_err(|e| _Doubt(e.to_string()))?;
        if !op.IsDone() || op.HasErrors() {
            return Err(_Doubt(format!("2D Boolean {kind} unresolved")));
        }
        let shape = op.Shape().map_err(|e| _Doubt(e.to_string()))?;
        let warnings: BTreeSet<String> = if op.HasWarnings() {
            _alerts(BooleanAlgo::Cut(&op)).into_iter().collect()
        } else {
            BTreeSet::new()
        };
        Ok((shape, warnings))
    }
}

// py: lathe_cam/meridian_replay.py::_boolean @ 2f83c6b0ace6
pub fn _boolean(kind: &str, a: &TopoDS_Shape, b: &TopoDS_Shape) -> Result<TopoDS_Shape, _Doubt> {
    let (shape, warnings) = _build(kind, a, b)?;
    let warnings_allowed = warnings
        .iter()
        .all(|w| _BALANCE_PROVED_ALERTS.contains(&w.as_str()));
    if !warnings.is_empty() && (kind != "cut" || !warnings_allowed) {
        return Err(_Doubt(format!("2D Boolean {kind} unresolved")));
    }
    // An empty Compound is the valid result of `cut(after, before)` when `after ⊆ before`
    // (conservation / equality checks). OpenCASCADE's BRepCheck_Analyzer treats an empty compound
    // as valid, whereas `sc_occ::BRepCheck_Analyzer` returns false on empty compounds.
    let is_empty_compound = !shape.IsNull()
        && matches!(shape.ShapeType(), sc_occ::TopAbs::TopAbs_COMPOUND)
        && !sc_occ::TopExp::TopExp_Explorer::new(&shape, sc_occ::TopAbs::TopAbs_VERTEX)
            .map_err(|e| _Doubt(e.to_string()))?
            .More();
    if kind == "cut"
        && !is_empty_compound
        && !BRepCheck_Analyzer::new(&shape)
            .map_err(|e| _Doubt(e.to_string()))?
            .IsValid()
    {
        return Err(_Doubt("2D cut result invalid".to_string()));
    }
    if !warnings.is_empty() {
        // V(a) = V(a - b) + V(a & b), and a - b adds nothing outside a.
        let (common, other) = _build("common", a, b)?;
        let (added, more) = _build("cut", &shape, a)?;
        let all_allowed = other
            .union(&more)
            .all(|w| _BALANCE_PROVED_ALERTS.contains(&w.as_str()));
        if !all_allowed {
            return Err(_Doubt("2D Boolean cut unresolved".to_string()));
        }
        let initial = revolved_volume(a)?;
        let balance = initial - revolved_volume(&shape)? - revolved_volume(&common)?;
        if revolved_volume(&added)? > EMPTY_MM3
            || balance.abs() > EMPTY_MM3.max(BALANCE_RELATIVE * initial)
        {
            return Err(_Doubt("2D Boolean cut unresolved".to_string()));
        }
        let mut guard = STATE.lock().unwrap();
        guard.balance_proved_cuts += 1;
    }
    Ok(shape)
}

// py: lathe_cam/meridian_replay.py::_box @ 21e1f811528e
pub fn _box(shape: &TopoDS_Shape) -> Result<Bnd_Box, _Doubt> {
    // A box that contains the section (BRepBndLib.Add is never smaller than the shape).
    let mut bnd = Bnd_Box::new();
    brepbndlib::Add(shape, &mut bnd).map_err(|e| _Doubt(e.to_string()))?;
    bnd.Enlarge(1e-6);
    Ok(bnd)
}

// py: lathe_cam/meridian_replay.py::_apart @ 7f64a630a323
pub fn _apart(
    shape: &TopoDS_Shape,
    obstacle: &TopoDS_Shape,
    obstacle_box: Option<&Bnd_Box>,
) -> Result<bool, _Doubt> {
    // True when the boxes do not overlap: then the common is empty, exactly.
    let sbox = _box(shape)?;
    match obstacle_box {
        Some(obox) => Ok(obox.IsOut(&sbox)),
        None => Ok(_box(obstacle)?.IsOut(&sbox)),
    }
}

// py: lathe_cam/meridian_replay.py::_empty @ 98df6c978edb
pub fn _empty(
    shape: &TopoDS_Shape,
    obstacle: &TopoDS_Shape,
    obstacle_box: Option<&Bnd_Box>,
) -> Result<(), _Doubt> {
    if _apart(shape, obstacle, obstacle_box)? {
        return Ok(());
    }
    if revolved_volume(&_boolean("common", shape, obstacle)?)? > EMPTY_MM3 {
        return Err(_Doubt("occupancy not clearly empty".to_string()));
    }
    Ok(())
}

// py: lathe_cam/meridian_replay.py::_unify @ 5715629d6867
pub fn _unify(section: &TopoDS_Shape) -> Result<TopoDS_Shape, _Doubt> {
    let mut unified = ShapeUpgrade_UnifySameDomain::new(section, true, true, false)
        .map_err(|e| _Doubt(e.to_string()))?;
    unified.Build().map_err(|e| _Doubt(e.to_string()))?;
    let shape = unified.Shape().map_err(|e| _Doubt(e.to_string()))?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| _Doubt(e.to_string()))?
        .IsValid()
    {
        return Err(_Doubt("unified stock section invalid".to_string()));
    }
    Ok(shape)
}

// py: lathe_cam/meridian_replay.py::replay @ 6d09a60d483f
#[allow(clippy::too_many_arguments)]
pub fn replay(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> Option<SolidReplayResult> {
    // The 3D replay's result from 2D sections, or None when the 3D replay must decide.
    if !enabled() {
        return None;
    }
    let section = section_of(Some(stock), origin, axis);
    let guard_sec = protected.and_then(|p| section_of(Some(p), origin, axis));
    // A fixture is decided in 2D only when it is a registered revolution (the live centre).
    let obstacles_opt: Vec<Option<TopoDS_Shape>> = fixtures
        .iter()
        .map(|f| section_of(Some(f), origin, axis))
        .collect();
    if section.is_none()
        || (protected.is_some() && guard_sec.is_none())
        || obstacles_opt.iter().any(Option::is_none)
    {
        let reason = if section.is_none() {
            "no stock section"
        } else if obstacles_opt.iter().any(Option::is_none) {
            "no fixture section"
        } else {
            "no target section"
        };
        let mut st = STATE.lock().unwrap();
        st.no_section += 1;
        *st.doubt.entry(reason.to_string()).or_insert(0) += 1;
        return None;
    }
    let obstacles: Vec<TopoDS_Shape> = obstacles_opt.into_iter().map(Option::unwrap).collect();
    match _replay(
        stream,
        section.unwrap(),
        guard_sec.as_ref(),
        tools,
        origin,
        axis,
        radial,
        &obstacles,
    ) {
        Ok(result) => {
            let mut st = STATE.lock().unwrap();
            st.meridian += 1;
            Some(result)
        }
        Err(exc) => {
            let reason: String = exc.0.chars().take(80).collect();
            let mut st = STATE.lock().unwrap();
            *st.doubt.entry(reason).or_insert(0) += 1;
            None
        }
    }
}

// py: lathe_cam/meridian_replay.py::_replay @ b1575ab9e67a
#[allow(clippy::too_many_arguments)]
pub fn _replay(
    stream: &MotionStream,
    mut current: TopoDS_Shape,
    guard: Option<&TopoDS_Shape>,
    tools: &IndexMap<String, ToolContract>,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
    obstacles: &[TopoDS_Shape],
) -> Result<SolidReplayResult, _Doubt> {
    // Mirror of turning_solid_replay.replay with 2D occupancies; a failure is a doubt.
    let mut position = stream.initial_position.clone();
    let mut history: Vec<JsonMap<String, Value>> = Vec::new();
    let mut cleared: BTreeSet<(
        Option<String>,
        ((PyFloat, PyFloat), (PyFloat, PyFloat)),
        String,
        Vec<(String, Option<PyFloat>)>,
    )> = BTreeSet::new();
    let mut current_box = _box(&current)?;
    let guard_box = match guard {
        Some(g) => Some(_box(g)?),
        None => None,
    };
    let mut obstacle_boxes: Vec<(&TopoDS_Shape, Bnd_Box)> = Vec::with_capacity(obstacles.len());
    for obs in obstacles {
        obstacle_boxes.push((obs, _box(obs)?));
    }
    if stream.current_identity()? != stream.content_sha256 {
        return Err(_Doubt("motion identity changed".to_string()));
    }
    for event in &stream.events {
        if event.kind == "dwell" {
            let tool_id = event
                .tool_id
                .as_deref()
                .ok_or_else(|| _Doubt("tool_id".to_string()))?;
            let tool = tools
                .get(tool_id)
                .ok_or_else(|| _Doubt(tool_id.to_string()))?;
            if tool.role.as_deref() == Some("form_knurl") {
                let seconds = event.parameters.get("seconds");
                if !known(seconds)
                    || !seconds.is_some_and(|s| finite(&s.value))
                    || seconds
                        .and_then(|s| s.value.as_f64())
                        .is_none_or(|v| v <= 0.0)
                {
                    return Err(_Doubt("positive knurl dwell required".to_string()));
                }
                let mut h = JsonMap::new();
                h.insert(
                    "event_id".to_string(),
                    Value::String(event.event_id.clone()),
                );
                h.insert("status".to_string(), Value::String("passed".to_string()));
                history.push(h);
                continue;
            }
        }
        let kind_ok = matches!(
            event.kind.as_str(),
            "rapid" | "linear" | "arc_cw" | "arc_ccw"
        );
        if !kind_ok || event.start != position || event.end.is_none() {
            return Err(_Doubt(
                "full-revolution linear turning motion required".to_string(),
            ));
        }
        let start_pt = event.start.as_ref().unwrap();
        let end_pt = event.end.as_ref().unwrap();
        let start_keys_ok = start_pt.linear_mm.len() == 2
            && start_pt.linear_mm.contains_key("Z")
            && start_pt.linear_mm.contains_key("R");
        let end_keys_ok = end_pt.linear_mm.len() == 2
            && end_pt.linear_mm.contains_key("Z")
            && end_pt.linear_mm.contains_key("R");
        if start_pt.frame_id != end_pt.frame_id
            || event.synchronization.is_some()
            || !start_pt.rotary_deg.is_empty()
            || !end_pt.rotary_deg.is_empty()
            || !start_keys_ok
            || !end_keys_ok
        {
            return Err(_Doubt(
                "full-revolution linear turning motion required".to_string(),
            ));
        }
        let (Some(az), Some(ar), Some(bz), Some(br)) = (
            start_pt.linear_mm["Z"],
            start_pt.linear_mm["R"],
            end_pt.linear_mm["Z"],
            end_pt.linear_mm["R"],
        ) else {
            return Err(_Doubt("nonfinite turning position".to_string()));
        };
        let a = (az, ar);
        let b = (bz, br);
        if ![a.0, a.1, b.0, b.1].iter().all(|&x| finite_f64(x)) {
            return Err(_Doubt("nonfinite turning position".to_string()));
        }
        let tool_id = event
            .tool_id
            .as_deref()
            .ok_or_else(|| _Doubt("tool_id".to_string()))?;
        let tool = tools
            .get(tool_id)
            .ok_or_else(|| _Doubt(tool_id.to_string()))?;
        let cutter = if circular_nose_radius(tool)?.is_some()
            || rounded_insert_geometry(tool)?.is_some()
        {
            positive_radius_section(&sweep_cutting_tool(tool, event)?, true)?
        } else if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
            let reflect = matches!(tool.role.as_deref(), Some("bore" | "groove_internal"));
            positive_radius_section(&sweep_arc_polygon(&cutting_polygon(tool)?, event)?, reflect)?
        } else {
            sweep_polygon(&cutting_polygon(tool)?, a, b, Some(tool))?
        };
        let holder = tool.noncutting.parameters.get("holder_zr_mm");
        if !known(holder) {
            return Err(_Doubt("turning holder unknown".to_string()));
        }
        let holder_poly = parse_holder_polygon(&holder.unwrap().value)?;
        let housing = if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
            positive_radius_section(&sweep_arc_polygon(&holder_poly, event)?, true)?
        } else {
            holder_section(&holder_poly, a, b)?
        };
        _empty(&housing, &current, Some(&current_box))?;
        for (obstacle, obox) in &obstacle_boxes {
            _empty(&housing, obstacle, Some(obox))?;
            _empty(&cutter, obstacle, Some(obox))?;
        }
        if event.kind == "rapid" {
            _empty(&cutter, &current, Some(&current_box))?;
        } else {
            if event.feed.mode != "per_revolution"
                || !event.feed.value.is_some_and(|v| finite_f64(v) && v > 0.0)
                || !event.spindle_rpm.is_some_and(|v| finite_f64(v) && v > 0.0)
            {
                return Err(_Doubt("turning cutting data unknown".to_string()));
            }
            if let Some(g) = guard {
                _empty(&cutter, g, guard_box.as_ref())?;
            }
            let ka = (PyFloat(a.0), PyFloat(a.1));
            let kb = (PyFloat(b.0), PyFloat(b.1));
            let sorted_pair = if ka <= kb { (ka, kb) } else { (kb, ka) };
            let mut arc_items: Vec<(String, Option<PyFloat>)> = event
                .arc_center_offset_mm
                .iter()
                .map(|(k, v)| (k.clone(), v.map(PyFloat)))
                .collect();
            arc_items.sort();
            let signature = (
                event.tool_id.clone(),
                sorted_pair,
                event.kind.clone(),
                arc_items,
            );
            if !cleared.contains(&signature) && tool.role.as_deref() != Some("form_knurl") {
                // A cutter apart from the stock removes nothing: skip the Boolean.
                if !_apart(&cutter, &current, Some(&current_box))? {
                    current = _boolean("cut", &current, &cutter)?;
                    current_box = _box(&current)?;
                }
                cleared.insert(signature);
            }
        }
        let mut h = JsonMap::new();
        h.insert(
            "event_id".to_string(),
            Value::String(event.event_id.clone()),
        );
        h.insert("status".to_string(), Value::String("passed".to_string()));
        history.push(h);
        position = event.end.clone();
    }
    current = _unify(&current)?;
    let shape = revolve_section(&current, origin, axis, radial)?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| _Doubt(e.to_string()))?
        .IsValid()
    {
        return Err(_Doubt("revolved stock invalid".to_string()));
    }
    register(&shape, &current, origin, axis, "stock")?;
    let mut report = JsonMap::new();
    report.insert("ok".to_string(), Value::Bool(true));
    report.insert("status".to_string(), Value::String("passed".to_string()));
    report.insert(
        "events".to_string(),
        Value::Array(history.into_iter().map(Value::Object).collect()),
    );
    report.insert("issues".to_string(), Value::Array(Vec::new()));
    report.insert("scope".to_string(), Value::String(SCOPE.to_string()));
    report.insert("physical_machine_ready".to_string(), Value::Bool(false));
    report.insert(
        "method".to_string(),
        Value::String("meridian_section".to_string()),
    );
    Ok(SolidReplayResult { report, shape })
}
