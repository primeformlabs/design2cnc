//! Grooves that the engine adds to the part: relief grooves and trapezoidal thread grooves.
//!
//! Also standard centre hole changes, Morse taper socket depth changes, unreachable rings,
//! and deeper tap drill cuts on the target solid.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::OnceLock;

use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{
    py_format, py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::axial_holes::part_01::centre_drill_polygon;
use crate::corner_deviations::{corner_specs_for_tool, outline_clears, CornerJoin};
use crate::face_recess::overhang_access;
use crate::iso_tooling::nominal_tool_geometry;
use crate::issue_geometry::GeometryIndex;
use crate::material_classes::materials_match;
use crate::milling_sweep::boolean;
use crate::production_threads::tool_tip_reach_mm;
use crate::second_setup::flip_points;
use crate::tailstock::_revolved;
use crate::taper_features::taper_socket;
use crate::tapping::tap_drill_apex;
use crate::thread_spec::{normalize_side, parse_thread_spec, thread_form};
use crate::tool_availability::tier_rank;
use crate::turning_features::CENTRE_SEAT_TOL_MM;
use crate::uploaded_turning::{_groove_owned, _sharp_external_corners, groove_overhang};

pub const RELIEF_CAPABILITY: &str = "relief_groove_v1";
pub const CENTRE_CAPABILITY: &str = "centre_hole_standard_v1";
pub const CENTRE_KIND: &str = "centre_hole_standard";
pub const SIZE_KIND: &str = "drilled_bore_size";
pub const TAP_DEPTH_KIND: &str = "tap_drill_depth";
pub const DRILL_POINT_KIND: &str = "drill_point_bottom";
pub const SOCKET_KIND: &str = "socket_standard_depth";
pub const RING_KIND: &str = "unreachable_stock_stays";
pub const RELIEF_STANDARD_KIND: &str = "relief_standard";
pub const RELIEF_STANDARD_CAPABILITY: &str = "relief_standard_v1";
pub const TRAPEZOIDAL_CAPABILITY: &str = "trapezoidal_thread_v1";
pub const CORNER_CHOICES: [&str; 3] = ["accept_radius", "sharp_required", "relief_groove"];
pub const TOOL_CLEARANCE_MM: f64 = 0.5;
pub const CENTRE_PILOT_MATCH_MM: f64 = 0.05;

pub const DIN509_FORM_E: [(f64, f64, f64, f64); 5] = [
    (3.0, 0.2, 0.1, 1.0),
    (10.0, 0.4, 0.2, 2.0),
    (18.0, 0.6, 0.2, 2.0),
    (80.0, 0.6, 0.3, 2.5),
    (f64::INFINITY, 1.0, 0.4, 4.0),
];

pub const DIN76_FORM_A: [(f64, (f64, f64, f64, f64)); 14] = [
    (0.5, (0.8, 1.1, 1.75, 0.2)),
    (0.6, (1.0, 1.2, 2.1, 0.4)),
    (0.7, (1.1, 1.5, 2.45, 0.4)),
    (0.75, (1.2, 1.6, 2.6, 0.4)),
    (0.8, (1.3, 1.7, 2.8, 0.4)),
    (1.0, (1.6, 2.1, 3.5, 0.6)),
    (1.25, (2.0, 2.7, 4.4, 0.6)),
    (1.5, (2.3, 3.2, 5.2, 0.8)),
    (1.75, (2.6, 3.9, 6.1, 1.0)),
    (2.0, (3.0, 4.5, 7.0, 1.0)),
    (2.5, (3.6, 5.6, 8.7, 1.2)),
    (3.0, (4.4, 6.7, 10.5, 1.6)),
    (3.5, (5.0, 7.7, 12.0, 1.6)),
    (4.0, (5.7, 9.0, 14.0, 2.0)),
];

pub const ID_KEYS: [&str; 4] = [
    "feature_id",
    "feature_ids",
    "source_feature_ids",
    "covered_feature_ids",
];
pub const ID_COLLECTIONS: [&str; 8] = [
    "features",
    "uncovered_features",
    "blockers",
    "warnings",
    "deviations",
    "tolerance_plan",
    "tools_to_procure",
    "tool_availability",
];
pub const PART_KINDS: [&str; 4] = [
    "relief_groove",
    "thread_runout_groove",
    CENTRE_KIND,
    RELIEF_STANDARD_KIND,
];

#[derive(Clone, Copy)]
pub struct PartGroovesAxialHolesHooks {
    pub centre_seat_deviation_mm: fn(&JsonMap<String, Value>) -> Option<f64>,
    pub reamer_tip_z: fn(&JsonMap<String, Value>, f64, f64) -> ScResult<f64>,
}

static AXIAL_HOLES_HOOKS: OnceLock<PartGroovesAxialHolesHooks> = OnceLock::new();

pub fn register_axial_holes_hooks(hooks: PartGroovesAxialHolesHooks) {
    let _ = AXIAL_HOLES_HOOKS.set(hooks);
}

#[derive(Debug, Clone)]
pub struct GrooveError {
    pub message: String,
    pub code: String,
    pub feature_ids: Vec<String>,
    pub values: JsonMap<String, Value>,
    pub detail: Option<String>,
}

impl GrooveError {
    // py: lathe_cam/part_grooves.py::GrooveError.__init__ @ 11ad75ef259b
    pub fn new(
        message: impl Into<String>,
        code: Option<&str>,
        feature_ids: Vec<String>,
        values: Option<JsonMap<String, Value>>,
        detail: Option<&str>,
    ) -> Self {
        let code_str = code.unwrap_or("relief_groove_not_possible").to_string();
        let vals = values.unwrap_or_default();
        let det = detail.map(ToString::to_string);
        Self {
            message: message.into(),
            code: code_str,
            feature_ids,
            values: vals,
            detail: det,
        }
    }
}

impl fmt::Display for GrooveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for GrooveError {}

impl From<GrooveError> for ScError {
    fn from(err: GrooveError) -> Self {
        ScError::ValueError(err.message)
    }
}

struct TempDirGuard(PathBuf);

impl TempDirGuard {
    fn new(prefix: &str) -> ScResult<Self> {
        static COUNTER: AtomicU64 = AtomicU64::new(0);
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("{prefix}{}-{n}", std::process::id()));
        std::fs::create_dir_all(&dir)?;
        Ok(Self(dir))
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn fmt_g(v: f64) -> String {
    py_format("g", v).unwrap_or_else(|_| format!("{v}"))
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

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

fn pts_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let a = p.as_array()?;
            Some((val_f64(a.first())?, val_f64(a.get(1))?))
        })
        .collect()
}

fn f_id(feature: &JsonMap<String, Value>) -> &str {
    feature
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
}

fn geometry_shape(geometry: &StepGeometry) -> Result<&TopoDS_Shape, GrooveError> {
    geometry
        .shape
        .as_ref()
        .and_then(|o| o.0.downcast_ref::<TopoDS_Shape>())
        .ok_or_else(|| {
            GrooveError::new(
                "StepGeometry missing TopoDS_Shape",
                Some("turning_geometry_unresolved"),
                Vec::new(),
                None,
                None,
            )
        })
}

// py: lathe_cam/part_grooves.py::din76_form_a @ 2143ba1f2d98
pub fn din76_form_a(pitch: f64) -> Option<JsonMap<String, Value>> {
    let row = DIN76_FORM_A.iter().find_map(|&(k, v)| {
        if (k - pitch).abs() < 1e-9 {
            Some(v)
        } else {
            None
        }
    })?;
    let (clearance, g1, g2, radius) = row;
    let mut out = JsonMap::new();
    out.insert(
        "diameter_below_major_mm".to_string(),
        Value::from(clearance),
    );
    out.insert("g1_min_mm".to_string(), Value::from(g1));
    out.insert("g2_max_mm".to_string(), Value::from(g2));
    out.insert("radius_mm".to_string(), Value::from(radius));
    Some(out)
}

// py: lathe_cam/part_grooves.py::parse_corner_choices @ 459ddc5bc3c1
pub fn parse_corner_choices(
    request: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let Some(items_val) = request.get("corner_choices") else {
        return Ok(Vec::new());
    };
    if items_val.is_null() {
        return Ok(Vec::new());
    }
    let Some(items) = items_val.as_array() else {
        return Err(ScError::ValueError(
            "The corner_choices value must be a list.".to_string(),
        ));
    };
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    for (index, item_val) in items.iter().enumerate() {
        let Some(item) = item_val.as_object() else {
            return Err(ScError::ValueError(format!(
                "corner_choices[{index}] needs a feature_id."
            )));
        };
        let Some(fid) = item.get("feature_id").and_then(Value::as_str) else {
            return Err(ScError::ValueError(format!(
                "corner_choices[{index}] needs a feature_id."
            )));
        };
        if fid.is_empty() {
            return Err(ScError::ValueError(format!(
                "corner_choices[{index}] needs a feature_id."
            )));
        }
        let choice = item.get("choice").and_then(Value::as_str).unwrap_or("");
        if !CORNER_CHOICES.contains(&choice) {
            return Err(ScError::ValueError(format!(
                "corner_choices[{index}].choice must be accept_radius, sharp_required or relief_groove."
            )));
        }
        if seen.contains(fid) {
            return Err(ScError::ValueError(format!(
                "corner_choices[{index}]: the corner {fid} has two choices."
            )));
        }
        seen.insert(fid.to_string());
        let mut row = JsonMap::new();
        row.insert("feature_id".to_string(), Value::String(fid.to_string()));
        row.insert("choice".to_string(), Value::String(choice.to_string()));
        out.push(row);
    }
    Ok(out)
}

// py: lathe_cam/part_grooves.py::din509_form_e @ ccb183434d4f
pub fn din509_form_e(diameter: f64) -> JsonMap<String, Value> {
    for (limit, radius, depth, width) in DIN509_FORM_E {
        if diameter <= limit + 1e-9 {
            let mut out = JsonMap::new();
            out.insert("radius_mm".to_string(), Value::from(radius));
            out.insert("depth_mm".to_string(), Value::from(depth));
            out.insert("width_mm".to_string(), Value::from(width));
            return out;
        }
    }
    unreachable!("DIN509_FORM_E ends with f64::INFINITY")
}

// py: lathe_cam/part_grooves.py::_flat @ d037f7ad1895
pub fn _flat(feature: &JsonMap<String, Value>, axis: usize) -> bool {
    let points = pts_zr(feature);
    if feature.get("profile_kind").and_then(Value::as_str) != Some("line") || points.len() < 2 {
        return false;
    }
    let vals = points.iter().map(|p| if axis == 0 { p.0 } else { p.1 });
    let min_v = vals.clone().fold(f64::INFINITY, f64::min);
    let max_v = vals.fold(f64::NEG_INFINITY, f64::max);
    max_v - min_v < 1e-7
}

// py: lathe_cam/part_grooves.py::_shoulder @ 4d2586f2a07f
pub fn _shoulder<'a>(
    features: &'a [JsonMap<String, Value>],
    cylinder: &JsonMap<String, Value>,
    z: f64,
    chamfers: bool,
) -> Option<&'a JsonMap<String, Value>> {
    let cyl_pts = pts_zr(cylinder);
    let radius = cyl_pts.first()?.1;
    let other: Vec<f64> = cyl_pts
        .iter()
        .map(|p| p.0)
        .filter(|&pz| (pz - z).abs() > 1e-7)
        .collect();
    for wall in features {
        let points = pts_zr(wall);
        if wall.get("side").and_then(Value::as_str) == Some("radial_wall") && _flat(wall, 0) {
            if !points.is_empty()
                && (points[0].0 - z).abs() < 1e-7
                && points.iter().any(|p| (p.1 - radius).abs() < 1e-7)
                && points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) > radius + 1e-7
            {
                return Some(wall);
            }
        } else if chamfers
            && wall.get("kind").and_then(Value::as_str) == Some("chamfer")
            && wall.get("side").and_then(Value::as_str) == Some("od")
            && points.len() == 2
            && !other.is_empty()
            && points
                .iter()
                .any(|p| (p.0 - z).abs() < 1e-7 && (p.1 - radius).abs() < 1e-7)
        {
            let far = if (points[0].0 - z).abs() >= (points[1].0 - z).abs() {
                points[0]
            } else {
                points[1]
            };
            if far.1 > radius + 1e-7 && (far.0 - z) * (other[0] - z) < 0.0 {
                return Some(wall);
            }
        }
    }
    None
}

// py: lathe_cam/part_grooves.py::_step_above_root @ f50874d75a84
pub fn _step_above_root<'a>(
    features: &'a [JsonMap<String, Value>],
    cylinder: &JsonMap<String, Value>,
    z: f64,
    spec: &crate::thread_spec::ThreadSpec,
    run_in_end: f64,
) -> Option<(&'a JsonMap<String, Value>, f64)> {
    let cyl_pts = pts_zr(cylinder);
    let radius = cyl_pts.first()?.1;
    let root = spec.external_minor_mm / 2.0;
    for step in features {
        let points = pts_zr(step);
        if points.len() < 2
            || !points
                .iter()
                .any(|p| (p.0 - z).abs() < 1e-7 && (p.1 - radius).abs() < 1e-7)
        {
            continue;
        }
        let end = if step.get("kind").and_then(Value::as_str) == Some("chamfer")
            && step.get("side").and_then(Value::as_str) == Some("od")
        {
            let e = sc_py::py_max_by_key(points.iter().copied(), |p| sc_py::PyFloat(p.0)).unwrap();
            if !(e.0 > z + 1e-7 && e.1 < radius - 1e-7) {
                continue;
            }
            e
        } else if step.get("side").and_then(Value::as_str) == Some("radial_wall") && _flat(step, 0)
        {
            let min_r = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            if min_r >= radius - 1e-7 {
                continue;
            }
            (z, min_r)
        } else {
            continue;
        };
        if end.1 > root + 1e-7 && end.0 < run_in_end - 1e-7 {
            return Some((step, end.0));
        }
    }
    None
}

// py: lathe_cam/part_grooves.py::_od_cylinders @ 89c0807c16ea
pub fn _od_cylinders(features: &[JsonMap<String, Value>]) -> Vec<&JsonMap<String, Value>> {
    features
        .iter()
        .filter(|f| {
            f_id(f).starts_with("profile:")
                && f.get("kind").and_then(Value::as_str) == Some("cylinder")
                && f.get("side").and_then(Value::as_str) == Some("od")
                && _flat(f, 1)
        })
        .collect()
}

// py: lathe_cam/part_grooves.py::groove_blades @ 6f01fb0d144d
pub fn groove_blades(
    rows: &[JsonMap<String, Value>],
    material: &Value,
) -> Vec<JsonMap<String, Value>> {
    let mut blades: Vec<JsonMap<String, Value>> = Vec::new();
    for row in rows {
        let Some(width) = val_f64(row.get("groove_width_mm")) else {
            continue;
        };
        if row.get("role").and_then(Value::as_str) != Some("groove_external")
            || !width.is_finite()
            || width <= 0.0
        {
            continue;
        }
        if !materials_match(row, material) {
            continue;
        }
        blades.push(row.clone());
    }
    blades
}

// py: lathe_cam/part_grooves.py::_blade_for @ 942b68ac7923
pub fn _blade_for(
    blades: &[JsonMap<String, Value>],
    width: f64,
    depth: f64,
) -> Option<JsonMap<String, Value>> {
    let fits: Vec<&JsonMap<String, Value>> = blades
        .iter()
        .filter(|b| val_f64(b.get("max_groove_depth_mm")).is_none_or(|d| d + 1e-9 >= depth))
        .collect();
    if fits.is_empty() {
        return None;
    }
    let wide: Vec<&JsonMap<String, Value>> = fits
        .iter()
        .copied()
        .filter(|b| val_f64(b.get("groove_width_mm")).unwrap_or(0.0) + 1e-9 >= width)
        .collect();
    if !wide.is_empty() {
        return wide
            .into_iter()
            .min_by_key(|b| {
                (
                    PyFloat(val_f64(b.get("groove_width_mm")).unwrap_or(0.0)),
                    b.get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string(),
                )
            })
            .cloned();
    }
    fits.into_iter()
        .max_by_key(|b| {
            (
                PyFloat(val_f64(b.get("groove_width_mm")).unwrap_or(0.0)),
                b.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        })
        .cloned()
}

// py: lathe_cam/part_grooves.py::standard_reliefs @ a66827da1dd1
pub fn standard_reliefs(
    features: &[JsonMap<String, Value>],
    rows: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    material: &Value,
    finish_rows: Option<&[JsonMap<String, Value>]>,
) -> Vec<JsonMap<String, Value>> {
    let options = request.get("options").and_then(Value::as_object);
    if options.and_then(|o| o.get("standard_reliefs")) != Some(&Value::Bool(true)) {
        return Vec::new();
    }
    let f_source = finish_rows.unwrap_or(rows);
    let finishers: Vec<(&JsonMap<String, Value>, JsonMap<String, Value>)> = f_source
        .iter()
        .filter(|r| r.get("role").and_then(Value::as_str) == Some("od_finish"))
        .map(|r| (r, nominal_tool_geometry(r)))
        .filter(|(_, g)| val_f64(g.get("nose_radius_mm")).is_some_and(|n| n > 0.0))
        .collect();
    let noses: Vec<f64> = finishers
        .iter()
        .filter_map(|(_, g)| val_f64(g.get("nose_radius_mm")))
        .collect();
    let mat = request
        .get("material")
        .filter(|v| !v.is_null())
        .unwrap_or(material);
    let blades = groove_blades(rows, mat);
    if noses.is_empty() || blades.is_empty() {
        return Vec::new();
    }
    let min_nose = noses.iter().copied().fold(f64::INFINITY, f64::min);
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let cyls = _od_cylinders(features);
    for (a, b, point) in _sharp_external_corners(features) {
        let a_pts = pts_zr(&a);
        let b_pts = pts_zr(&b);
        if a_pts.len() < 2 || b_pts.len() < 2 {
            continue;
        }
        let before = a_pts[a_pts.len() - 2];
        let after = b_pts[1];
        if before.0 < point.0 - 1e-7 || after.0 > point.0 + 1e-7 {
            continue;
        }
        let u = (before.0 - point.0, before.1 - point.1);
        let v = (after.0 - point.0, after.1 - point.1);
        let lu = sc_py::py_hypot(u.0, u.1);
        let lv = sc_py::py_hypot(v.0, v.1);
        let cosine = (u.0 * v.0 + u.1 * v.1) / lu / lv;
        let angle = cosine.clamp(-1.0, 1.0).acos().to_degrees();
        if angle >= 90.0 - 1e-6 {
            continue;
        }
        if lu.min(lv) * (angle / 2.0).to_radians().tan() >= min_nose - 1e-9
            && _finisher_reaches(&(a.clone(), b.clone(), point), &finishers, features)
        {
            continue;
        }
        if a.get("side").and_then(Value::as_str) != Some("radial_wall")
            || !_flat(&a, 0)
            || b_pts.len() != 2
            || b.get("side").and_then(Value::as_str) != Some("od")
        {
            continue;
        }
        let top = a_pts[0];
        let end = b_pts[b_pts.len() - 1];
        let cylinder = cyls
            .iter()
            .copied()
            .find(|f| pts_zr(f).iter().any(|&q| dist2(q, top) < 1e-6));
        let head = features.iter().find(|f| {
            f.get("side").and_then(Value::as_str) == Some("radial_wall")
                && _flat(f, 0)
                && f_id(f) != f_id(&a)
                && pts_zr(f).iter().any(|&q| dist2(q, end) < 1e-6)
        });
        let (Some(cylinder), Some(head)) = (cylinder, head) else {
            continue;
        };
        let radius = top.1;
        let head_z = end.0;
        let floor = point.1;
        let toward: i64 = if point.0 > head_z { 1 } else { -1 };
        let drawn_width = (point.0 - head_z).abs();
        let depth = radius - floor;
        let cyl_pts = pts_zr(cylinder);
        let length = cyl_pts
            .iter()
            .map(|q| (q.0 - head_z).abs())
            .fold(f64::NEG_INFINITY, f64::max);
        let fits: Vec<&JsonMap<String, Value>> = blades
            .iter()
            .filter(|blade| {
                let bw = val_f64(blade.get("groove_width_mm")).unwrap_or(0.0);
                bw + 1e-9 >= drawn_width
                    && bw < length - 1e-6
                    && val_f64(blade.get("max_groove_depth_mm")).is_none_or(|d| d + 1e-9 >= depth)
            })
            .collect();
        if fits.is_empty() {
            continue;
        }
        let blade = fits
            .into_iter()
            .min_by_key(|row| {
                (
                    tier_rank(Some(row)),
                    row.get("stocked") == Some(&Value::Bool(false)),
                    PyFloat(val_f64(row.get("groove_width_mm")).unwrap_or(0.0)),
                    row.get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string(),
                )
            })
            .unwrap();
        let width = val_f64(blade.get("groove_width_mm")).unwrap_or(0.0);
        let z_other = head_z + (toward as f64) * width;
        let (z0, z1) = if head_z <= z_other {
            (head_z, z_other)
        } else {
            (z_other, head_z)
        };
        let far = cyl_pts
            .iter()
            .map(|q| (q.0 - head_z).abs())
            .fold(f64::NEG_INFINITY, f64::max);
        let near = cyl_pts
            .iter()
            .map(|q| (q.0 - head_z).abs())
            .fold(f64::INFINITY, f64::min);
        let drawn_length = far - near;
        let made_length = far - width.max(near);
        let mut row = JsonMap::new();
        row.insert(
            "kind".to_string(),
            Value::String(RELIEF_STANDARD_KIND.to_string()),
        );
        row.insert("z0_mm".to_string(), Value::from(z0));
        row.insert("z1_mm".to_string(), Value::from(z1));
        row.insert("width_mm".to_string(), Value::from(width));
        row.insert(
            "shoulder_diameter_mm".to_string(),
            Value::from(2.0 * radius),
        );
        row.insert(
            "drawn_shoulder_length_mm".to_string(),
            Value::from(drawn_length),
        );
        row.insert("shoulder_length_mm".to_string(), Value::from(made_length));
        row.insert("floor_radius_mm".to_string(), Value::from(floor));
        row.insert("radius_mm".to_string(), Value::from(radius));
        row.insert("depth_mm".to_string(), Value::from(depth));
        row.insert("wall_z_mm".to_string(), Value::from(head_z));
        row.insert("toward".to_string(), Value::from(toward));
        row.insert(
            "cylinder_feature_id".to_string(),
            Value::String(f_id(cylinder).to_string()),
        );
        row.insert(
            "wall_feature_id".to_string(),
            Value::String(f_id(head).to_string()),
        );
        row.insert(
            "corner_feature_id".to_string(),
            Value::String(f_id(&b).to_string()),
        );
        row.insert(
            "source_feature_ids".to_string(),
            Value::Array(vec![
                Value::String(f_id(&a).to_string()),
                Value::String(f_id(&b).to_string()),
            ]),
        );
        row.insert(
            "corner_zr_mm".to_string(),
            Value::Array(vec![Value::from(point.0), Value::from(point.1)]),
        );
        row.insert("drawn_width_mm".to_string(), Value::from(drawn_width));
        row.insert("blade".to_string(), Value::Object(blade.clone()));
        row.insert("relief_angle_deg".to_string(), Value::from(angle));
        out.push(row);
    }
    out
}

// py: lathe_cam/part_grooves.py::threads_before_reliefs @ fa251f4fa2ed
pub fn threads_before_reliefs(items: &[Value], reliefs: &[JsonMap<String, Value>]) -> Vec<Value> {
    if reliefs.is_empty() {
        return items.to_vec();
    }
    let mut out: Vec<Value> = Vec::with_capacity(items.len());
    for item_val in items {
        let Some(item) = item_val.as_object() else {
            out.push(item_val.clone());
            continue;
        };
        let parsed = (|| -> Option<(&'static str, crate::thread_spec::ThreadSpec, f64, f64)> {
            let side = normalize_side(item.get("side")?.as_str()?).ok()?;
            let spec =
                parse_thread_spec(item.get("designation")?.as_str()?, Some(side), None).ok()?;
            let a = val_f64(item.get("z_from_mm"))?;
            let b = val_f64(item.get("z_to_mm"))?;
            Some((side, spec, a, b))
        })();
        let Some((side, spec, mut a, mut b)) = parsed else {
            out.push(item_val.clone());
            continue;
        };
        if a.min(b) >= 0.0 && a.max(b) > 0.0 {
            a = -a;
            b = -b;
        }
        let (orig_lo, orig_hi) = if a <= b { (a, b) } else { (b, a) };
        let (mut lo, mut hi) = (orig_lo, orig_hi);
        for relief in reliefs {
            let rr = val_f64(relief.get("radius_mm")).unwrap_or(0.0);
            if side != "od" || (2.0 * rr - spec.major_mm).abs() > 0.2 + 1e-9 {
                continue;
            }
            let rz0 = val_f64(relief.get("z0_mm")).unwrap_or(0.0);
            let rz1 = val_f64(relief.get("z1_mm")).unwrap_or(0.0);
            if rz0 - 1e-7 <= lo && lo < rz1 - 1e-7 && rz1 - 1e-7 < hi {
                lo = rz1;
            } else if rz0 + 1e-7 < hi && hi <= rz1 + 1e-7 && lo < rz0 + 1e-7 {
                hi = rz0;
            }
        }
        if (lo == orig_lo && hi == orig_hi) || hi - lo < 2.0 * spec.pitch_mm - 1e-7 {
            out.push(item_val.clone());
            continue;
        }
        let mut updated = item.clone();
        let req_z = if a > b { vec![b, a] } else { vec![a, b] };
        updated.insert(
            "requested_z_mm".to_string(),
            Value::Array(req_z.into_iter().map(Value::from).collect()),
        );
        updated.insert("z_from_mm".to_string(), Value::from(hi));
        updated.insert("z_to_mm".to_string(), Value::from(lo));
        out.push(Value::Object(updated));
    }
    out
}

// py: lathe_cam/part_grooves.py::_finisher_reaches @ 3a7b947f4765
pub fn _finisher_reaches(
    corner: &CornerJoin,
    finishers: &[(&JsonMap<String, Value>, JsonMap<String, Value>)],
    features: &[JsonMap<String, Value>],
) -> bool {
    for (row, nominal) in finishers {
        let Some(poly_val) = nominal
            .get("cutting_polygon_zr_mm")
            .and_then(Value::as_array)
        else {
            continue;
        };
        let polygon: Vec<(f64, f64)> = poly_val
            .iter()
            .filter_map(|p| {
                let a = p.as_array()?;
                Some((val_f64(a.first())?, val_f64(a.get(1))?))
            })
            .collect();
        let Some(radius) = val_f64(nominal.get("nose_radius_mm")) else {
            continue;
        };
        let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
        let aid = row.get("assembly_id").and_then(Value::as_str).unwrap_or("");
        let Ok(specs) = corner_specs_for_tool(
            std::slice::from_ref(corner),
            &polygon,
            radius,
            radius,
            aid,
            excess,
        ) else {
            continue;
        };
        if specs.len() == 1 && outline_clears(&specs[0], &polygon, radius, features, "od") {
            return true;
        }
    }
    false
}

/// Pre-validate whether a DIN 509 Form E relief groove can physically be cut at the given
/// `internal_corner_radius` deviation using the exact same geometric and tooling fit checks as
/// `corner_relief_grooves` + `_groove`.
pub fn relief_groove_availability(
    deviation: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    blades: &[JsonMap<String, Value>],
) -> (bool, Option<String>) {
    let by_id: BTreeMap<&str, &JsonMap<String, Value>> = features
        .iter()
        .filter_map(|f| {
            let id = f_id(f);
            if id.is_empty() {
                None
            } else {
                Some((id, f))
            }
        })
        .collect();
    let dev_fid = deviation
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let src_ids: Vec<&str> = deviation
        .get("source_feature_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .collect();
    let mut ref_feats: Vec<&JsonMap<String, Value>> = Vec::new();
    if let Some(&f) = by_id.get(dev_fid) {
        ref_feats.push(f);
    }
    for id in &src_ids {
        if let Some(&f) = by_id.get(id) {
            if !ref_feats.iter().any(|r| std::ptr::eq(*r, f)) {
                ref_feats.push(f);
            }
        }
    }

    // 1. Existing concave fillet arc (e.g., R0.2 ID bore fillet accepted at R0.4).
    if let Some(arc_f) = ref_feats.iter().copied().find(|f| {
        f.get("profile_kind").and_then(Value::as_str) == Some("arc")
            && val_f64(f.get("sweep_rad")).is_some_and(|s| s < 0.0)
    }) {
        if arc_f.get("side").and_then(Value::as_str) == Some("id") {
            return (
                false,
                Some("Relief grooves are not supported on existing small bore fillets.".to_string()),
            );
        }
        return (
            false,
            Some("Relief grooves are not supported on existing concave fillets.".to_string()),
        );
    }

    // 2. Internal bore corner.
    if ref_feats
        .iter()
        .any(|f| f.get("side").and_then(Value::as_str) == Some("id"))
    {
        return (
            false,
            Some(
                "Relief grooves are only supported on external cylinder-to-shoulder corners, not internal bore corners."
                    .to_string(),
            ),
        );
    }

    // 3. Groove bottom corner.
    let owned = _groove_owned(features);
    if (!dev_fid.is_empty() && owned.contains(dev_fid))
        || (!src_ids.is_empty() && src_ids.iter().all(|id| owned.contains(*id)))
    {
        return (
            false,
            Some("Relief grooves are not supported on groove bottom corners.".to_string()),
        );
    }

    // 4. Locate matching sharp external corner in `_sharp_external_corners(features)`.
    let sharp = _sharp_external_corners(features);
    let cz = val_f64(deviation.get("corner_z_mm"));
    let cd = val_f64(deviation.get("corner_diameter_mm"));
    let matched = sharp
        .iter()
        .find(|(a, b, p)| {
            let id_match = f_id(b) == dev_fid
                || (src_ids.len() == 2
                    && ((f_id(a) == src_ids[0] && f_id(b) == src_ids[1])
                        || (f_id(a) == src_ids[1] && f_id(b) == src_ids[0])));
            if !id_match {
                return false;
            }
            let z_ok = cz.is_none_or(|z| (p.0 - z).abs() <= 1e-3);
            let d_ok = cd.is_none_or(|d| (2.0 * p.1 - d).abs() <= 1e-3);
            z_ok && d_ok
        })
        .or_else(|| sharp.iter().find(|(_a, b, _p)| f_id(b) == dev_fid));

    let Some((a, b, point)) = matched else {
        return (
            false,
            Some(
                "Relief grooves are only supported on sharp external cylinder-to-shoulder corners."
                    .to_string(),
            ),
        );
    };

    // 5. Must be between a flat external cylinder and a flat radial shoulder face.
    let pair = [a, b];
    let cylinder = pair.iter().copied().find(|f| {
        f.get("side").and_then(Value::as_str) == Some("od")
            && f.get("kind").and_then(Value::as_str) == Some("cylinder")
            && _flat(f, 1)
    });
    let wall = pair
        .iter()
        .copied()
        .find(|f| f.get("side").and_then(Value::as_str) == Some("radial_wall") && _flat(f, 0));
    let (Some(cylinder), Some(_wall)) = (cylinder, wall) else {
        return (
            false,
            Some(format!(
                "The corner at Z{}, diameter {} mm is not between an external cylinder and a shoulder face; a relief groove is only possible there.",
                fmt_g(py_round(point.0, 4)),
                fmt_g(py_round(2.0 * point.1, 4)),
            )),
        );
    };

    // 6. Compatible external grooving blade must exist for DIN 509 Form E dimensions.
    let diameter = 2.0 * point.1;
    let din = din509_form_e(diameter);
    let din_w = val_f64(din.get("width_mm")).unwrap_or(0.0);
    let din_d = val_f64(din.get("depth_mm")).unwrap_or(0.0);
    let Some(blade) = _blade_for(blades, din_w, din_d) else {
        return (
            false,
            Some(format!(
                "No external grooving blade can cut the {} x {} mm relief groove at diameter {} mm.",
                fmt_g(py_round(din_w, 4)),
                fmt_g(py_round(din_d, 4)),
                fmt_g(py_round(diameter, 4)),
            )),
        );
    };
    let blade_w = val_f64(blade.get("groove_width_mm")).unwrap_or(0.0);
    let width = din_w.max(blade_w);

    // 7. Adjacent cylinder length must exceed the required relief groove width (exact `_groove` check).
    let z_wall = point.0;
    let other: Vec<f64> = pts_zr(cylinder)
        .into_iter()
        .map(|p| p.0)
        .filter(|&pz| (pz - z_wall).abs() > 1e-7)
        .collect();
    let length = if let Some(&first) = other.first() {
        (first - z_wall).abs()
    } else {
        0.0
    };
    if width >= length - 1e-6 {
        return (
            false,
            Some(format!(
                "The cylinder at diameter {} mm is {} mm long; a {} mm relief groove does not fit.",
                fmt_g(py_round(diameter, 4)),
                fmt_g(py_round(length, 4)),
                fmt_g(py_round(width, 4)),
            )),
        );
    }

    (true, None)
}

/// Annotate every `internal_corner_radius` deviation in `deviations` with
/// `relief_groove_available` (bool) and `relief_groove_unavailable_reason` (string | null).
pub fn annotate_corner_relief_availability(
    deviations: &mut [JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    blades: &[JsonMap<String, Value>],
) {
    for dev in deviations.iter_mut() {
        if dev.get("kind").and_then(Value::as_str) != Some("internal_corner_radius") {
            continue;
        }
        let (avail, reason) = relief_groove_availability(dev, features, blades);
        dev.insert("relief_groove_available".to_string(), Value::Bool(avail));
        dev.insert(
            "relief_groove_unavailable_reason".to_string(),
            reason.map(Value::String).unwrap_or(Value::Null),
        );
    }
}

/// Annotate `internal_corner_radius` deviations inside a `Value::Array` slice.
pub fn annotate_corner_relief_availability_values(
    deviations: &mut [Value],
    features: &[JsonMap<String, Value>],
    blades: &[JsonMap<String, Value>],
) {
    for val in deviations.iter_mut() {
        let Some(dev) = val.as_object_mut() else {
            continue;
        };
        if dev.get("kind").and_then(Value::as_str) != Some("internal_corner_radius") {
            continue;
        }
        let (avail, reason) = relief_groove_availability(dev, features, blades);
        dev.insert("relief_groove_available".to_string(), Value::Bool(avail));
        dev.insert(
            "relief_groove_unavailable_reason".to_string(),
            reason.map(Value::String).unwrap_or(Value::Null),
        );
    }
}

// py: lathe_cam/part_grooves.py::unmatched_relief_choices @ f5e3b1f9d977
pub fn unmatched_relief_choices(
    features: &[JsonMap<String, Value>],
    choices: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let corners: BTreeSet<String> = _sharp_external_corners(features)
        .into_iter()
        .map(|(_a, b, _p)| f_id(&b).to_string())
        .collect();
    // Known ID / concave-fillet features are NOT stale/unknown IDs: let `corner_relief_grooves`
    // report an explicit `relief_groove_not_possible` reason instead of an ambiguous
    // `corner_choice_not_applied` warning.
    let explicit_unsupported: BTreeSet<String> = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                || (f.get("profile_kind").and_then(Value::as_str) == Some("arc")
                    && val_f64(f.get("sweep_rad")).is_some_and(|s| s < 0.0))
        })
        .map(|f| f_id(f).to_string())
        .filter(|id| !id.is_empty())
        .collect();
    choices
        .iter()
        .filter(|c| {
            c.get("choice").and_then(Value::as_str) == Some("relief_groove")
                && !corners.contains(f_id(c))
                && !explicit_unsupported.contains(f_id(c))
        })
        .cloned()
        .collect()
}

// py: lathe_cam/part_grooves.py::corner_relief_grooves @ 3f3c5fea1103
pub fn corner_relief_grooves(
    features: &[JsonMap<String, Value>],
    choices: &[JsonMap<String, Value>],
    blades: &[JsonMap<String, Value>],
) -> Result<Vec<JsonMap<String, Value>>, GrooveError> {
    let wanted: BTreeSet<String> = choices
        .iter()
        .filter(|c| c.get("choice").and_then(Value::as_str) == Some("relief_groove"))
        .map(|c| f_id(c).to_string())
        .collect();
    if wanted.is_empty() {
        return Ok(Vec::new());
    }
    let mut corners: BTreeMap<String, CornerJoin> = BTreeMap::new();
    for (a, b, p) in _sharp_external_corners(features) {
        corners.insert(f_id(&b).to_string(), (a, b, p));
    }
    let mut grooves: Vec<JsonMap<String, Value>> = Vec::new();
    for feature_id in wanted {
        let Some((a, b, point)) = corners.get(&feature_id) else {
            if let Some(feat) = features.iter().find(|f| f_id(f) == feature_id) {
                let is_concave_arc = feat.get("profile_kind").and_then(Value::as_str) == Some("arc")
                    && val_f64(feat.get("sweep_rad")).is_some_and(|s| s < 0.0);
                let is_id = feat.get("side").and_then(Value::as_str) == Some("id");
                if is_concave_arc || is_id {
                    let msg = if is_concave_arc && is_id {
                        "Relief grooves are not supported on existing small bore fillets."
                    } else if is_concave_arc {
                        "Relief grooves are not supported on existing concave fillets."
                    } else {
                        "Relief grooves are only supported on external cylinder-to-shoulder corners, not internal bore corners."
                    };
                    return Err(GrooveError::new(
                        msg,
                        Some("relief_groove_not_possible"),
                        vec![feature_id],
                        None,
                        None,
                    ));
                }
            }
            return Err(GrooveError::new(
                format!("The corner {feature_id} is not a sharp inside corner of this part."),
                Some("invalid_request"),
                vec![feature_id],
                None,
                None,
            ));
        };
        let pair = [a, b];
        let cylinder = pair.iter().copied().find(|f| {
            f.get("side").and_then(Value::as_str) == Some("od")
                && f.get("kind").and_then(Value::as_str) == Some("cylinder")
                && _flat(f, 1)
        });
        let wall = pair
            .iter()
            .copied()
            .find(|f| f.get("side").and_then(Value::as_str) == Some("radial_wall") && _flat(f, 0));
        let (Some(cylinder), Some(wall)) = (cylinder, wall) else {
            let mut vals = JsonMap::new();
            vals.insert("corner_z_mm".to_string(), Value::from(point.0));
            vals.insert("corner_diameter_mm".to_string(), Value::from(2.0 * point.1));
            return Err(GrooveError::new(
                format!(
                    "The corner at Z{}, diameter {} mm is not between an external cylinder and a shoulder face. A relief groove is possible only there.",
                    fmt_g(point.0),
                    fmt_g(2.0 * point.1),
                ),
                None,
                vec![f_id(a).to_string(), f_id(b).to_string()],
                Some(vals),
                None,
            ));
        };
        let diameter = 2.0 * point.1;
        let din = din509_form_e(diameter);
        let din_w = val_f64(din.get("width_mm")).unwrap_or(0.0);
        let din_d = val_f64(din.get("depth_mm")).unwrap_or(0.0);
        let Some(blade) = _blade_for(blades, din_w, din_d) else {
            let mut vals = JsonMap::new();
            vals.insert("groove_width_mm".to_string(), Value::from(din_w));
            vals.insert("groove_depth_mm".to_string(), Value::from(din_d));
            vals.insert("corner_diameter_mm".to_string(), Value::from(diameter));
            return Err(GrooveError::new(
                format!(
                    "No external grooving blade can cut the {} x {} mm relief groove at diameter {} mm.",
                    fmt_g(din_w),
                    fmt_g(din_d),
                    fmt_g(diameter),
                ),
                Some("tool_missing_for_feature"),
                vec![feature_id],
                Some(vals),
                Some("relief_groove_tool_unavailable"),
            ));
        };
        let blade_w = val_f64(blade.get("groove_width_mm")).unwrap_or(0.0);
        let width = din_w.max(blade_w);
        let nose = val_f64(blade.get("nose_radius_mm"))
            .filter(|&n| n > 0.0)
            .unwrap_or(0.0);
        let depth = din_d.max(nose);
        let mut extra = JsonMap::new();
        extra.insert("corner_feature_id".to_string(), Value::String(feature_id));
        extra.insert(
            "standard".to_string(),
            Value::String("DIN 509 form E".to_string()),
        );
        extra.insert("blade".to_string(), Value::Object(blade));
        extra.insert("din".to_string(), Value::Object(din));
        grooves.push(_groove(
            cylinder,
            wall,
            *point,
            width,
            point.1 - depth,
            "relief_groove",
            extra,
        )?);
    }
    Ok(grooves)
}

// py: lathe_cam/part_grooves.py::_groove @ faf3c22cc9d7
pub fn _groove(
    cylinder: &JsonMap<String, Value>,
    wall: &JsonMap<String, Value>,
    point: (f64, f64),
    width: f64,
    floor_radius: f64,
    kind: &str,
    extra: JsonMap<String, Value>,
) -> Result<JsonMap<String, Value>, GrooveError> {
    let z_wall = point.0;
    let other: Vec<f64> = pts_zr(cylinder)
        .into_iter()
        .map(|p| p.0)
        .filter(|&pz| (pz - z_wall).abs() > 1e-7)
        .collect();
    let max_other = other.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let toward: i64 = if !other.is_empty() && max_other > z_wall {
        1
    } else {
        -1
    };
    let length = if let Some(&first) = other.first() {
        (first - z_wall).abs()
    } else {
        0.0
    };
    if width >= length - 1e-6 {
        let mut vals = JsonMap::new();
        vals.insert("groove_width_mm".to_string(), Value::from(width));
        vals.insert("cylinder_length_mm".to_string(), Value::from(length));
        return Err(GrooveError::new(
            format!(
                "The cylinder at diameter {} mm is {} mm long. A {} mm groove does not fit.",
                fmt_g(2.0 * point.1),
                fmt_g(length),
                fmt_g(width),
            ),
            None,
            vec![f_id(cylinder).to_string(), f_id(wall).to_string()],
            Some(vals),
            None,
        ));
    }
    let z_other = z_wall + (toward as f64) * width;
    let (z0, z1) = if z_wall <= z_other {
        (z_wall, z_other)
    } else {
        (z_other, z_wall)
    };
    let mut groove = JsonMap::new();
    groove.insert("kind".to_string(), Value::String(kind.to_string()));
    groove.insert("z0_mm".to_string(), Value::from(z0));
    groove.insert("z1_mm".to_string(), Value::from(z1));
    groove.insert("width_mm".to_string(), Value::from(width));
    groove.insert("floor_radius_mm".to_string(), Value::from(floor_radius));
    groove.insert("radius_mm".to_string(), Value::from(point.1));
    groove.insert("depth_mm".to_string(), Value::from(point.1 - floor_radius));
    groove.insert("wall_z_mm".to_string(), Value::from(z_wall));
    groove.insert("toward".to_string(), Value::from(toward));
    groove.insert(
        "cylinder_feature_id".to_string(),
        Value::String(f_id(cylinder).to_string()),
    );
    groove.insert(
        "wall_feature_id".to_string(),
        Value::String(f_id(wall).to_string()),
    );
    for (k, v) in extra {
        groove.insert(k, v);
    }
    Ok(groove)
}

// py: lathe_cam/part_grooves.py::thread_grooves @ 834dee45e0fc
pub fn thread_grooves(
    items: &[Value],
    features: &[JsonMap<String, Value>],
    options: Option<&JsonMap<String, Value>>,
) -> Result<(Vec<JsonMap<String, Value>>, Vec<Value>), GrooveError> {
    let metric =
        options.and_then(|o| o.get("standard_thread_profiles")) == Some(&Value::Bool(true));
    let mut grooves: Vec<JsonMap<String, Value>> = Vec::new();
    let mut out: Vec<Value> = Vec::new();
    let cyls = _od_cylinders(features);
    for item_val in items {
        let Some(item) = item_val.as_object() else {
            out.push(item_val.clone());
            continue;
        };
        let form = item
            .get("form")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| thread_form(item.get("designation").and_then(Value::as_str)));
        if metric && form == "metric" && item.get("confirmed") == Some(&Value::Bool(true)) {
            let (groove, updated_item) = _metric_runout_groove(item, features, false)?;
            if let Some(g) = groove {
                grooves.push(g);
            }
            out.push(Value::Object(updated_item));
            continue;
        }
        if item.get("confirmed") != Some(&Value::Bool(true)) || form != "trapezoidal" {
            out.push(item_val.clone());
            continue;
        }
        let parsed = (|| -> Option<(&'static str, crate::thread_spec::ThreadSpec, f64, f64)> {
            let side = normalize_side(item.get("side")?.as_str()?).ok()?;
            let spec = parse_thread_spec(
                item.get("designation")?.as_str()?,
                Some(side),
                Some("trapezoidal"),
            )
            .ok()?;
            let a = val_f64(item.get("z_from_mm"))?;
            let b = val_f64(item.get("z_to_mm"))?;
            Some((side, spec, a, b))
        })();
        let Some((side, spec, mut a, mut b)) = parsed else {
            out.push(item_val.clone());
            continue;
        };
        if side != "od" {
            out.push(item_val.clone());
            continue;
        }
        if a.min(b) >= 0.0 && a.max(b) > 0.0 {
            a = -a;
            b = -b;
        }
        let (orig_lo, orig_hi) = if a <= b { (a, b) } else { (b, a) };
        let (mut lo, mut hi) = (orig_lo, orig_hi);
        let cylinder = cyls.iter().copied().find(|f| {
            let pts = pts_zr(f);
            let Some(first) = pts.first() else {
                return false;
            };
            let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            (2.0 * first.1 - spec.major_mm).abs() <= 0.2 + 1e-9
                && min_z - 1e-7 <= lo
                && max_z + 1e-7 >= hi
        });
        let Some(cylinder) = cylinder else {
            out.push(item_val.clone());
            continue;
        };
        let cyl_pts = pts_zr(cylinder);
        let f_lo = cyl_pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let f_hi = cyl_pts
            .iter()
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        let radius = cyl_pts[0].1;
        let depth = 0.5 * spec.pitch_mm + spec.crest_clearance_mm;
        let tan15 = (15.0_f64).to_radians().tan();
        let flank = (depth + spec.crest_clearance_mm) * tan15;
        let reach = spec.root_flat_mm() / 2.0 + flank;
        let floor = spec.external_minor_mm / 2.0 - spec.crest_clearance_mm;
        let mut updated = item.clone();
        let start_wall = _shoulder(features, cylinder, f_hi, false);
        let need = 3.0 * spec.pitch_mm + reach + TOOL_CLEARANCE_MM;
        let step = if start_wall.is_some() {
            None
        } else {
            _step_above_root(features, cylinder, f_hi, &spec, hi + need)
        };
        if let Some(sw) = start_wall {
            if f_hi - hi < need - 1e-7 {
                let raw_w = 3.0 * spec.pitch_mm + depth * tan15 + reach + TOOL_CLEARANCE_MM;
                let width = (raw_w * 10.0 - 1e-6).ceil() / 10.0;
                let mut extra = JsonMap::new();
                extra.insert(
                    "thread".to_string(),
                    Value::String(spec.designation.clone()),
                );
                extra.insert("end".to_string(), Value::String("start".to_string()));
                extra.insert(
                    "standard".to_string(),
                    Value::String("ISO 2904 thread root".to_string()),
                );
                grooves.push(_groove(
                    cylinder,
                    sw,
                    (f_hi, radius),
                    width,
                    floor,
                    "thread_runout_groove",
                    extra,
                )?);
                hi = hi.min(f_hi - width);
                updated.insert("lead_in_groove".to_string(), Value::Bool(true));
            }
        } else if let Some((wall, z_wall)) = step {
            let raw_w = 3.0 * spec.pitch_mm + depth * tan15 + reach + TOOL_CLEARANCE_MM;
            let width = (raw_w * 10.0 - 1e-6).ceil() / 10.0;
            if z_wall - width <= f_lo + 2.0 * spec.pitch_mm + 1e-7 {
                let mut vals = JsonMap::new();
                vals.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
                vals.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
                return Err(GrooveError::new(
                    format!(
                        "{}: the thread start groove ({} mm) leaves less than {} mm of thread.",
                        spec.designation,
                        fmt_g(width),
                        fmt_g(2.0 * spec.pitch_mm),
                    ),
                    Some("thread_runout_missing"),
                    vec![f_id(cylinder).to_string()],
                    Some(vals),
                    None,
                ));
            }
            let mut g = JsonMap::new();
            g.insert(
                "kind".to_string(),
                Value::String("thread_runout_groove".to_string()),
            );
            g.insert("z0_mm".to_string(), Value::from(z_wall - width));
            g.insert("z1_mm".to_string(), Value::from(z_wall));
            g.insert("width_mm".to_string(), Value::from(width));
            g.insert("floor_radius_mm".to_string(), Value::from(floor));
            g.insert("radius_mm".to_string(), Value::from(radius));
            g.insert("depth_mm".to_string(), Value::from(radius - floor));
            g.insert("wall_z_mm".to_string(), Value::from(z_wall));
            g.insert("toward".to_string(), Value::from(-1));
            g.insert(
                "cylinder_feature_id".to_string(),
                Value::String(f_id(cylinder).to_string()),
            );
            g.insert(
                "wall_feature_id".to_string(),
                Value::String(f_id(wall).to_string()),
            );
            g.insert(
                "thread".to_string(),
                Value::String(spec.designation.clone()),
            );
            g.insert("end".to_string(), Value::String("start".to_string()));
            g.insert(
                "standard".to_string(),
                Value::String("ISO 2904 thread root".to_string()),
            );
            grooves.push(g);
            hi = hi.min(z_wall - width);
            updated.insert("lead_in_groove".to_string(), Value::Bool(true));
        }
        let end_wall = _shoulder(features, cylinder, f_lo, false);
        if let Some(ew) = end_wall {
            if lo - f_lo < 2.0 * spec.pitch_mm - 1e-7 {
                let runout = spec.pitch_mm;
                let width = ((runout + reach + TOOL_CLEARANCE_MM) * 10.0 - 1e-6).ceil() / 10.0;
                let mut extra = JsonMap::new();
                extra.insert(
                    "thread".to_string(),
                    Value::String(spec.designation.clone()),
                );
                extra.insert("end".to_string(), Value::String("end".to_string()));
                extra.insert(
                    "standard".to_string(),
                    Value::String("ISO 2904 thread root".to_string()),
                );
                grooves.push(_groove(
                    cylinder,
                    ew,
                    (f_lo, radius),
                    width,
                    floor,
                    "thread_runout_groove",
                    extra,
                )?);
                lo = lo.max(f_lo + width);
                updated.insert("g76_runout_groove".to_string(), Value::Bool(true));
            }
        }
        if hi - lo < 2.0 * spec.pitch_mm - 1e-7 {
            let mut vals = JsonMap::new();
            vals.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
            vals.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
            return Err(GrooveError::new(
                format!(
                    "{}: after the thread grooves, the thread is {} mm long. It needs at least {} mm.",
                    spec.designation,
                    fmt_g(0.0_f64.max(hi - lo)),
                    fmt_g(2.0 * spec.pitch_mm),
                ),
                Some("thread_runout_missing"),
                vec![f_id(cylinder).to_string()],
                Some(vals),
                None,
            ));
        }
        if lo != orig_lo || hi != orig_hi {
            updated.insert("z_from_mm".to_string(), Value::from(hi));
            updated.insert("z_to_mm".to_string(), Value::from(lo));
            let req_z = if a > b { vec![b, a] } else { vec![a, b] };
            updated.insert(
                "requested_z_mm".to_string(),
                Value::Array(req_z.into_iter().map(Value::from).collect()),
            );
        }
        out.push(Value::Object(updated));
    }
    Ok((grooves, out))
}

// py: lathe_cam/part_grooves.py::_metric_runout_groove @ 20c521e4c107
pub fn _metric_runout_groove(
    item: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    high_end: bool,
) -> Result<(Option<JsonMap<String, Value>>, JsonMap<String, Value>), GrooveError> {
    let parsed = (|| -> Option<(&'static str, crate::thread_spec::ThreadSpec, f64, f64)> {
        let side = normalize_side(item.get("side")?.as_str()?).ok()?;
        let spec = parse_thread_spec(item.get("designation")?.as_str()?, Some(side), None).ok()?;
        let a = val_f64(item.get("z_from_mm"))?;
        let b = val_f64(item.get("z_to_mm"))?;
        Some((side, spec, a, b))
    })();
    let Some((side, spec, mut a, mut b)) = parsed else {
        return Ok((None, item.clone()));
    };
    if side != "od"
        || item.get("hand").and_then(Value::as_str) == Some("left")
        || item
            .get("g76_runout_groove")
            .and_then(Value::as_bool)
            .unwrap_or(false)
    {
        return Ok((None, item.clone()));
    }
    if a.min(b) >= 0.0 && a.max(b) > 0.0 {
        a = -a;
        b = -b;
    }
    let (mut lo, mut hi) = if a <= b { (a, b) } else { (b, a) };
    let cyls = _od_cylinders(features);
    let cylinder = cyls.iter().copied().find(|f| {
        let pts = pts_zr(f);
        let Some(first) = pts.first() else {
            return false;
        };
        let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        (2.0 * first.1 - spec.major_mm).abs() <= 0.2 + 1e-9
            && min_z - 1e-7 <= lo
            && max_z + 1e-7 >= hi
    });
    let Some(cylinder) = cylinder else {
        return Ok((None, item.clone()));
    };
    let cyl_pts = pts_zr(cylinder);
    let f_lo = cyl_pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let f_hi = cyl_pts
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let (f_end, runout) = if high_end {
        (f_hi, f_hi - hi)
    } else {
        (f_lo, lo - f_lo)
    };
    let Some(wall) = _shoulder(features, cylinder, f_end, true) else {
        return Ok((None, item.clone()));
    };
    if runout >= 2.0 * spec.pitch_mm - 1e-7 {
        return Ok((None, item.clone()));
    }
    let z_key = if high_end { "z1_mm" } else { "z0_mm" };
    if features.iter().any(|f| {
        f.get("kind").and_then(Value::as_str) == Some("groove")
            && f.get("side").and_then(Value::as_str) == Some("od")
            && (val_f64(f.get(z_key)).unwrap_or(f64::INFINITY) - f_end).abs() < 1e-6
    }) {
        return Ok((None, item.clone()));
    }
    let din = din76_form_a(spec.pitch_mm);
    let radius = cyl_pts[0].1;
    let mut values = JsonMap::new();
    values.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
    values.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
    values.insert(
        "available_runout_mm".to_string(),
        Value::from(py_round(0.0_f64.max(runout), 6)),
    );
    values.insert(
        "required_runout_mm".to_string(),
        Value::from(2.0 * spec.pitch_mm),
    );
    let Some(din) = din else {
        return Err(GrooveError::new(
            format!(
                "{}: DIN 76-1 has no undercut for pitch {} mm in the engine table.",
                spec.designation,
                fmt_g(spec.pitch_mm),
            ),
            Some("thread_runout_missing"),
            vec![f_id(cylinder).to_string(), f_id(wall).to_string()],
            Some(values),
            Some("thread_runout_groove_not_possible"),
        ));
    };
    let g1_min = val_f64(din.get("g1_min_mm")).unwrap_or(0.0);
    let g2_max = val_f64(din.get("g2_max_mm")).unwrap_or(0.0);
    let below_major = val_f64(din.get("diameter_below_major_mm")).unwrap_or(0.0);
    let need = spec.pitch_mm + tool_tip_reach_mm(&spec) + TOOL_CLEARANCE_MM;
    let width = g1_min.max((need * 10.0 - 1e-6).ceil() / 10.0);
    let floor = (spec.major_mm - below_major) / 2.0;
    values.insert("groove_width_mm".to_string(), Value::from(width));
    values.insert("g1_min_mm".to_string(), Value::from(g1_min));
    values.insert("g2_max_mm".to_string(), Value::from(g2_max));
    values.insert("floor_diameter_mm".to_string(), Value::from(2.0 * floor));
    if width > g2_max + 1e-9 || floor >= spec.external_minor_mm / 2.0 - 1e-9 {
        return Err(GrooveError::new(
            format!(
                "{}: the G76 pull-out needs a {} mm runout groove; DIN 76-1 form A allows {} mm.",
                spec.designation,
                fmt_g(width),
                fmt_g(g2_max),
            ),
            Some("thread_runout_missing"),
            vec![f_id(cylinder).to_string(), f_id(wall).to_string()],
            Some(values),
            Some("thread_runout_groove_not_possible"),
        ));
    }
    let mut extra = JsonMap::new();
    extra.insert(
        "thread".to_string(),
        Value::String(spec.designation.clone()),
    );
    extra.insert("end".to_string(), Value::String("end".to_string()));
    extra.insert(
        "standard".to_string(),
        Value::String("DIN 76-1 form A".to_string()),
    );
    extra.insert("din76".to_string(), Value::Object(din));
    extra.insert(
        "corner_feature_id".to_string(),
        Value::String(f_id(wall).to_string()),
    );
    let groove = _groove(
        cylinder,
        wall,
        (f_end, radius),
        width,
        floor,
        "thread_runout_groove",
        extra,
    )?;
    if high_end {
        hi = hi.min(f_hi - width);
    } else {
        lo = lo.max(f_lo + width);
    }
    if hi - lo < 2.0 * spec.pitch_mm - 1e-7 {
        return Err(GrooveError::new(
            format!(
                "{}: after the runout groove, the thread is {} mm long. It needs at least {} mm.",
                spec.designation,
                fmt_g(0.0_f64.max(hi - lo)),
                fmt_g(2.0 * spec.pitch_mm),
            ),
            Some("thread_runout_missing"),
            vec![f_id(cylinder).to_string()],
            Some(values),
            Some("thread_runout_groove_not_possible"),
        ));
    }
    let mut updated = item.clone();
    updated.insert("g76_runout_groove".to_string(), Value::Bool(true));
    updated.insert("z_from_mm".to_string(), Value::from(hi));
    updated.insert("z_to_mm".to_string(), Value::from(lo));
    let req_z = if a > b { vec![b, a] } else { vec![a, b] };
    updated.insert(
        "requested_z_mm".to_string(),
        Value::Array(req_z.into_iter().map(Value::from).collect()),
    );
    Ok((Some(groove), updated))
}

// py: lathe_cam/part_grooves.py::setup2_runout_grooves @ 3f5777eba293
pub fn setup2_runout_grooves(
    items: &[Value],
    features: &[JsonMap<String, Value>],
) -> Result<Vec<JsonMap<String, Value>>, GrooveError> {
    let mut grooves: Vec<JsonMap<String, Value>> = Vec::new();
    for item_val in items {
        let Some(item) = item_val.as_object() else {
            continue;
        };
        let (groove, _item) = _metric_runout_groove(item, features, true)?;
        if let Some(mut g) = groove {
            g.insert(
                "setup".to_string(),
                Value::String("second_setup".to_string()),
            );
            grooves.push(g);
        }
    }
    Ok(grooves)
}

// py: lathe_cam/part_grooves.py::fit_runout_grooves @ 1296233c742c
pub fn fit_runout_grooves(items: &[Value], features: &[JsonMap<String, Value>]) -> Vec<Value> {
    let mut out: Vec<Value> = Vec::new();
    for item_val in items {
        let Some(item) = item_val.as_object() else {
            out.push(item_val.clone());
            continue;
        };
        let parsed = (|| -> Option<(crate::thread_spec::ThreadSpec, f64, f64)> {
            if item.get("confirmed") != Some(&Value::Bool(true))
                || item
                    .get("g76_runout_groove")
                    .and_then(Value::as_bool)
                    .unwrap_or(false)
                || item.get("hand").and_then(Value::as_str) == Some("left")
                || normalize_side(item.get("side")?.as_str()?).ok()? != "od"
            {
                return None;
            }
            let spec =
                parse_thread_spec(item.get("designation")?.as_str()?, Some("od"), None).ok()?;
            let a = val_f64(item.get("z_from_mm"))?;
            let b = val_f64(item.get("z_to_mm"))?;
            Some((spec, a, b))
        })();
        let Some((spec, mut a, mut b)) = parsed else {
            out.push(item_val.clone());
            continue;
        };
        if spec.form != "metric" {
            out.push(item_val.clone());
            continue;
        }
        if a.min(b) >= 0.0 && a.max(b) > 0.0 {
            a = -a;
            b = -b;
        }
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        let groove = features.iter().find(|f| {
            if f.get("kind").and_then(Value::as_str) != Some("groove")
                || f.get("side").and_then(Value::as_str) != Some("od")
            {
                return false;
            }
            let (Some(gz0), Some(gz1)) = (val_f64(f.get("z0_mm")), val_f64(f.get("z1_mm"))) else {
                return false;
            };
            let gr = val_f64(f.get("radius_mm")).unwrap_or(f64::INFINITY);
            gz0 - 1e-6 <= lo
                && lo < gz1 - 1e-7
                && gz1 < hi - 2.0 * spec.pitch_mm
                && gr <= spec.external_minor_mm / 2.0
        });
        let Some(groove) = groove else {
            out.push(item_val.clone());
            continue;
        };
        let gz1 = val_f64(groove.get("z1_mm")).unwrap_or(lo);
        let mut updated = item.clone();
        updated.insert("g76_runout_groove".to_string(), Value::Bool(true));
        updated.insert("z_from_mm".to_string(), Value::from(hi));
        updated.insert("z_to_mm".to_string(), Value::from(gz1));
        let req_z = if a > b { vec![b, a] } else { vec![a, b] };
        updated.insert(
            "requested_z_mm".to_string(),
            Value::Array(req_z.into_iter().map(Value::from).collect()),
        );
        out.push(Value::Object(updated));
    }
    out
}

// py: lathe_cam/part_grooves.py::merge_grooves @ e6d3493ffacd
pub fn merge_grooves(grooves: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    let ordered = py_sorted_by_key(
        grooves,
        |g| g.get("kind").and_then(Value::as_str) != Some("thread_runout_groove"),
        false,
    );
    let mut merged: IndexMap<(i64, i64, String), JsonMap<String, Value>> = IndexMap::new();
    for groove in ordered {
        let wz = py_round(val_f64(groove.get("wall_z_mm")).unwrap_or(0.0), 6);
        let wz_key = (wz * 1_000_000.0).round() as i64;
        let toward = groove.get("toward").and_then(Value::as_i64).unwrap_or(0);
        let cyl = groove
            .get("cylinder_feature_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let key = (wz_key, toward, cyl);
        if let Some(kept) = merged.get_mut(&key) {
            if let Some(Value::Array(members)) = kept.get_mut("members") {
                members.push(Value::Object(groove.clone()));
            }
            if let Some(cfid) = groove
                .get("corner_feature_id")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            {
                kept.insert(
                    "corner_feature_id".to_string(),
                    Value::String(cfid.to_string()),
                );
            }
            if let Some(Value::Array(kinds)) = kept.get_mut("kinds") {
                kinds.push(groove.get("kind").cloned().unwrap_or(Value::Null));
            }
            let z0 = val_f64(kept.get("z0_mm"))
                .unwrap_or(0.0)
                .min(val_f64(groove.get("z0_mm")).unwrap_or(0.0));
            let z1 = val_f64(kept.get("z1_mm"))
                .unwrap_or(0.0)
                .max(val_f64(groove.get("z1_mm")).unwrap_or(0.0));
            let floor_r = val_f64(kept.get("floor_radius_mm"))
                .unwrap_or(0.0)
                .min(val_f64(groove.get("floor_radius_mm")).unwrap_or(0.0));
            let r = val_f64(kept.get("radius_mm")).unwrap_or(0.0);
            kept.insert("z0_mm".to_string(), Value::from(z0));
            kept.insert("z1_mm".to_string(), Value::from(z1));
            kept.insert("width_mm".to_string(), Value::from(z1 - z0));
            kept.insert("floor_radius_mm".to_string(), Value::from(floor_r));
            kept.insert("depth_mm".to_string(), Value::from(r - floor_r));
        } else {
            let mut item = groove.clone();
            let kind_v = groove.get("kind").cloned().unwrap_or(Value::Null);
            item.insert("kinds".to_string(), Value::Array(vec![kind_v]));
            item.insert(
                "members".to_string(),
                Value::Array(vec![Value::Object(groove.clone())]),
            );
            merged.insert(key, item);
        }
    }
    merged.into_values().collect()
}

// py: lathe_cam/part_grooves.py::standard_centre_holes @ d8b7c2f8076a
pub fn standard_centre_holes(
    features: &[JsonMap<String, Value>],
    rows: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let options = request.get("options").and_then(Value::as_object);
    if options.and_then(|o| o.get("standard_centre_holes")) != Some(&Value::Bool(true)) {
        return Vec::new();
    }
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    for bore in features {
        let openings: Vec<i64> = bore
            .get("openings")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_i64)
            .collect();
        if bore.get("kind").and_then(Value::as_str) == Some("centre_hole")
            && openings == [1]
            && bore.get("centre_form").and_then(Value::as_str) == Some("cone")
        {
            if let Some(change) = _cone_centre_hole(bore, rows) {
                out.push(change);
            }
            continue;
        }
        let Some(seat_start) = val_f64(bore.get("seat_start_z_mm")) else {
            continue;
        };
        if bore.get("kind").and_then(Value::as_str) != Some("centre_hole")
            || openings != [1]
            || bore.get("centre_form").and_then(Value::as_str) != Some("A")
        {
            continue;
        }
        let pilot = val_f64(bore.get("pilot_diameter_mm")).unwrap_or(0.0);
        let dmax = val_f64(bore.get("diameter_max_mm")).unwrap_or(0.0);
        let drills: Vec<&JsonMap<String, Value>> = rows
            .iter()
            .filter(|r| {
                let std_str = r.get("standard").and_then(Value::as_str).unwrap_or("None");
                r.get("tool_kind").and_then(Value::as_str) == Some("centre_drill")
                    && val_f64(r.get("countersink_angle_deg")) == Some(60.0)
                    && !std_str.contains("form B")
                    && val_f64(r.get("drill_dia_mm")).is_some_and(|d| {
                        d != 0.0 && (d - pilot).abs() <= CENTRE_PILOT_MATCH_MM + 1e-9
                    })
                    && val_f64(r.get("actual_shank_mm"))
                        .is_some_and(|s| s != 0.0 && dmax <= s + 1e-7)
                    && val_f64(r.get("pilot_length_mm")).is_some_and(|l| l != 0.0)
                    && val_f64(r.get("point_angle_deg")).is_some_and(|a| a != 0.0)
            })
            .collect();
        if drills.is_empty() {
            continue;
        }
        let row = drills
            .into_iter()
            .min_by_key(|r| {
                (
                    r.get("stocked") == Some(&Value::Bool(false)),
                    r.get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string(),
                )
            })
            .unwrap();
        let bz0 = val_f64(bore.get("z0_mm")).unwrap_or(0.0);
        let bz1 = val_f64(bore.get("z1_mm")).unwrap_or(0.0);
        let depth = seat_start - bz0;
        let max_pilot = row
            .get("pilot_length_range_mm")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
            .map(|a| {
                a.iter()
                    .filter_map(|v| val_f64(Some(v)))
                    .fold(f64::NEG_INFINITY, f64::max)
            })
            .unwrap_or_else(|| val_f64(row.get("pilot_length_mm")).unwrap_or(0.0));
        if depth <= max_pilot + 1e-7 {
            continue;
        }
        let mut drill_sub = JsonMap::new();
        for k in [
            "drill_dia_mm",
            "actual_shank_mm",
            "point_angle_deg",
            "pilot_length_mm",
            "countersink_angle_deg",
        ] {
            drill_sub.insert(k.to_string(), row.get(k).cloned().unwrap_or(Value::Null));
        }
        let mut ch = JsonMap::new();
        ch.insert("kind".to_string(), Value::String(CENTRE_KIND.to_string()));
        ch.insert(
            "bore_feature_id".to_string(),
            Value::String(f_id(bore).to_string()),
        );
        ch.insert(
            "designation".to_string(),
            row.get("designation").cloned().unwrap_or(Value::Null),
        );
        ch.insert(
            "standard".to_string(),
            row.get("standard").cloned().unwrap_or(Value::Null),
        );
        ch.insert("drill".to_string(), Value::Object(drill_sub));
        ch.insert("pilot_radius_mm".to_string(), Value::from(pilot / 2.0));
        ch.insert("z0_mm".to_string(), Value::from(bz0));
        ch.insert("z1_mm".to_string(), Value::from(bz1));
        ch.insert("seat_start_z_mm".to_string(), Value::from(seat_start));
        ch.insert("modelled_pilot_depth_mm".to_string(), Value::from(depth));
        out.push(ch);
    }
    out
}

// py: lathe_cam/part_grooves.py::_cone_centre_hole @ 63cd7eee56fe
pub fn _cone_centre_hole(
    bore: &JsonMap<String, Value>,
    rows: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let hooks = AXIAL_HOLES_HOOKS.get()?;
    let seat_off = (hooks.centre_seat_deviation_mm)(bore)?;
    let mouth = val_f64(bore.get("diameter_max_mm")).unwrap_or(0.0);
    if seat_off > CENTRE_SEAT_TOL_MM || mouth <= 0.0 {
        return None;
    }
    let drills: Vec<&JsonMap<String, Value>> = rows
        .iter()
        .filter(|r| {
            let std_str = r.get("standard").and_then(Value::as_str).unwrap_or("None");
            r.get("tool_kind").and_then(Value::as_str) == Some("centre_drill")
                && val_f64(r.get("countersink_angle_deg")) == Some(60.0)
                && !std_str.contains("form B")
                && !std_str.contains("form R")
                && val_f64(r.get("drill_dia_mm")).is_some_and(|d| d != 0.0 && d < mouth - 1e-6)
                && val_f64(r.get("actual_shank_mm")).is_some_and(|s| s != 0.0 && mouth <= s + 1e-7)
                && val_f64(r.get("pilot_length_mm")).is_some_and(|l| l != 0.0)
                && val_f64(r.get("point_angle_deg")).is_some_and(|a| a != 0.0)
        })
        .collect();
    if drills.is_empty() {
        return None;
    }
    let half: Vec<&JsonMap<String, Value>> = drills
        .iter()
        .copied()
        .filter(|r| val_f64(r.get("drill_dia_mm")).unwrap_or(0.0) <= mouth / 2.0 + 1e-9)
        .collect();
    let size = if !half.is_empty() {
        half.iter()
            .filter_map(|r| val_f64(r.get("drill_dia_mm")))
            .fold(f64::NEG_INFINITY, f64::max)
    } else {
        drills
            .iter()
            .filter_map(|r| val_f64(r.get("drill_dia_mm")))
            .fold(f64::INFINITY, f64::min)
    };
    let row = drills
        .into_iter()
        .filter(|r| val_f64(r.get("drill_dia_mm")) == Some(size))
        .min_by_key(|r| {
            let price = val_f64(r.get("price_inr"))
                .filter(|&p| p != 0.0)
                .unwrap_or(f64::INFINITY);
            (
                r.get("stocked") == Some(&Value::Bool(false)),
                PyFloat(price),
                r.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        })?;
    let bz0 = val_f64(bore.get("z0_mm")).unwrap_or(0.0);
    let bz1 = val_f64(bore.get("z1_mm")).unwrap_or(0.0);
    let seat = bz1 - (mouth - size) / 2.0 / (30.0_f64).to_radians().tan();
    let mut drill_sub = JsonMap::new();
    for k in [
        "drill_dia_mm",
        "actual_shank_mm",
        "point_angle_deg",
        "pilot_length_mm",
        "countersink_angle_deg",
    ] {
        drill_sub.insert(k.to_string(), row.get(k).cloned().unwrap_or(Value::Null));
    }
    let mut ch = JsonMap::new();
    ch.insert("kind".to_string(), Value::String(CENTRE_KIND.to_string()));
    ch.insert(
        "bore_feature_id".to_string(),
        Value::String(f_id(bore).to_string()),
    );
    ch.insert(
        "designation".to_string(),
        row.get("designation").cloned().unwrap_or(Value::Null),
    );
    ch.insert(
        "standard".to_string(),
        row.get("standard").cloned().unwrap_or(Value::Null),
    );
    ch.insert("drill".to_string(), Value::Object(drill_sub));
    ch.insert("pilot_radius_mm".to_string(), Value::from(0.0));
    ch.insert("z0_mm".to_string(), Value::from(bz0));
    ch.insert("z1_mm".to_string(), Value::from(bz1));
    ch.insert("seat_start_z_mm".to_string(), Value::from(seat));
    ch.insert("modelled_pilot_depth_mm".to_string(), Value::from(0.0));
    Some(ch)
}

// py: lathe_cam/part_grooves.py::_centre_hole_shapes @ c572773a1668
pub fn _centre_hole_shapes(
    change: &JsonMap<String, Value>,
) -> ScResult<(TopoDS_Shape, TopoDS_Shape)> {
    let seat = val_f64(change.get("seat_start_z_mm"))
        .ok_or_else(|| ScError::KeyError("seat_start_z_mm".to_string()))?;
    let drill = change
        .get("drill")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("drill".to_string()))?;
    let pilot_r = val_f64(change.get("pilot_radius_mm")).unwrap_or(0.0);
    let drill_dia = val_f64(drill.get("drill_dia_mm")).unwrap_or(0.0);
    let wall = pilot_r.max(drill_dia / 2.0) + 0.05;
    let z0 = val_f64(change.get("z0_mm")).unwrap_or(0.0);
    let mut fill = vec![
        (z0 - 0.05, 0.0),
        (z0 - 0.05, wall),
        (seat, wall),
        (seat, 0.0),
    ];
    let pilot_len = val_f64(drill.get("pilot_length_mm")).unwrap_or(0.0);
    let tip = seat - pilot_len;
    let mut hole: Vec<(f64, f64)> = centre_drill_polygon(drill)?
        .into_iter()
        .map(|(z, r)| (tip + z, r))
        .collect();
    if let Some(flip_len) = val_f64(change.get("flip_length_mm")) {
        fill = flip_points(&fill, flip_len);
        hole = flip_points(&hole, flip_len);
    }
    Ok((_revolved(&fill)?, _revolved(&hole)?))
}

// py: lathe_cam/part_grooves.py::cut_grooves @ 5d752753f56e
pub fn cut_grooves(
    geometry: &StepGeometry,
    grooves: &[JsonMap<String, Value>],
) -> Result<StepGeometry, GrooveError> {
    if grooves.is_empty() {
        return Ok(geometry.clone());
    }
    let map_err = |e: ScError| {
        GrooveError::new(
            e.message().to_string(),
            Some("turning_geometry_unresolved"),
            Vec::new(),
            None,
            None,
        )
    };
    // A SectionTarget forwards `shape` to its 3D geometry (section_target.py SectionTarget.__getattr__).
    let shape_3d;
    let shape_geometry: &StepGeometry =
        match geometry.cache_get::<crate::section_target::SectionTarget>("section_target") {
            Some(target) => {
                shape_3d = target.geometry().map_err(map_err)?;
                &shape_3d
            }
            None => geometry,
        };
    let mut shape = geometry_shape(shape_geometry)?.clone();
    for groove in grooves {
        let kind = groove.get("kind").and_then(Value::as_str).unwrap_or("");
        if kind == CENTRE_KIND {
            let (fill, hole) = _centre_hole_shapes(groove).map_err(map_err)?;
            let fused = boolean("fuse", &shape, &fill).map_err(map_err)?;
            shape = boolean("cut", &fused, &hole).map_err(map_err)?;
            continue;
        }
        if kind == SOCKET_KIND {
            let z0 = val_f64(groove.get("z_from_mm")).unwrap_or(0.0);
            let z1 = val_f64(groove.get("z_to_mm")).unwrap_or(0.0);
            let inner = val_f64(groove.get("hole_radius_mm")).unwrap_or(0.0);
            let small = val_f64(groove.get("small_diameter_mm")).unwrap_or(0.0);
            let made_small = val_f64(groove.get("made_small_diameter_mm")).unwrap_or(0.0);
            let outer = small.max(made_small) / 2.0 + 0.05;
            let mut sections: Vec<(&str, Vec<(f64, f64)>)> = vec![(
                "fuse",
                vec![(z0, inner), (z0, outer), (z1, outer), (z1, inner)],
            )];
            if groove.get("mouth_feature_id").is_some_and(|v| !v.is_null()) {
                let lo = val_f64(groove.get("mouth_z_from_mm")).unwrap_or(0.0);
                let hi = val_f64(groove.get("mouth_z_to_mm")).unwrap_or(0.0);
                let r0 = val_f64(groove.get("modelled_mouth_diameter_mm")).unwrap_or(0.0) / 2.0;
                let modelled_depth = val_f64(groove.get("modelled_depth_mm")).unwrap_or(1.0);
                let slope = (r0 - small / 2.0) / modelled_depth;
                let rim = r0 + (hi + 0.05 - lo) * slope;
                sections.push((
                    "cut",
                    vec![
                        (lo, r0 - 1.0),
                        (lo, r0),
                        (hi + 0.05, rim),
                        (hi + 0.05, r0 - 1.0),
                    ],
                ));
            }
            let flip_len = val_f64(groove.get("flip_length_mm"));
            for (operation, mut section) in sections {
                if let Some(fl) = flip_len {
                    section = flip_points(&section, fl);
                }
                let rev = _revolved(&section).map_err(map_err)?;
                shape = boolean(operation, &shape, &rev).map_err(map_err)?;
            }
            continue;
        }
        if kind == RING_KIND {
            let z0 = val_f64(groove.get("z_from_mm")).unwrap_or(0.0);
            let z1 = val_f64(groove.get("z_to_mm")).unwrap_or(0.0);
            let inner = val_f64(groove.get("from_diameter_mm")).unwrap_or(0.0) / 2.0 - 0.05;
            let outer = val_f64(groove.get("to_diameter_mm")).unwrap_or(0.0) / 2.0;
            let mut section = vec![
                (z0 - 0.05, inner),
                (z0 - 0.05, outer),
                (z1, outer),
                (z1, inner),
            ];
            if let Some(fl) = val_f64(groove.get("flip_length_mm")) {
                section = flip_points(&section, fl);
            }
            let rev = _revolved(&section).map_err(map_err)?;
            shape = boolean("fuse", &shape, &rev).map_err(map_err)?;
            continue;
        }
        if kind == TAP_DEPTH_KIND {
            let r = val_f64(groove.get("drill_diameter_mm")).unwrap_or(0.0) / 2.0;
            let top = val_f64(groove.get("modelled_drill_end_z_mm")).unwrap_or(0.0);
            let end = val_f64(groove.get("drill_end_z_mm")).unwrap_or(0.0);
            let angle = val_f64(groove.get("point_angle_deg")).unwrap_or(118.0);
            let mut section = vec![
                (tap_drill_apex(end, r, angle), 0.0),
                (end, r),
                (top, r),
                (top, 0.0),
            ];
            if let Some(fl) = val_f64(groove.get("flip_length_mm")) {
                section = flip_points(&section, fl);
                section.reverse();
            }
            let rev = _revolved(&section).map_err(map_err)?;
            shape = boolean("cut", &shape, &rev).map_err(map_err)?;
            continue;
        }
        if kind == DRILL_POINT_KIND {
            // The drill point below a flat drawn bottom that no tool makes (drill_point_bottom_v1, PT-008117).
            let r = val_f64(groove.get("drill_diameter_mm")).unwrap_or(0.0) / 2.0;
            let floor = val_f64(groove.get("floor_z_mm")).unwrap_or(0.0);
            let angle = val_f64(groove.get("point_angle_deg")).unwrap_or(118.0);
            let mut section = vec![
                (
                    floor - crate::drill_point_bottom::point_length(2.0 * r, angle),
                    0.0,
                ),
                (floor, r),
                (floor, 0.0),
            ];
            if let Some(fl) = val_f64(groove.get("flip_length_mm")) {
                section = flip_points(&section, fl);
                section.reverse();
            }
            let rev = _revolved(&section).map_err(map_err)?;
            shape = boolean("cut", &shape, &rev).map_err(map_err)?;
            continue;
        }
        if kind == SIZE_KIND {
            let made = val_f64(groove.get("made_diameter_mm")).unwrap_or(0.0) / 2.0;
            let nominal = val_f64(groove.get("nominal_diameter_mm")).unwrap_or(0.0) / 2.0;
            let z0 = val_f64(groove.get("z_from_mm")).unwrap_or(0.0);
            let z1 = val_f64(groove.get("z_to_mm")).unwrap_or(0.0);
            let mut section = if made < nominal {
                vec![
                    (z0, made),
                    (z0, nominal + 0.05),
                    (z1, nominal + 0.05),
                    (z1, made),
                ]
            } else {
                vec![(z0 - 0.05, 0.0), (z0 - 0.05, made), (z1, made), (z1, 0.0)]
            };
            if let Some(fl) = val_f64(groove.get("flip_length_mm")) {
                section = flip_points(&section, fl);
            }
            let op = if made < nominal { "fuse" } else { "cut" };
            let rev = _revolved(&section).map_err(map_err)?;
            shape = boolean(op, &shape, &rev).map_err(map_err)?;
            continue;
        }
        let mut z0 = val_f64(groove.get("z0_mm")).unwrap_or(0.0);
        let mut z1 = val_f64(groove.get("z1_mm")).unwrap_or(0.0);
        if let Some(fl) = val_f64(groove.get("flip_length_mm")) {
            let mut zs: Vec<f64> = flip_points(&[(z0, 0.0), (z1, 0.0)], fl)
                .into_iter()
                .map(|(z, _)| z)
                .collect();
            zs.sort_by(|a, b| a.total_cmp(b));
            z0 = zs[0];
            z1 = zs[1];
        }
        let height = z1 - z0;
        let dir = gp_Dir::new(0.0, 0.0, 1.0)
            .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;
        let axis = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, z0), &dir)
            .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;
        let outer_r = val_f64(groove.get("radius_mm")).unwrap_or(0.0) + 1.0;
        let floor_r = val_f64(groove.get("floor_radius_mm")).unwrap_or(0.0);
        let outer_cyl = BRepPrimAPI_MakeCylinder::new(&axis, outer_r, height)
            .and_then(|mut c| c.Shape())
            .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;
        let inner_cyl = BRepPrimAPI_MakeCylinder::new(&axis, floor_r, height)
            .and_then(|mut c| c.Shape())
            .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;
        let ring = boolean("cut", &outer_cyl, &inner_cyl).map_err(map_err)?;
        shape = boolean("cut", &shape, &ring).map_err(map_err)?;
    }
    let mut unified = ShapeUpgrade_UnifySameDomain::new(&shape, true, true, false)
        .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;
    unified
        .Build()
        .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;
    let unified_shape = unified
        .Shape()
        .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;

    let mut writer = STEPControl_Writer::new();
    writer
        .Transfer(&unified_shape, STEPControl_AsIs)
        .map_err(|e| map_err(ScError::RuntimeError(e.to_string())))?;
    let bytes = writer.write_to_bytes("groove-target.step").map_err(|_| {
        GrooveError::new(
            "The groove target export failed.",
            Some("turning_geometry_unresolved"),
            Vec::new(),
            None,
            None,
        )
    })?;
    let target = load_step_geometry_from_bytes(&bytes, "groove-target.step", None).map_err(|e| {
        GrooveError::new(
            e.to_string(),
            Some("turning_geometry_unresolved"),
            Vec::new(),
            None,
            None,
        )
    })?;
    if target.body_count != 1 {
        return Err(GrooveError::new(
            "The groove change does not keep one solid.",
            Some("turning_geometry_unresolved"),
            Vec::new(),
            None,
            None,
        ));
    }
    Ok(target)
}

// py: lathe_cam/part_grooves.py::_segment @ 6ac18d2b0ae6
pub fn _segment(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    pts_zr(feature)
}

// py: lathe_cam/part_grooves.py::_same_line @ b99351bc4f6d
pub fn _same_line(new: &JsonMap<String, Value>, old: &JsonMap<String, Value>) -> bool {
    if new.get("profile_kind").and_then(Value::as_str) != Some("line")
        || old.get("profile_kind").and_then(Value::as_str) != Some("line")
    {
        return _segment(new) == _segment(old);
    }
    let np = pts_zr(new);
    let op = pts_zr(old);
    if np.is_empty() || op.is_empty() {
        return false;
    }
    let (a0, a1) = (np[0], np[np.len() - 1]);
    let (b0, b1) = (op[0], op[op.len() - 1]);
    let direction = (b1.0 - b0.0, b1.1 - b0.1);
    let length = sc_py::py_hypot(direction.0, direction.1);
    if length < 1e-9 {
        return false;
    }
    let unit = (direction.0 / length, direction.1 / length);
    let offset = |p: (f64, f64)| -> f64 { ((p.0 - b0.0) * unit.1 - (p.1 - b0.1) * unit.0).abs() };
    let along = |p: (f64, f64)| -> f64 { (p.0 - b0.0) * unit.0 + (p.1 - b0.1) * unit.1 };
    if offset(a0) > 1e-6 || offset(a1) > 1e-6 {
        return false;
    }
    let t0 = along(a0);
    let t1 = along(a1);
    let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
    hi.min(length) - lo.max(0.0) > 1e-6
}

// py: lathe_cam/part_grooves.py::kept_feature_ids @ 6040b4e16931
pub fn kept_feature_ids(
    original: &[JsonMap<String, Value>],
    changed: &[JsonMap<String, Value>],
) -> Result<IndexMap<String, String>, GrooveError> {
    let mut used: BTreeSet<String> = BTreeSet::new();
    let mut mapping: IndexMap<String, String> = IndexMap::new();
    for feature in changed {
        let fid = f_id(feature);
        let mut matched: Option<&JsonMap<String, Value>> = None;
        for old in original {
            let old_id = f_id(old);
            if used.contains(old_id)
                || old.get("kind") != feature.get("kind")
                || old.get("side") != feature.get("side")
            {
                continue;
            }
            if fid.starts_with("profile:") && old_id.starts_with("profile:") {
                if _same_line(feature, old) {
                    matched = Some(old);
                    break;
                }
            } else if fid.split(':').next() == old_id.split(':').next() {
                let close = ["z0_mm", "z1_mm", "diameter_min_mm", "diameter_max_mm"]
                    .iter()
                    .all(|&k| {
                        let fv = val_f64(feature.get(k)).unwrap_or(0.0);
                        let ov = val_f64(old.get(k)).unwrap_or(0.0);
                        (fv - ov).abs() < 1e-6
                    });
                if close {
                    matched = Some(old);
                    break;
                }
            }
        }
        if let Some(m) = matched {
            let mid = f_id(m).to_string();
            used.insert(mid.clone());
            mapping.insert(fid.to_string(), mid);
        } else {
            mapping.insert(fid.to_string(), fid.replacen("section:", "relief:", 1));
        }
    }
    let unique: BTreeSet<&String> = mapping.values().collect();
    if unique.len() != mapping.len() {
        return Err(GrooveError::new(
            "The groove change gave two features one id.",
            Some("turning_geometry_unresolved"),
            Vec::new(),
            None,
            None,
        ));
    }
    Ok(mapping)
}

// py: lathe_cam/part_grooves.py::translate_result_ids @ cb1bc2e8bcaf
pub fn translate_result_ids(
    result: &mut JsonMap<String, Value>,
    mapping: &IndexMap<String, String>,
) {
    if mapping.is_empty() {
        return;
    }
    fn one(value: &Value, mapping: &IndexMap<String, String>) -> Value {
        if let Some(s) = value.as_str() {
            if let Some(mapped) = mapping.get(s) {
                return Value::String(mapped.clone());
            }
        }
        value.clone()
    }
    fn walk(node: &mut Value, mapping: &IndexMap<String, String>) {
        match node {
            Value::Array(arr) => {
                for item in arr.iter_mut() {
                    walk(item, mapping);
                }
            }
            Value::Object(map) => {
                let is_part_kind = map
                    .get("kind")
                    .and_then(Value::as_str)
                    .is_some_and(|k| PART_KINDS.contains(&k));
                let keys: Vec<String> = map.keys().cloned().collect();
                for key in keys {
                    let is_fixed =
                        key == "corner_feature_id" || (is_part_kind && key == "source_feature_ids");
                    if ID_KEYS.contains(&key.as_str()) && !is_fixed {
                        if let Some(val) = map.get(&key).cloned() {
                            let replaced = match val {
                                Value::Array(arr) => {
                                    Value::Array(arr.iter().map(|v| one(v, mapping)).collect())
                                }
                                other => one(&other, mapping),
                            };
                            map.insert(key, replaced);
                        }
                    } else if let Some(val) = map.get_mut(&key) {
                        if val.is_object() || val.is_array() {
                            walk(val, mapping);
                        }
                    }
                }
            }
            _ => {}
        }
    }
    for key in ID_COLLECTIONS {
        if let Some(val) = result.get_mut(key) {
            walk(val, mapping);
        }
    }
    if let Some(val) = result.get_mut("part_changes") {
        walk(val, mapping);
    }
}

// py: lathe_cam/part_grooves.py::attach_corner_geometry @ b6d3163989eb
pub fn attach_corner_geometry(
    result: &mut JsonMap<String, Value>,
    index: &GeometryIndex<'_>,
    mapping: &IndexMap<String, String>,
) {
    let raw: IndexMap<String, String> = mapping
        .iter()
        .map(|(new_id, kept_id)| (kept_id.clone(), new_id.clone()))
        .collect();
    for key in ["deviations", "part_changes"] {
        if let Some(Value::Array(rows)) = result.get_mut(key) {
            for row_val in rows.iter_mut() {
                let Some(row) = row_val.as_object_mut() else {
                    continue;
                };
                let kind = row.get("kind").and_then(Value::as_str).unwrap_or("");
                if PART_KINDS.contains(&kind) && kind != CENTRE_KIND {
                    let ids: Vec<String> = row
                        .get("source_feature_ids")
                        .and_then(Value::as_array)
                        .into_iter()
                        .flatten()
                        .filter_map(Value::as_str)
                        .map(|fid| raw.get(fid).cloned().unwrap_or_else(|| fid.to_string()))
                        .collect();
                    let use_final =
                        row.get("setup_id").and_then(Value::as_str) == Some("second_setup");
                    let (face_ids, edge_ids) = index.geometry_of_row(
                        Some(&ids),
                        Some("profile_corner_tool_unavailable"),
                        use_final,
                    );
                    row.insert(
                        "face_ids".to_string(),
                        Value::Array(face_ids.into_iter().map(Value::from).collect()),
                    );
                    row.insert(
                        "edge_ids".to_string(),
                        Value::Array(edge_ids.into_iter().map(Value::from).collect()),
                    );
                }
            }
        }
    }
}

// py: lathe_cam/part_grooves.py::deviation @ 826dd0f22b97
pub fn deviation(
    groove: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> JsonMap<String, Value> {
    let kind = groove.get("kind").and_then(Value::as_str).unwrap_or("");
    if kind == CENTRE_KIND {
        return centre_deviation(groove, features);
    }
    if kind == RELIEF_STANDARD_KIND {
        return relief_deviation(groove, features);
    }
    let gz0 = val_f64(groove.get("z0_mm")).unwrap_or(0.0);
    let gz1 = val_f64(groove.get("z1_mm")).unwrap_or(0.0);
    let feature = features.iter().find(|f| {
        f.get("kind").and_then(Value::as_str) == Some("groove")
            && f.get("side").and_then(Value::as_str) == Some("od")
            && (val_f64(f.get("z0_mm")).unwrap_or(f64::INFINITY) - gz0).abs() < 1e-5
            && (val_f64(f.get("z1_mm")).unwrap_or(f64::INFINITY) - gz1).abs() < 1e-5
    });
    let mut row = JsonMap::new();
    row.insert("kind".to_string(), Value::String(kind.to_string()));
    row.insert(
        "feature_id".to_string(),
        feature
            .and_then(|f| f.get("feature_id").cloned())
            .unwrap_or(Value::Null),
    );
    let cfid = groove
        .get("corner_feature_id")
        .filter(|v| !v.is_null() && v.as_str() != Some(""))
        .or_else(|| groove.get("wall_feature_id"))
        .cloned()
        .unwrap_or(Value::Null);
    row.insert("corner_feature_id".to_string(), cfid);
    row.insert(
        "source_feature_ids".to_string(),
        Value::Array(vec![
            groove
                .get("cylinder_feature_id")
                .cloned()
                .unwrap_or(Value::Null),
            groove
                .get("wall_feature_id")
                .cloned()
                .unwrap_or(Value::Null),
        ]),
    );
    row.insert(
        "width_mm".to_string(),
        Value::from(py_round(val_f64(groove.get("width_mm")).unwrap_or(0.0), 6)),
    );
    row.insert(
        "depth_mm".to_string(),
        Value::from(py_round(val_f64(groove.get("depth_mm")).unwrap_or(0.0), 6)),
    );
    row.insert("z_from_mm".to_string(), Value::from(py_round(gz0, 6)));
    row.insert("z_to_mm".to_string(), Value::from(py_round(gz1, 6)));
    row.insert(
        "corner_z_mm".to_string(),
        Value::from(py_round(val_f64(groove.get("wall_z_mm")).unwrap_or(0.0), 6)),
    );
    row.insert(
        "corner_diameter_mm".to_string(),
        Value::from(py_round(
            2.0 * val_f64(groove.get("radius_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "floor_diameter_mm".to_string(),
        Value::from(py_round(
            2.0 * val_f64(groove.get("floor_radius_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "standard".to_string(),
        groove.get("standard").cloned().unwrap_or(Value::Null),
    );
    if kind == "relief_groove" {
        if let Some(din) = groove.get("din").and_then(Value::as_object) {
            row.insert("din509".to_string(), Value::Object(din.clone()));
        }
        if let Some(aid) = groove
            .get("blade")
            .and_then(Value::as_object)
            .and_then(|b| b.get("assembly_id"))
        {
            row.insert("tool_key".to_string(), aid.clone());
        }
    } else {
        row.insert(
            "thread".to_string(),
            groove.get("thread").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "thread_end".to_string(),
            groove.get("end").cloned().unwrap_or(Value::Null),
        );
        if let Some(din76) = groove.get("din76").and_then(Value::as_object) {
            if !din76.is_empty() {
                row.insert("din76".to_string(), Value::Object(din76.clone()));
            }
        }
    }
    row
}

// py: lathe_cam/part_grooves.py::relief_deviation @ 00fea7dafcae
pub fn relief_deviation(
    groove: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> JsonMap<String, Value> {
    let gz0 = val_f64(groove.get("z0_mm")).unwrap_or(0.0);
    let gz1 = val_f64(groove.get("z1_mm")).unwrap_or(0.0);
    let feature = features.iter().find(|f| {
        f.get("kind").and_then(Value::as_str) == Some("groove")
            && f.get("side").and_then(Value::as_str) == Some("od")
            && (val_f64(f.get("z0_mm")).unwrap_or(f64::INFINITY) - gz0).abs() < 1e-5
            && (val_f64(f.get("z1_mm")).unwrap_or(f64::INFINITY) - gz1).abs() < 1e-5
    });
    let corner = groove
        .get("corner_zr_mm")
        .and_then(Value::as_array)
        .map(|a| {
            (
                val_f64(a.first()).unwrap_or(0.0),
                val_f64(a.get(1)).unwrap_or(0.0),
            )
        })
        .unwrap_or((0.0, 0.0));
    let depth = val_f64(groove.get("depth_mm")).unwrap_or(0.0);
    let mut row = JsonMap::new();
    row.insert(
        "kind".to_string(),
        Value::String(RELIEF_STANDARD_KIND.to_string()),
    );
    row.insert(
        "feature_id".to_string(),
        feature
            .and_then(|f| f.get("feature_id").cloned())
            .unwrap_or(Value::Null),
    );
    row.insert(
        "corner_feature_id".to_string(),
        groove
            .get("corner_feature_id")
            .cloned()
            .unwrap_or(Value::Null),
    );
    row.insert(
        "source_feature_ids".to_string(),
        groove
            .get("source_feature_ids")
            .cloned()
            .unwrap_or(Value::Array(Vec::new())),
    );
    row.insert(
        "drawn_width_mm".to_string(),
        Value::from(py_round(
            val_f64(groove.get("drawn_width_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "drawn_depth_mm".to_string(),
        Value::from(py_round(depth, 6)),
    );
    row.insert(
        "width_mm".to_string(),
        Value::from(py_round(val_f64(groove.get("width_mm")).unwrap_or(0.0), 6)),
    );
    row.insert("depth_mm".to_string(), Value::from(py_round(depth, 6)));
    row.insert("z_from_mm".to_string(), Value::from(py_round(gz0, 6)));
    row.insert("z_to_mm".to_string(), Value::from(py_round(gz1, 6)));
    row.insert(
        "corner_z_mm".to_string(),
        Value::from(py_round(corner.0, 6)),
    );
    row.insert(
        "corner_diameter_mm".to_string(),
        Value::from(py_round(2.0 * corner.1, 6)),
    );
    row.insert(
        "floor_diameter_mm".to_string(),
        Value::from(py_round(
            2.0 * val_f64(groove.get("floor_radius_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "tool_key".to_string(),
        groove
            .get("blade")
            .and_then(Value::as_object)
            .and_then(|b| b.get("assembly_id"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    row.insert(
        "shoulder_feature_id".to_string(),
        groove
            .get("cylinder_feature_id")
            .cloned()
            .unwrap_or(Value::Null),
    );
    row.insert(
        "shoulder_diameter_mm".to_string(),
        Value::from(py_round(
            val_f64(groove.get("shoulder_diameter_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "drawn_shoulder_length_mm".to_string(),
        Value::from(py_round(
            val_f64(groove.get("drawn_shoulder_length_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "shoulder_length_mm".to_string(),
        Value::from(py_round(
            val_f64(groove.get("shoulder_length_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row
}

// py: lathe_cam/part_grooves.py::centre_deviation @ 500b55e01b9d
pub fn centre_deviation(
    change: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> JsonMap<String, Value> {
    let drill = change.get("drill").and_then(Value::as_object);
    let pilot_len = drill
        .and_then(|d| val_f64(d.get("pilot_length_mm")))
        .unwrap_or(0.0);
    let drill_dia = drill
        .and_then(|d| val_f64(d.get("drill_dia_mm")))
        .unwrap_or(0.0);
    let seat = val_f64(change.get("seat_start_z_mm")).unwrap_or(0.0);
    let tip = seat - pilot_len;
    let cz1 = val_f64(change.get("z1_mm")).unwrap_or(0.0);
    let feature = features.iter().find(|f| {
        f.get("kind").and_then(Value::as_str) == Some("centre_hole")
            && (val_f64(f.get("z1_mm")).unwrap_or(f64::INFINITY) - cz1).abs() < 1e-5
    });
    let bore_fid = change
        .get("bore_feature_id")
        .cloned()
        .unwrap_or(Value::Null);
    let mut row = JsonMap::new();
    row.insert("kind".to_string(), Value::String(CENTRE_KIND.to_string()));
    row.insert(
        "feature_id".to_string(),
        feature
            .and_then(|f| f.get("feature_id").cloned())
            .unwrap_or(Value::Null),
    );
    row.insert("corner_feature_id".to_string(), bore_fid.clone());
    row.insert(
        "source_feature_ids".to_string(),
        Value::Array(vec![bore_fid]),
    );
    row.insert(
        "designation".to_string(),
        change.get("designation").cloned().unwrap_or(Value::Null),
    );
    row.insert(
        "standard".to_string(),
        change.get("standard").cloned().unwrap_or(Value::Null),
    );
    row.insert(
        "pilot_diameter_mm".to_string(),
        Value::from(py_round(drill_dia, 6)),
    );
    row.insert(
        "modelled_pilot_diameter_mm".to_string(),
        Value::from(py_round(
            2.0 * val_f64(change.get("pilot_radius_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "modelled_pilot_depth_mm".to_string(),
        Value::from(py_round(
            val_f64(change.get("modelled_pilot_depth_mm")).unwrap_or(0.0),
            6,
        )),
    );
    row.insert(
        "pilot_depth_mm".to_string(),
        Value::from(py_round(pilot_len, 6)),
    );
    row.insert("z_from_mm".to_string(), Value::from(py_round(tip, 6)));
    row.insert("z_to_mm".to_string(), Value::from(py_round(cz1, 6)));
    row.insert(
        "modelled_z_from_mm".to_string(),
        Value::from(py_round(val_f64(change.get("z0_mm")).unwrap_or(0.0), 6)),
    );
    row.insert(
        "face_ids".to_string(),
        change
            .get("face_ids")
            .and_then(Value::as_array)
            .cloned()
            .map(Value::Array)
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    row.insert("edge_ids".to_string(), Value::Array(Vec::new()));
    row
}

// py: lathe_cam/part_grooves.py::hole_walls @ 2dcfbc2e86c1
pub fn hole_walls(
    features: &[JsonMap<String, Value>],
    hole: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let hole_id = f_id(hole);
    let hz0 = val_f64(hole.get("z0_mm")).unwrap_or(0.0);
    let hz1 = val_f64(hole.get("z1_mm")).unwrap_or(0.0);
    let hmax_r = val_f64(hole.get("diameter_max_mm")).unwrap_or(0.0) / 2.0;
    features
        .iter()
        .filter(|f| {
            if f_id(f) == hole_id && *f == hole {
                return true;
            }
            let points = pts_zr(f);
            matches!(
                f.get("side").and_then(Value::as_str),
                Some("id" | "radial_wall")
            ) && !points.is_empty()
                && points
                    .iter()
                    .all(|&(z, r)| hz0 - 1e-6 <= z && z <= hz1 + 1e-6 && r <= hmax_r + 1e-6)
        })
        .cloned()
        .collect()
}

// py: lathe_cam/part_grooves.py::changed_final_features @ d9857ad000e0
pub fn changed_final_features(
    final_features: &[JsonMap<String, Value>],
    changed: &[JsonMap<String, Value>],
    changes: &[JsonMap<String, Value>],
) -> Result<Vec<JsonMap<String, Value>>, GrooveError> {
    let mut out: Vec<JsonMap<String, Value>> = final_features.to_vec();
    for change in changes {
        let bore_fid = change
            .get("bore_feature_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let cz1 = val_f64(change.get("z1_mm")).unwrap_or(0.0);
        let old = out.iter().find(|f| f_id(f) == bore_fid).cloned();
        let new = changed
            .iter()
            .find(|f| {
                f.get("kind").and_then(Value::as_str) == Some("centre_hole")
                    && (val_f64(f.get("z1_mm")).unwrap_or(f64::INFINITY) - cz1).abs() < 1e-5
            })
            .cloned();
        let (Some(old), Some(new)) = (old, new) else {
            return Err(GrooveError::new(
                "The centre hole change has no hole feature.",
                Some("turning_geometry_unresolved"),
                Vec::new(),
                None,
                None,
            ));
        };
        let gone: BTreeSet<String> = hole_walls(&out, &old)
            .into_iter()
            .map(|f| f_id(&f).to_string())
            .collect();
        let added = hole_walls(changed, &new);
        out.retain(|f| !gone.contains(f_id(f)));
        let mut kept: IndexMap<String, JsonMap<String, Value>> = out
            .iter()
            .map(|f| (f_id(f).to_string(), f.clone()))
            .collect();
        for f in added {
            let fid = f_id(&f).to_string();
            if let Some(same) = kept.get(&fid) {
                if pts_zr(same) != pts_zr(&f) {
                    let new_fid = fid.replacen("section:", "relief:", 1);
                    if new_fid == fid || kept.contains_key(&new_fid) {
                        return Err(GrooveError::new(
                            "The centre hole change gave two features one id.",
                            Some("turning_geometry_unresolved"),
                            Vec::new(),
                            None,
                            None,
                        ));
                    }
                    let mut renamed = f;
                    renamed.insert("feature_id".to_string(), Value::String(new_fid.clone()));
                    kept.insert(new_fid, renamed.clone());
                    out.push(renamed);
                }
            } else {
                kept.insert(fid, f.clone());
                out.push(f);
            }
        }
    }
    Ok(out)
}

// py: lathe_cam/part_grooves.py::changed_size_final_features @ aa6222ccb181
pub fn changed_size_final_features(
    final_features: &[JsonMap<String, Value>],
    _changed: &[JsonMap<String, Value>],
    changes: &[JsonMap<String, Value>],
) -> Result<(Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>), GrooveError> {
    let mut out: Vec<JsonMap<String, Value>> = Vec::with_capacity(final_features.len());
    let mut spans: IndexMap<String, (f64, f64)> = IndexMap::new();
    for feature in final_features {
        let mut feat = feature.clone();
        let points = pts_zr(&feat);
        for change in changes {
            let nominal = val_f64(change.get("nominal_diameter_mm")).unwrap_or(0.0) / 2.0;
            let made = val_f64(change.get("made_diameter_mm")).unwrap_or(0.0) / 2.0;
            let cid = f_id(change);
            if f_id(&feat) == cid && !points.is_empty() {
                let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                spans.insert(cid.to_string(), (min_z, max_z));
            }
            let cur_pts = pts_zr(&feat);
            if feat.get("side").and_then(Value::as_str) == Some("id")
                && !cur_pts.is_empty()
                && (f_id(&feat) == cid
                    || (feat.get("kind").and_then(Value::as_str) == Some("bore")
                        && cur_pts.iter().any(|p| (p.1 - nominal).abs() < 1e-6)))
            {
                let updated_pts: Vec<(f64, f64)> = cur_pts
                    .into_iter()
                    .map(|(z, r)| (z, if (r - nominal).abs() < 1e-6 { made } else { r }))
                    .collect();
                let min_d = updated_pts
                    .iter()
                    .map(|p| 2.0 * p.1)
                    .fold(f64::INFINITY, f64::min);
                feat.insert(
                    "points_zr".to_string(),
                    Value::Array(
                        updated_pts
                            .into_iter()
                            .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                            .collect(),
                    ),
                );
                if feat.get("kind").and_then(Value::as_str) == Some("bore") {
                    feat.insert("diameter_min_mm".to_string(), Value::from(min_d));
                }
            }
        }
        out.push(feat);
    }
    let mut scoped: Vec<JsonMap<String, Value>> = Vec::new();
    for c in changes {
        if let Some(&(z0, z1)) = spans.get(f_id(c)) {
            let mut sc = c.clone();
            sc.insert("z_from_mm".to_string(), Value::from(z0));
            sc.insert("z_to_mm".to_string(), Value::from(z1));
            scoped.push(sc);
        }
    }
    if scoped.len() != changes.len() {
        return Err(GrooveError::new(
            "The drilled bore size change has no final feature.",
            Some("turning_geometry_unresolved"),
            Vec::new(),
            None,
            None,
        ));
    }
    Ok((out, scoped))
}

// py: lathe_cam/part_grooves.py::socket_hole_radius @ 3b8fa47d8575
pub fn socket_hole_radius(features: &[JsonMap<String, Value>]) -> Option<f64> {
    let all_pts: Vec<(f64, f64)> = features.iter().flat_map(pts_zr).collect();
    if all_pts.is_empty() {
        return None;
    }
    let back = all_pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    for feature in features {
        let Some(spec) = taper_socket(feature) else {
            continue;
        };
        if spec.get("kind").and_then(Value::as_str) != Some("morse_taper") {
            continue;
        }
        let pts = pts_zr(feature);
        let (z_small, r_small) = pts.iter().copied().min_by(|a, b| a.1.total_cmp(&b.1))?;
        let bores: Vec<&JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                if f.get("side").and_then(Value::as_str) != Some("id")
                    || f.get("kind").and_then(Value::as_str) != Some("cylinder")
                {
                    return false;
                }
                let fp = pts_zr(f);
                if fp.len() != 2 || (fp[0].1 - fp[1].1).abs() >= 1e-7 || fp[0].1 > r_small + 1e-7 {
                    return false;
                }
                let fmin = fp[0].0.min(fp[1].0);
                let fmax = fp[0].0.max(fp[1].0);
                (fmin - back).abs() < 1e-6 && (fmax - z_small).abs() < 1e-6
            })
            .collect();
        if bores.len() == 1 {
            return Some(pts_zr(bores[0])[0].1);
        }
    }
    None
}

// py: lathe_cam/part_grooves.py::socket_standard_depth @ 6acb06a43ce7
pub fn socket_standard_depth(
    features: &[JsonMap<String, Value>],
    rows: &[JsonMap<String, Value>],
    hole_radius: Option<f64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let Some(hole_r) = hole_radius else {
        return Ok(Vec::new());
    };
    if features.is_empty() {
        return Ok(Vec::new());
    }
    let hooks = AXIAL_HOLES_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("part_grooves axial_holes hooks not registered".to_string())
    })?;
    let front = features
        .iter()
        .flat_map(pts_zr)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    if !front.is_finite() {
        return Ok(Vec::new());
    }
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    for feature in features {
        let Some(spec) = taper_socket(feature) else {
            continue;
        };
        if spec.get("kind").and_then(Value::as_str) != Some("morse_taper") {
            continue;
        }
        let pts = pts_zr(feature);
        if pts.len() != 2 {
            continue;
        }
        let ((z_large, r_large), (z_small, r_small)) = if pts[0].1 > pts[1].1 {
            (pts[0], pts[1])
        } else {
            (pts[1], pts[0])
        };
        let mut lip: Option<&JsonMap<String, Value>> = None;
        if (z_large - front).abs() > 1e-6 {
            lip = features.iter().find(|f| {
                if f.get("side").and_then(Value::as_str) != Some("id")
                    || f.get("kind").and_then(Value::as_str) != Some("cylinder")
                {
                    return false;
                }
                let fp = pts_zr(f);
                fp.len() == 2
                    && fp.iter().all(|p| (p.1 - r_large).abs() < 1e-4)
                    && (fp[0].0.min(fp[1].0) - z_large).abs() < 1e-6
                    && (fp[0].0.max(fp[1].0) - front).abs() < 1e-6
            });
            if lip.is_none() {
                continue;
            }
        }
        let reamers: Vec<&JsonMap<String, Value>> = rows
            .iter()
            .filter(|r| {
                r.get("tool_kind").and_then(Value::as_str) == Some("morse_taper_reamer")
                    && r.get("morse_number") == spec.get("morse_number")
            })
            .collect();
        if reamers.is_empty() {
            continue;
        }
        let row = reamers
            .into_iter()
            .min_by_key(|r| {
                (
                    r.get("stocked") == Some(&Value::Bool(false)),
                    r.get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string(),
                )
            })
            .unwrap();
        let tip = (hooks.reamer_tip_z)(row, z_large, 2.0 * r_large)?;
        if tip <= z_small + 1e-6 {
            continue;
        }
        let reamer_name = row
            .get("designation")
            .filter(|v| !v.is_null() && v.as_str() != Some(""))
            .or_else(|| row.get("assembly_id"))
            .cloned()
            .unwrap_or(Value::Null);
        let mut change = JsonMap::new();
        change.insert("kind".to_string(), Value::String(SOCKET_KIND.to_string()));
        change.insert(
            "feature_id".to_string(),
            Value::String(f_id(feature).to_string()),
        );
        change.insert(
            "designation".to_string(),
            spec.get("designation").cloned().unwrap_or(Value::Null),
        );
        change.insert("reamer".to_string(), reamer_name);
        change.insert(
            "modelled_depth_mm".to_string(),
            Value::from(py_round(z_large - z_small, 6)),
        );
        change.insert(
            "reamer_reach_mm".to_string(),
            Value::from(py_round(z_large - tip, 6)),
        );
        change.insert(
            "small_diameter_mm".to_string(),
            Value::from(py_round(2.0 * r_small, 6)),
        );
        change.insert(
            "made_small_diameter_mm".to_string(),
            row.get("small_diameter_mm").cloned().unwrap_or(Value::Null),
        );
        change.insert("z_from_mm".to_string(), Value::from(py_round(z_small, 6)));
        change.insert("z_to_mm".to_string(), Value::from(py_round(tip, 6)));
        change.insert("hole_radius_mm".to_string(), Value::from(hole_r));
        if let Some(lip_feat) = lip {
            let slope = (r_large - r_small) / (z_large - z_small);
            change.insert(
                "mouth_feature_id".to_string(),
                Value::String(f_id(lip_feat).to_string()),
            );
            change.insert(
                "mouth_z_from_mm".to_string(),
                Value::from(py_round(z_large, 6)),
            );
            change.insert("mouth_z_to_mm".to_string(), Value::from(py_round(front, 6)));
            change.insert(
                "modelled_mouth_diameter_mm".to_string(),
                Value::from(py_round(2.0 * r_large, 6)),
            );
            change.insert(
                "made_mouth_diameter_mm".to_string(),
                Value::from(py_round(2.0 * (r_large + (front - z_large) * slope), 6)),
            );
        }
        out.push(change);
    }
    Ok(out)
}

// py: lathe_cam/part_grooves.py::unreachable_rings @ 3cadb69c8f6b
pub fn unreachable_rings(
    features: &[JsonMap<String, Value>],
    rows: &[JsonMap<String, Value>],
    material: &Value,
) -> Vec<JsonMap<String, Value>> {
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    for groove in features {
        if groove.get("kind").and_then(Value::as_str) != Some("groove")
            || groove.get("side").and_then(Value::as_str) != Some("od")
        {
            continue;
        }
        let Some(overhang) = groove_overhang(features, groove) else {
            continue;
        };
        let Some((values, _attempts, best)) =
            overhang_access(features, groove, overhang, rows, material)
        else {
            continue;
        };
        let floor = val_f64(groove.get("radius_mm")).unwrap_or(0.0);
        let Some((best_row, best_r)) = best else {
            continue;
        };
        if best_r <= floor + 1e-6 {
            continue;
        }
        let lo = val_f64(values.get("pocket_floor_z_mm")).unwrap_or(0.0);
        let top = lo + val_f64(values.get("pocket_depth_mm")).unwrap_or(0.0);
        let sources: Vec<Value> = features
            .iter()
            .filter(|f| {
                let fp = pts_zr(f);
                let is_wall = f.get("side").and_then(Value::as_str) == Some("radial_wall")
                    && !fp.is_empty()
                    && fp.iter().all(|p| (p.0 - lo).abs() < 1e-6)
                    && fp.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) <= floor + 1e-6
                    && fp.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) > floor + 1e-6;
                let is_neck = f.get("side").and_then(Value::as_str) == Some("od")
                    && f.get("kind").and_then(Value::as_str) != Some("groove")
                    && !fp.is_empty()
                    && fp.iter().all(|p| (p.1 - floor).abs() < 1e-6)
                    && fp.iter().map(|p| p.0).fold(f64::INFINITY, f64::min) <= lo + 1e-6
                    && lo + 1e-6 < fp.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                is_wall || is_neck
            })
            .map(|f| Value::String(f_id(f).to_string()))
            .collect();
        let mut ch = JsonMap::new();
        ch.insert("kind".to_string(), Value::String(RING_KIND.to_string()));
        ch.insert(
            "feature_id".to_string(),
            Value::String(f_id(groove).to_string()),
        );
        ch.insert("source_feature_ids".to_string(), Value::Array(sources));
        ch.insert(
            "reason".to_string(),
            Value::String("no_tool_reaches_under_ring".to_string()),
        );
        ch.insert(
            "from_diameter_mm".to_string(),
            Value::from(py_round(2.0 * floor, 6)),
        );
        ch.insert(
            "to_diameter_mm".to_string(),
            Value::from(py_round(2.0 * best_r, 6)),
        );
        ch.insert("depth_mm".to_string(), Value::from(py_round(top - lo, 6)));
        ch.insert("z_from_mm".to_string(), Value::from(py_round(lo, 6)));
        ch.insert("z_to_mm".to_string(), Value::from(py_round(top, 6)));
        ch.insert(
            "overhang_diameter_mm".to_string(),
            Value::from(py_round(overhang.0, 6)),
        );
        ch.insert(
            "face_tool".to_string(),
            best_row.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        ch.insert(
            "face_tool_holder".to_string(),
            best_row.get("holder_sku").cloned().unwrap_or(Value::Null),
        );
        out.push(ch);
    }
    out
}

// py: lathe_cam/part_grooves.py::name_ring_changes @ 6bc4f0df7f49
pub fn name_ring_changes(result: &mut JsonMap<String, Value>) {
    let rows: Vec<JsonMap<String, Value>> = result
        .get("features")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .cloned()
        .collect();
    for key in ["part_changes", "deviations"] {
        if let Some(Value::Array(items)) = result.get_mut(key) {
            for item_val in items.iter_mut() {
                let Some(item) = item_val.as_object_mut() else {
                    continue;
                };
                if item.get("kind").and_then(Value::as_str) != Some(RING_KIND) {
                    continue;
                }
                let z_to = val_f64(item.get("z_to_mm")).unwrap_or(f64::NAN);
                if let Some(groove) = rows.iter().find(|r| {
                    r.get("kind").and_then(Value::as_str) == Some("groove")
                        && val_f64(r.get("z_from_mm")).is_some_and(|zf| (zf - z_to).abs() < 1e-5)
                }) {
                    item.insert(
                        "feature_id".to_string(),
                        groove.get("feature_id").cloned().unwrap_or(Value::Null),
                    );
                }
                let faces: BTreeSet<i64> = item
                    .get("face_ids")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_i64)
                    .collect();
                let sources: Vec<Value> = rows
                    .iter()
                    .filter(|r| {
                        !matches!(
                            r.get("kind").and_then(Value::as_str),
                            Some("groove" | "face_groove")
                        ) && r
                            .get("face_ids")
                            .and_then(Value::as_array)
                            .is_some_and(|arr| {
                                arr.iter()
                                    .filter_map(Value::as_i64)
                                    .any(|fid| faces.contains(&fid))
                            })
                    })
                    .map(|r| r.get("feature_id").cloned().unwrap_or(Value::Null))
                    .collect();
                if !sources.is_empty() {
                    item.insert("source_feature_ids".to_string(), Value::Array(sources));
                }
            }
        }
    }
}

#[cfg(test)]
mod relief_availability_tests {
    use super::*;
    use serde_json::json;

    fn map_from(v: Value) -> JsonMap<String, Value> {
        v.as_object().unwrap().clone()
    }

    fn standard_od_blade_3mm() -> Vec<JsonMap<String, Value>> {
        vec![map_from(json!({
            "assembly_id": "groove_ext_3mm",
            "role": "groove_external",
            "groove_width_mm": 3.0,
            "max_groove_depth_mm": 10.0,
            "nose_radius_mm": 0.2,
            "materials": ["steel", "stainless", "aluminium"]
        }))]
    }

    #[test]
    fn pt012494_short_od_cylinder_1p3mm_flags_relief_groove_unavailable_with_clear_reason() {
        crate::init_runtime_hooks();
        // PT-012494 scenario: Ø33 mm (R16.5) cylinder only 1.3 mm long meeting a shoulder wall.
        let features = vec![
            map_from(json!({
                "feature_id": "profile:section:0:1",
                "recognition": "recognized",
                "kind": "cylinder",
                "profile_kind": "line",
                "side": "od",
                "points_zr": [[0.0, 16.5], [-1.3, 16.5]]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:2",
                "recognition": "recognized",
                "kind": "face",
                "profile_kind": "line",
                "side": "radial_wall",
                "points_zr": [[-1.3, 16.5], [-1.3, 22.0]]
            })),
        ];
        let mut devs = vec![map_from(json!({
            "feature_id": "profile:section:0:2",
            "kind": "internal_corner_radius",
            "radius_mm": 0.2,
            "allowance_mm": 0.4,
            "source_feature_ids": ["profile:section:0:1", "profile:section:0:2"],
            "corner_z_mm": -1.3,
            "corner_diameter_mm": 33.0
        }))];
        annotate_corner_relief_availability(&mut devs, &features, &standard_od_blade_3mm());
        assert_eq!(devs[0].get("relief_groove_available"), Some(&Value::Bool(false)));
        let reason = devs[0]
            .get("relief_groove_unavailable_reason")
            .and_then(Value::as_str)
            .expect("expected plain-English reason");
        assert_eq!(
            reason,
            "The cylinder at diameter 33 mm is 1.3 mm long; a 3 mm relief groove does not fit."
        );
    }

    #[test]
    fn genuine_long_od_shoulder_flags_relief_groove_available_true() {
        crate::init_runtime_hooks();
        let features = vec![
            map_from(json!({
                "feature_id": "profile:section:0:1",
                "recognition": "recognized",
                "kind": "cylinder",
                "profile_kind": "line",
                "side": "od",
                "points_zr": [[0.0, 16.5], [-15.0, 16.5]]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:2",
                "recognition": "recognized",
                "kind": "face",
                "profile_kind": "line",
                "side": "radial_wall",
                "points_zr": [[-15.0, 16.5], [-15.0, 22.0]]
            })),
        ];
        let mut devs = vec![map_from(json!({
            "feature_id": "profile:section:0:2",
            "kind": "internal_corner_radius",
            "radius_mm": 0.4,
            "allowance_mm": 0.4,
            "source_feature_ids": ["profile:section:0:1", "profile:section:0:2"],
            "corner_z_mm": -15.0,
            "corner_diameter_mm": 33.0
        }))];
        annotate_corner_relief_availability(&mut devs, &features, &standard_od_blade_3mm());
        assert_eq!(devs[0].get("relief_groove_available"), Some(&Value::Bool(true)));
        assert_eq!(
            devs[0].get("relief_groove_unavailable_reason"),
            Some(&Value::Null)
        );
    }

    #[test]
    fn pt012506_r02_id_bore_fillet_flags_relief_groove_unavailable_and_rejects_relief_choice_cleanly() {
        crate::init_runtime_hooks();
        let features = vec![
            map_from(json!({
                "feature_id": "profile:section:0:10",
                "recognition": "recognized",
                "kind": "face",
                "profile_kind": "line",
                "side": "radial_wall",
                "points_zr": [[-10.0, 5.0], [-10.0, 9.8]]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:11",
                "recognition": "recognized",
                "kind": "fillet",
                "profile_kind": "arc",
                "side": "id",
                "center_zr_mm": [-9.8, 9.8],
                "radius_mm": 0.2,
                "sweep_rad": -std::f64::consts::FRAC_PI_2,
                "points_zr": [[-10.0, 9.8], [-9.8, 10.0]]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:12",
                "recognition": "recognized",
                "kind": "cylinder",
                "profile_kind": "line",
                "side": "id",
                "points_zr": [[-9.8, 10.0], [0.0, 10.0]]
            })),
        ];
        let mut devs = vec![map_from(json!({
            "feature_id": "profile:section:0:11",
            "kind": "internal_corner_radius",
            "radius_mm": 0.4,
            "allowance_mm": 0.4,
            "source_feature_ids": ["profile:section:0:10", "profile:section:0:11", "profile:section:0:12"],
            "corner_z_mm": -10.0,
            "corner_diameter_mm": 20.0
        }))];
        let blades = standard_od_blade_3mm();
        annotate_corner_relief_availability(&mut devs, &features, &blades);
        assert_eq!(devs[0].get("relief_groove_available"), Some(&Value::Bool(false)));
        assert_eq!(
            devs[0]
                .get("relief_groove_unavailable_reason")
                .and_then(Value::as_str),
            Some("Relief grooves are not supported on existing small bore fillets.")
        );

        // Explicit relief_groove choice on this bore fillet is NOT treated as an ambiguous stale ID.
        let choices = vec![map_from(json!({
            "feature_id": "profile:section:0:11",
            "choice": "relief_groove"
        }))];
        assert!(
            unmatched_relief_choices(&features, &choices).is_empty(),
            "known ID bore fillet must not be dropped ambiguously as corner_choice_not_applied"
        );
        let err = corner_relief_grooves(&features, &choices, &blades).unwrap_err();
        assert_eq!(err.code, "relief_groove_not_possible");
        assert_eq!(
            err.message,
            "Relief grooves are not supported on existing small bore fillets."
        );
    }
}
