//! Second setup: turn the part around (capability second_setup_v1, step-classifier#136).
//!
//! Ported 1:1 from `lathe_cam/second_setup.py`.

use std::collections::{BTreeSet, HashMap};
use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::{Arc, OnceLock};

use d2cnc_classifier::models::{OpaqueShape, StepGeometry};
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Fuse;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{
    py_ceil, py_format, py_round, py_sorted_by_key, JsonMap, PyFloat, PyFormatValue, ScError,
    ScResult, Value,
};

use crate::cam_resources::ToolContract;
use crate::corner_deviations::_tool_body;
use crate::cutting_data::{
    cutting_power_kw, load_cutting_data, lookup_cutting_data, material_key, specific_cutting_force,
};
use crate::hex_stock::inherited_profile_ids;
use crate::material_regions::{canonical_section, revolve_section, SectionModel};
use crate::production_threads::{_start_run_in, tool_tip_reach_mm};
use crate::section_boolean::{boolean, from_section, polygon, signed_area, Edge};
use crate::section_target::{
    _fallback, _result, attach_section_target, base_section, geometry_3d, SectionTarget,
};
use crate::tailstock::{_boolean, _reload, _revolved};
use crate::thread_spec::parse_thread_spec;
use crate::turning_strategies::cutting_polygon;

pub const CAPABILITY: &str = "second_setup_v1";
pub const SETUP_ID: &str = "second_setup";
pub const SOFT_JAW_KINDS: [&str; 2] = ["soft_s", "soft_l"];
pub const TIME_KEYS: [&str; 2] = ["reclamp_s", "work_zero_s"];
pub const BLANK_KEYS: [&str; 3] = ["height_mm", "length_mm", "material"];
// Engineering values of the grip check (not machine limits). VDI 3106 gives friction 0.1 for smooth
// bored soft jaws on a turned surface and a clamping safety factor of 1.5 or more; the plan uses 2.0
// because the clamp force is static (the jaws lose force with speed).
pub const SOFT_JAW_FRICTION: f64 = 0.1;
pub const GRIP_SAFETY: f64 = 2.0;
// The feed (axial) force of a turning or boring cut with an entering angle near 90 degrees, as a
// share of the cutting force (Sandvik Coromant: Ff about 0.5 Fc, a conservative value).
pub const FEED_FORCE_RATIO: f64 = 0.5;
// The pocket of a stepped jaw uses at most half the jaw height; the other half carries the step.
pub const POCKET_HEIGHT_SHARE: f64 = 0.5;
// The filled zone overlaps the part wall by this much, so that the fuse has no coincident faces.
pub const OVERLAP_MM: f64 = 0.01;
pub const TOL: f64 = 1e-6;
// The radial clearance between a thread in front of the setup-2 grip and the bore of the jaw step (step-classifier#222).
pub const THREAD_CLEARANCE_MM: f64 = 0.5;
// A sphere in bored soft jaws (the ball stud, step-classifier#289): the jaws touch the band from the equator to
// this latitude on the chuck side; the dome in front of it seats in the jaw pocket and takes the axial force.
// An engineering value, not a machine limit.
pub const SPHERE_BAND_DEG: f64 = 30.0;
// The axial clearance between the jaw face and a part surface outside the grip radius behind the grip (the rim
// of a gear blank over its hub recess, step-classifier#211). An engineering value, not a machine limit.
pub const JAW_FACE_CLEARANCE_MM: f64 = 0.5;
// The back-end outside zone (step-classifier#211): the zone kind, the sample spacing along the section and the
// distance of a sample point from the part surface.
pub const OUTSIDE: &str = "outside";
// The grip surface of setup 2 on the flats of a hex bar: soft jaws bored to the across-corners diameter.
pub const HEX_BAR: &str = "hex_bar_corners";
pub const SAMPLE_MM: f64 = 0.5;
pub const AIR_OFFSET_MM: f64 = 1e-3;
// The bore under a Morse socket (step-classifier#284): the setup-2 bar runs this far past the reamer tip face into
// the socket (more than an insert nose radius), and the setup-1 drill is this much under the bore radius, so that the
// planned face there is wider than a nose radius. Engineering values.
pub const SOCKET_BAR_OVERRUN_MM: f64 = 1.0;
pub const SOCKET_PLANNING_FACE_MM: f64 = 1.0;
// Minimum bore diameter for standard 3-jaw internal soft-jaw gripping (ID chucking).
pub const MIN_ID_SOFT_JAW_DIAMETER_MM: f64 = 20.0;
// Conservative spindle/chuck through-bore clearance when machine envelope omits bar_capacity_mm.
pub const DEFAULT_THROUGH_BORE_MM: f64 = 45.0;
// Radial clearance between a protruding stem and the chuck/spindle through-bore.
pub const THROUGH_BORE_CLEARANCE_MM: f64 = 2.0;
// Maximum radial step a recessed soft jaw pocket can clear within hydraulic chuck jaw stroke.
pub const MAX_JAW_STROKE_STEP_RADIAL_MM: f64 = 3.5;
// Axial clearance kept between the Setup-2 soft jaw face and a back-facing shoulder machined in Setup 2
// (clears standard 25x25 mm OD roughing/finishing holder head overhang + jaw clearance).
pub const BACK_SHOULDER_JAW_CLEARANCE_MM: f64 = 8.0;
pub const MIN_BACK_SHOULDER_JAW_CLEARANCE_MM: f64 = 3.5;

/// Hook wired by `uploaded_turning` (`_quantity`).
pub type UploadedTurningQuantityFn = fn(&JsonMap<String, Value>, &str) -> Option<Value>;

static UPLOADED_TURNING_QUANTITY: OnceLock<UploadedTurningQuantityFn> = OnceLock::new();

pub fn register_uploaded_turning_quantity(func: UploadedTurningQuantityFn) {
    let _ = UPLOADED_TURNING_QUANTITY.set(func);
}

fn call_uploaded_turning_quantity(tool: &JsonMap<String, Value>, name: &str) -> Option<Value> {
    if let Some(f) = UPLOADED_TURNING_QUANTITY.get() {
        return f(tool, name);
    }
    const VALID: [&str; 3] = ["assumed", "measured", "verified"];
    let mut field = tool
        .get("fields")
        .and_then(Value::as_object)
        .and_then(|m| m.get(name))
        .and_then(Value::as_object);
    let ok = |m: Option<&JsonMap<String, Value>>| -> bool {
        let Some(obj) = m else {
            return false;
        };
        let s1 = obj.get("state").and_then(Value::as_str);
        let s2 = obj.get("evidence_status").and_then(Value::as_str);
        s1.is_some_and(|s| VALID.contains(&s)) || s2.is_some_and(|s| VALID.contains(&s))
    };
    if !ok(field) {
        field = tool
            .get("limits")
            .and_then(Value::as_object)
            .and_then(|m| m.get(name))
            .and_then(Value::as_object);
    }
    if !ok(field) {
        return None;
    }
    field.and_then(|m| m.get("value")).cloned()
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_f64(v: Option<&Value>, key: &str) -> ScResult<f64> {
    opt_f64(v).ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn opt_str(v: Option<&Value>) -> Option<&str> {
    v.and_then(Value::as_str)
}

fn parse_points_zr(v: Option<&Value>) -> Vec<(f64, f64)> {
    v.and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let arr = p.as_array()?;
            Some((opt_f64(arr.first())?, opt_f64(arr.get(1))?))
        })
        .collect()
}

fn points_to_val(points: &[(f64, f64)]) -> Value {
    Value::Array(
        points
            .iter()
            .map(|&(z, r)| serde_json::json!([z, r]))
            .collect(),
    )
}

fn pair_f64(v: Option<&Value>) -> Option<(f64, f64)> {
    let arr = v?.as_array()?;
    Some((opt_f64(arr.first())?, opt_f64(arr.get(1))?))
}

fn sort_pair(a: f64, b: f64) -> (f64, f64) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

fn ordered_unique_strings<I: IntoIterator<Item = String>>(iter: I) -> Vec<String> {
    let mut seen = BTreeSet::new();
    let mut out = Vec::new();
    for item in iter {
        if seen.insert(item.clone()) {
            out.push(item);
        }
    }
    out
}

fn val_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|f| f != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn fmt_3f(v: f64) -> String {
    py_format(".3f", PyFormatValue::Float(v)).unwrap_or_else(|_| format!("{v:.3}"))
}

// py: lathe_cam/second_setup.py::_outline @ 4716a58a4d15
pub fn _outline(bore: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    let mut points = parse_points_zr(bore.get("points_zr"));
    if points.len() < 2 {
        return Vec::new();
    }
    if points[0].0 >= points[points.len() - 1].0 {
        points
    } else {
        points.reverse();
        points
    }
}

// py: lathe_cam/second_setup.py::back_zone @ 20d198813edc
pub fn back_zone(
    bore: &JsonMap<String, Value>,
    grooves: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let openings: Vec<i64> = bore
        .get("openings")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_i64)
        .collect();
    let outline = _outline(bore);
    if outline.is_empty() {
        return None;
    }
    let fid = bore.get("feature_id").cloned().unwrap_or(Value::Null);
    if openings == [-1] {
        if outline.windows(2).any(|w| w[1].1 < w[0].1 - TOL) {
            return None;
        }
        let mut out = JsonMap::new();
        out.insert("kind".to_string(), Value::String("blind_back".to_string()));
        out.insert("outline".to_string(), points_to_val(&outline));
        out.insert("index".to_string(), serde_json::json!(0));
        out.insert("throat_mm".to_string(), serde_json::json!(0.0));
        out.insert(
            "z_mm".to_string(),
            serde_json::json!([outline[outline.len() - 1].0, outline[0].0]),
        );
        out.insert("feature_id".to_string(), fid);
        if let Some(segs) = bore.get("segments") {
            out.insert("segments".to_string(), segs.clone());
        }
        return Some(out);
    }
    let mut sorted_openings = openings;
    sorted_openings.sort_unstable();
    if sorted_openings != [-1, 1] {
        return None;
    }
    let throat = outline.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let index = outline
        .iter()
        .enumerate()
        .filter(|(_, p)| p.1 <= throat + TOL)
        .map(|(i, _)| i)
        .max()?;
    if index == outline.len() - 1 {
        return None;
    }
    let zone = &outline[index..];
    if zone.windows(2).any(|w| w[1].1 < w[0].1 - TOL) && !_grooved_recesses(zone, grooves) {
        return None;
    }
    if outline[outline.len() - 1].0 >= outline[index].0 - TOL {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String("through".to_string()));
    out.insert("outline".to_string(), points_to_val(&outline));
    out.insert("index".to_string(), serde_json::json!(index));
    out.insert("throat_mm".to_string(), serde_json::json!(throat));
    out.insert(
        "z_mm".to_string(),
        serde_json::json!([outline[outline.len() - 1].0, outline[index].0]),
    );
    out.insert("feature_id".to_string(), fid);
    if let Some(segs) = bore.get("segments") {
        out.insert("segments".to_string(), segs.clone());
    }
    Some(out)
}

// py: lathe_cam/second_setup.py::_grooved_recesses @ 7a3054080aaa
pub fn _grooved_recesses(zone: &[(f64, f64)], grooves: &[JsonMap<String, Value>]) -> bool {
    let spans: Vec<(f64, f64)> = grooves
        .iter()
        .filter(|g| {
            opt_str(g.get("kind")) == Some("groove") && opt_str(g.get("side")) == Some("id")
        })
        .filter_map(|g| {
            let z0 = opt_f64(g.get("z0_mm"))?;
            let z1 = opt_f64(g.get("z1_mm"))?;
            Some(sort_pair(z0, z1))
        })
        .collect();
    let mut access = f64::INFINITY;
    for &(z, r) in zone.iter().rev() {
        if r > access + TOL && !spans.iter().any(|&(lo, hi)| lo - TOL <= z && z <= hi + TOL) {
            return false;
        }
        access = access.min(r);
    }
    true
}

// py: lathe_cam/second_setup.py::back_zones @ 62c680bf7e5f
pub fn back_zones(features: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    let grooves: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            opt_str(f.get("kind")) == Some("groove") && opt_str(f.get("side")) == Some("id")
        })
        .cloned()
        .collect();
    let mut zones = Vec::new();
    for bore in features {
        if matches!(opt_str(bore.get("kind")), Some("bore" | "centre_hole")) {
            if let Some(zone) = back_zone(bore, &grooves) {
                zones.push(zone);
            }
        }
    }
    zones
}

// --- back-end outside zone (step-classifier#211) ---------------------------------------------

// py: lathe_cam/second_setup.py::_profile_pieces @ 71aa1c53640a
pub fn _profile_pieces(
    features: &[JsonMap<String, Value>],
) -> Vec<(String, (f64, f64), (f64, f64))> {
    let mut out = Vec::new();
    for f in features {
        if opt_str(f.get("capability")) == Some("turning_profile") {
            let fid = opt_str(f.get("feature_id")).unwrap_or("").to_string();
            let pts = parse_points_zr(f.get("points_zr"));
            for (a, b) in _segments(&pts) {
                out.push((fid.clone(), a, b));
            }
        }
    }
    out
}

// py: lathe_cam/second_setup.py::_blocked @ 1974b10f208a
pub fn _blocked(
    z: f64,
    r: f64,
    direction: &str,
    pieces: &[(String, (f64, f64), (f64, f64))],
) -> bool {
    for (_, a, b) in pieces {
        if direction == "+z" || direction == "-z" {
            let (lo, hi) = sort_pair(a.1, b.1);
            if !(lo < r && r < hi) {
                continue;
            }
            let at = a.0 + (r - a.1) * (b.0 - a.0) / (b.1 - a.1);
            if if direction == "+z" { at > z } else { at < z } {
                return true;
            }
        } else {
            let (lo, hi) = sort_pair(a.0, b.0);
            if !(lo < z && z < hi) {
                continue;
            }
            let at = a.1 + (z - a.0) * (b.1 - a.1) / (b.0 - a.0);
            if if direction == "+r" { at > r } else { at < r } {
                return true;
            }
        }
    }
    false
}

// py: lathe_cam/second_setup.py::_in_material @ 93b90c56d951
pub fn _in_material(z: f64, r: f64, pieces: &[(String, (f64, f64), (f64, f64))]) -> bool {
    let mut count = 0_usize;
    for (_, a, b) in pieces {
        let (lo, hi) = sort_pair(a.0, b.0);
        if lo < z && z < hi && a.1 + (z - a.0) * (b.1 - a.1) / (b.0 - a.0) > r {
            count += 1;
        }
    }
    count % 2 == 1
}

// py: lathe_cam/second_setup.py::_air_samples @ 4529591bea42
pub fn _air_samples(
    pieces: &[(String, (f64, f64), (f64, f64))],
) -> Vec<(String, f64, f64, f64, f64)> {
    let mut out = Vec::new();
    for (fid, a, b) in pieces {
        let dz = b.0 - a.0;
        let dr = b.1 - a.1;
        let length = sc_py::py_hypot(dz, dr);
        if length < 1e-4 {
            continue;
        }
        let count = py_ceil(length / SAMPLE_MM).unwrap_or(3).max(3) as usize;
        for i in 0..count {
            let t = (i as f64 + 0.5) / count as f64;
            let z = a.0 + t * dz;
            let r = a.1 + t * dr;
            for sign in [1.0_f64, -1.0_f64] {
                let qz = z - sign * dr / length * AIR_OFFSET_MM;
                let qr = r + sign * dz / length * AIR_OFFSET_MM;
                if qr > 0.0 && !_in_material(qz, qr, pieces) {
                    out.push((fid.clone(), z, r, qz, qr));
                    break;
                }
            }
        }
    }
    out
}

// py: lathe_cam/second_setup.py::_clipped_radii @ 1fe48cf56645
pub fn _clipped_radii(pieces: &[(String, (f64, f64), (f64, f64))], lo: f64, hi: f64) -> Vec<f64> {
    let mut radii = Vec::new();
    for (_, a, b) in pieces {
        let (z0, z1) = sort_pair(a.0, b.0);
        if z1 < lo - TOL || z0 > hi + TOL {
            continue;
        }
        for z in [z0.max(lo), z1.min(hi)] {
            if (b.0 - a.0).abs() < TOL {
                radii.push(a.1);
            } else {
                radii.push(a.1 + (z - a.0) * (b.1 - a.1) / (b.0 - a.0));
            }
        }
        if (b.0 - a.0).abs() < TOL {
            radii.push(b.1);
        }
    }
    radii
}

// py: lathe_cam/second_setup.py::outside_zone @ cfd4defe4be4
pub fn outside_zone(features: &[JsonMap<String, Value>]) -> Option<JsonMap<String, Value>> {
    let pieces = _profile_pieces(features);
    if pieces.is_empty() {
        return None;
    }
    let mut zs = Vec::with_capacity(pieces.len() * 2);
    for (_, a, b) in &pieces {
        zs.push(a.0);
        zs.push(b.0);
    }
    let back = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let front = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let blind: Vec<(String, f64, f64, f64, f64)> = _air_samples(&pieces)
        .into_iter()
        .filter(|(_, _, _, qz, qr)| {
            _blocked(*qz, *qr, "-r", &pieces)
                && _blocked(*qz, *qr, "+z", &pieces)
                && _blocked(*qz, *qr, "+r", &pieces)
        })
        .collect();
    if blind.is_empty() {
        return None;
    }
    let groove_spans: Vec<(f64, f64)> = features
        .iter()
        .filter(|f| opt_str(f.get("kind")) == Some("groove"))
        .filter_map(|g| {
            let z0 = opt_f64(g.get("z0_mm"))?;
            let z1 = opt_f64(g.get("z1_mm"))?;
            Some(sort_pair(z0, z1))
        })
        .collect();
    if blind.iter().any(|(_, z, _, qz, qr)| {
        _blocked(*qz, *qr, "-z", &pieces)
            && _blocked(*qz, *qr, "+r", &pieces)
            && !groove_spans
                .iter()
                .any(|&(lo, hi)| lo - TOL <= *z && *z <= hi + TOL)
    }) {
        return None;
    }
    let reach = blind
        .iter()
        .map(|(_, z, _, _, _)| *z)
        .fold(f64::NEG_INFINITY, f64::max);
    let z_front = zs
        .iter()
        .copied()
        .filter(|&z| z >= reach - TOL)
        .fold(f64::INFINITY, f64::min);
    if !z_front.is_finite() || z_front >= front - TOL {
        return None;
    }
    let mut bores = Vec::new();
    for f in features {
        if matches!(opt_str(f.get("kind")), Some("bore" | "centre_hole")) {
            let fid = opt_str(f.get("feature_id")).unwrap_or("").to_string();
            let pts = parse_points_zr(f.get("points_zr"));
            for (a, b) in _segments(&pts) {
                bores.push((fid.clone(), a, b));
            }
        }
    }
    let inner = _clipped_radii(&bores, back, z_front)
        .into_iter()
        .fold(None, |acc: Option<f64>, r| {
            Some(acc.map_or(r, |m| m.max(r)))
        })
        .unwrap_or(0.0);
    let ids = ordered_unique_strings(blind.into_iter().map(|(fid, _, _, _, _)| fid));
    let id_set: BTreeSet<&str> = ids.iter().map(String::as_str).collect();
    let surfaces: Vec<Value> = features
        .iter()
        .filter(|f| opt_str(f.get("feature_id")).is_some_and(|id| id_set.contains(id)))
        .map(|f| points_to_val(&parse_points_zr(f.get("points_zr"))))
        .collect();
    let fill_radius = _clipped_radii(&pieces, back, z_front)
        .into_iter()
        .fold(f64::NEG_INFINITY, f64::max);
    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String(OUTSIDE.to_string()));
    out.insert("z_mm".to_string(), serde_json::json!([back, z_front]));
    out.insert("fill_radius_mm".to_string(), serde_json::json!(fill_radius));
    out.insert("inner_radius_mm".to_string(), serde_json::json!(inner));
    out.insert("feature_id".to_string(), Value::String(ids[0].clone()));
    out.insert(
        "feature_ids".to_string(),
        Value::Array(ids.into_iter().map(Value::String).collect()),
    );
    out.insert("surfaces_zr".to_string(), Value::Array(surfaces));
    Some(out)
}

// py: lathe_cam/second_setup.py::outside_zones @ 15bb74d1c9ef
pub fn outside_zones(
    features: &[JsonMap<String, Value>],
    qualified: &[JsonMap<String, Value>],
    request: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let mut zone = outside_zone(features);
    if zone.is_none() {
        zone = collar_thread_zone(features, qualified);
        if zone.is_some() && !second_setup_possible(request, features) {
            zone = None;
        }
    }
    if zone.is_none() {
        zone = back_stepped_od_zone(features);
        if zone.is_some() && !second_setup_possible(request, features) {
            zone = None;
        }
    }
    match zone {
        None => Vec::new(),
        Some(z) => vec![z],
    }
}

/// Detect a back-end stepped or tapered OD zone behind a larger front shoulder (e.g. a Ø60/Ø31 pad
/// at the front with an MT2 taper or stepped shank extending to the back face). Standard right-hand
/// OD turning cannot plunge behind a steep back-facing shoulder, so Setup 1 leaves the back zone
/// cylindrical at the shoulder OD and Setup 2 flips onto the front cylinder to turn the back end.
pub fn back_stepped_od_zone(features: &[JsonMap<String, Value>]) -> Option<JsonMap<String, Value>> {
    let pieces = _profile_pieces(features);
    if pieces.is_empty() {
        return None;
    }
    let mut back = f64::INFINITY;
    let mut front = f64::NEG_INFINITY;
    for (_, a, b) in &pieces {
        back = back.min(a.0).min(b.0);
        front = front.max(a.0).max(b.0);
    }
    if front - back < 6.0 {
        return None;
    }

    // Collect OD and radial_wall segments to identify back-facing shoulder drops.
    let mut od_segs: Vec<(String, (f64, f64), (f64, f64))> = Vec::new();
    let mut candidate_zs: Vec<f64> = Vec::new();
    for f in features {
        let side = opt_str(f.get("side"));
        if !matches!(side, Some("od" | "radial_wall")) {
            continue;
        }
        let fid = opt_str(f.get("feature_id")).unwrap_or("").to_string();
        let pts = parse_points_zr(f.get("points_zr"));
        for (a, b) in _segments(&pts) {
            od_segs.push((fid.clone(), a, b));
            for z in [a.0, b.0] {
                if z >= back + 2.5 - TOL && z <= front - 2.0 + TOL {
                    candidate_zs.push(z);
                }
            }
        }
    }
    if candidate_zs.is_empty() {
        return None;
    }
    // Deduplicate and sort descending (prefer the front-most back-facing shoulder so the entire
    // rear reduced-OD section is cleanly turned in Setup 2).
    candidate_zs.sort_by(|a, b| b.total_cmp(a));
    candidate_zs.dedup_by(|a, b| (*a - *b).abs() <= 1e-4);

    // Require a front cylindrical OD grip surface ahead of z_split.
    let has_front_cyl = |z_split: f64| -> bool {
        features.iter().any(|f| {
            if opt_str(f.get("side")) != Some("od") || opt_str(f.get("kind")) != Some("cylinder") {
                return false;
            }
            let pts = parse_points_zr(f.get("points_zr"));
            if pts.len() < 2 {
                return false;
            }
            let z0 = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let z1 = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            z0 >= z_split - 1e-4 && (z1 - z0) >= 3.0
        })
    };

    for z_split in candidate_zs {
        if !has_front_cyl(z_split) {
            continue;
        }
        // Check max OD radius strictly ahead of z_split vs strictly behind z_split.
        let mut r_ahead = 0.0_f64;
        let mut r_behind_max = 0.0_f64;
        let mut r_behind_min = f64::INFINITY;
        let mut has_behind_od = false;
        for (_, a, b) in &od_segs {
            let (zlo, zhi) = sort_pair(a.0, b.0);
            if zhi > z_split + TOL {
                r_ahead = r_ahead.max(a.1).max(b.1);
            }
            if zlo < z_split - TOL {
                // Clip segment to [back, z_split] and sample radius strictly behind z_split.
                let r_at_lo = if a.0 <= b.0 { a.1 } else { b.1 };
                let r_at_hi = if (b.0 - a.0).abs() < TOL {
                    a.1.max(b.1)
                } else if zhi > z_split {
                    let t = (z_split - a.0) / (b.0 - a.0);
                    a.1 + t * (b.1 - a.1)
                } else if a.0 <= b.0 {
                    b.1
                } else {
                    a.1
                };
                // Only count non-vertical segments or segments not sitting on the z_split wall itself.
                if (b.0 - a.0).abs() > TOL || zhi < z_split - TOL {
                    has_behind_od = true;
                    r_behind_max = r_behind_max.max(r_at_lo).max(r_at_hi);
                    r_behind_min = r_behind_min.min(r_at_lo).min(r_at_hi);
                }
            }
        }
        if !has_behind_od || !r_behind_min.is_finite() {
            continue;
        }
        // Require a genuine back-facing step or taper drop (>= 1.5 mm radial drop) whose entire
        // rear profile stays below the front shoulder OD all the way to `back`.
        let has_step_drop = r_behind_max < r_ahead - 1.5;
        let has_taper_drop = r_behind_max <= r_ahead + TOL && r_behind_min < r_ahead - 1.5;
        if !(has_step_drop || has_taper_drop) {
            continue;
        }
        // Confirm there is a real back-facing radial shoulder or steep decreasing profile at z_split
        // (and not merely a groove that rises back up before `back`).
        let mut r_at_back = 0.0_f64;
        for (_, a, b) in &od_segs {
            if a.0 <= back + 1e-3 {
                r_at_back = r_at_back.max(a.1);
            }
            if b.0 <= back + 1e-3 {
                r_at_back = r_at_back.max(b.1);
            }
        }
        if r_at_back > r_ahead - 1.5 {
            continue;
        }

        let mut bores = Vec::new();
        for f in features {
            if matches!(opt_str(f.get("kind")), Some("bore" | "centre_hole")) {
                let fid = opt_str(f.get("feature_id")).unwrap_or("").to_string();
                let pts = parse_points_zr(f.get("points_zr"));
                for (a, b) in _segments(&pts) {
                    bores.push((fid.clone(), a, b));
                }
            }
        }
        let inner = _clipped_radii(&bores, back, z_split)
            .into_iter()
            .fold(None, |acc: Option<f64>, r| {
                Some(acc.map_or(r, |m| m.max(r)))
            })
            .unwrap_or(0.0);

        let ids = ordered_unique_strings(od_segs.iter().filter_map(|(fid, a, b)| {
            let (zlo, zhi) = sort_pair(a.0, b.0);
            let on_split_wall = (b.0 - a.0).abs() < TOL
                && (a.0 - z_split).abs() < 1e-4
                && a.1.max(b.1) > inner + TOL;
            if zlo < z_split - TOL || on_split_wall {
                Some(fid.clone())
            } else {
                None
            }
        }));
        if ids.is_empty() {
            continue;
        }
        let id_set: BTreeSet<&str> = ids.iter().map(String::as_str).collect();
        let surfaces: Vec<Value> = features
            .iter()
            .filter(|f| opt_str(f.get("feature_id")).is_some_and(|id| id_set.contains(id)))
            .map(|f| points_to_val(&parse_points_zr(f.get("points_zr"))))
            .collect();

        let mut out = JsonMap::new();
        out.insert("kind".to_string(), Value::String(OUTSIDE.to_string()));
        out.insert("z_mm".to_string(), serde_json::json!([back, z_split]));
        out.insert("fill_radius_mm".to_string(), serde_json::json!(r_ahead));
        out.insert("inner_radius_mm".to_string(), serde_json::json!(inner));
        out.insert("feature_id".to_string(), Value::String(ids[0].clone()));
        out.insert(
            "feature_ids".to_string(),
            Value::Array(ids.into_iter().map(Value::String).collect()),
        );
        out.insert("surfaces_zr".to_string(), Value::Array(surfaces));
        out.insert("include_edge_wall".to_string(), Value::Bool(true));
        return Some(out);
    }
    None
}

// py: lathe_cam/second_setup.py::second_setup_possible @ c33712b76765
pub fn second_setup_possible(
    request: Option<&JsonMap<String, Value>>,
    features: &[JsonMap<String, Value>],
) -> bool {
    let Some(req) = request else {
        return false;
    };
    let limits = match settings(req) {
        Ok(l) => l,
        Err(_) => return false,
    };
    let threads: Vec<JsonMap<String, Value>> = req
        .get("threads")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_object().cloned())
        .collect();
    let grip = match holding(&limits, features, &threads, None, None, None) {
        Ok((g, _, _, _)) => g,
        Err(_) => return false,
    };
    grip.is_some() && missing_times(&limits).is_empty()
}

// py: lathe_cam/second_setup.py::collar_thread_zone @ d4f44fb5b306
pub fn collar_thread_zone(
    features: &[JsonMap<String, Value>],
    qualified: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let pieces = _profile_pieces(features);
    if pieces.is_empty() || qualified.is_empty() {
        return None;
    }
    let mut back = f64::INFINITY;
    let mut front = f64::NEG_INFINITY;
    for (_, a, b) in &pieces {
        back = back.min(a.0).min(b.0);
        front = front.max(a.0).max(b.0);
    }
    for q in qualified {
        if opt_str(q.get("side")) != Some("od") || opt_str(q.get("hand")) == Some("left") {
            continue;
        }
        let designation = match q
            .get("spec")
            .and_then(Value::as_object)
            .and_then(|s| s.get("designation"))
            .and_then(Value::as_str)
        {
            Some(d) => d,
            None => continue,
        };
        let spec = match parse_thread_spec(designation, Some("od"), None) {
            Ok(s) => s,
            Err(_) => continue,
        };
        if spec.form == "worm" {
            continue;
        }
        let (z_to, z_from) = match (opt_f64(q.get("z_to_mm")), opt_f64(q.get("z_from_mm"))) {
            (Some(a), Some(b)) => (a, b),
            _ => continue,
        };
        let (lo, hi) = sort_pair(z_to, z_from);
        if lo > back + TOL {
            continue;
        }
        if hi > front - TOL {
            continue;
        }
        let minor = spec.external_minor_mm / 2.0;
        let major_r = spec.major_mm / 2.0;
        let shoulder = features.iter().any(|f| {
            if opt_str(f.get("side")) != Some("radial_wall") {
                return false;
            }
            let pts = parse_points_zr(f.get("points_zr"));
            if pts.len() < 2 {
                return false;
            }
            if !pts.iter().all(|p| (p.0 - hi).abs() < SAMPLE_MM) {
                return false;
            }
            let max_r = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let min_r = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            max_r > major_r + TOL && min_r < major_r + TOL && max_r > minor
        });
        if !shoulder {
            continue;
        }
        let need = 3.0 * spec.pitch_mm + tool_tip_reach_mm(&spec);
        if _start_run_in(features, "od", hi, &spec) >= need - 1e-7 {
            continue;
        }
        let radii = _clipped_radii(&pieces, back, hi - SAMPLE_MM);
        if radii.is_empty() {
            continue;
        }
        let mut bores = Vec::new();
        for f in features {
            if matches!(opt_str(f.get("kind")), Some("bore" | "centre_hole")) {
                let fid = opt_str(f.get("feature_id")).unwrap_or("").to_string();
                let pts = parse_points_zr(f.get("points_zr"));
                for (a, b) in _segments(&pts) {
                    bores.push((fid.clone(), a, b));
                }
            }
        }
        let inner = _clipped_radii(&bores, back, hi)
            .into_iter()
            .fold(None, |acc: Option<f64>, r| {
                Some(acc.map_or(r, |m| m.max(r)))
            })
            .unwrap_or(0.0);
        let ids = ordered_unique_strings(pieces.iter().filter_map(|(fid, a, b)| {
            if a.0.min(b.0) < hi - TOL && a.0.max(b.0) > lo + TOL {
                Some(fid.clone())
            } else {
                None
            }
        }));
        if ids.is_empty() {
            continue;
        }
        let fill_radius = radii.into_iter().fold(f64::NEG_INFINITY, f64::max);
        let mut out = JsonMap::new();
        out.insert("kind".to_string(), Value::String(OUTSIDE.to_string()));
        out.insert("z_mm".to_string(), serde_json::json!([back, hi]));
        out.insert("fill_radius_mm".to_string(), serde_json::json!(fill_radius));
        out.insert("inner_radius_mm".to_string(), serde_json::json!(inner));
        out.insert("feature_id".to_string(), Value::String(ids[0].clone()));
        out.insert(
            "feature_ids".to_string(),
            Value::Array(ids.into_iter().map(Value::String).collect()),
        );
        out.insert("surfaces_zr".to_string(), Value::Array(Vec::new()));
        out.insert(
            "thread_feature_id".to_string(),
            q.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        return Some(out);
    }
    None
}

// py: lathe_cam/second_setup.py::outside_planned_ids @ c3d0ab755ce4
pub fn outside_planned_ids(
    features: &[JsonMap<String, Value>],
    zone: &JsonMap<String, Value>,
    length: f64,
) -> ScResult<BTreeSet<String>> {
    let (_, z_hi) = pair_f64(zone.get("z_mm")).ok_or_else(|| ScError::KeyError("z_mm".into()))?;
    let edge = -z_hi - length;
    let blind: Vec<Vec<(f64, f64)>> = zone
        .get("surfaces_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .map(|s| flip_points(&parse_points_zr(Some(s)), length))
        .collect();
    let bores: Vec<Vec<(f64, f64)>> = features
        .iter()
        .filter(|f| matches!(opt_str(f.get("kind")), Some("bore" | "centre_hole")))
        .map(|f| parse_points_zr(f.get("points_zr")))
        .filter(|pts| !pts.is_empty())
        .collect();
    let radius = val_f64(zone.get("fill_radius_mm"), "fill_radius_mm")?;
    let has_thread_id = val_truthy(zone.get("thread_feature_id"));
    let include_edge_wall = has_thread_id || val_truthy(zone.get("include_edge_wall"));
    let mut ids = BTreeSet::new();
    for feature in features {
        let points = parse_points_zr(feature.get("points_zr"));
        if matches!(opt_str(feature.get("kind")), Some("bore" | "centre_hole")) {
            continue;
        }
        let fid = opt_str(feature.get("feature_id"))
            .ok_or_else(|| ScError::KeyError("feature_id".into()))?
            .to_string();
        if points.is_empty() {
            if let (Some(z0), Some(z1)) =
                (opt_f64(feature.get("z0_mm")), opt_f64(feature.get("z1_mm")))
            {
                if z0.min(z1) >= edge - TOL {
                    ids.insert(fid);
                }
            }
            continue;
        }
        let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let mut inside = max_z > edge + TOL || blind.iter().any(|s| shares_surface(&points, s));
        if include_edge_wall
            && opt_str(feature.get("side")) == Some("radial_wall")
            && points.len() >= 2
            && points.iter().all(|p| (p.0 - edge).abs() < TOL)
            && points.last().unwrap().1 > points[0].1 + TOL
        {
            inside = true;
        }
        if !inside || bores.iter().any(|b| shares_surface(&points, b)) {
            continue;
        }
        if opt_str(feature.get("kind")) == Some("cylinder")
            && points.iter().all(|p| (p.1 - radius).abs() < TOL)
            && !has_thread_id
        {
            continue;
        }
        ids.insert(fid);
    }
    Ok(ids)
}

struct BoreArcSegment {
    p0: (f64, f64),
    p_mid: (f64, f64),
    p1: (f64, f64),
    center: (f64, f64),
    radius: f64,
    sweep: f64,
}

fn parse_zone_arc_segments(zone: &JsonMap<String, Value>) -> Vec<BoreArcSegment> {
    let Some(arr) = zone.get("segments").and_then(Value::as_array) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for item in arr {
        let Some(obj) = item.as_object() else {
            continue;
        };
        if opt_str(obj.get("kind")) != Some("arc") {
            continue;
        }
        let pts = parse_points_zr(obj.get("points_zr"));
        let Some(center) = pair_f64(obj.get("center_zr_mm")) else {
            continue;
        };
        let Some(radius) = opt_f64(obj.get("radius_mm")).filter(|&r| r > 1e-6) else {
            continue;
        };
        let Some(sweep) = opt_f64(obj.get("sweep_rad")).filter(|s| s.abs() > 1e-6) else {
            continue;
        };
        if pts.len() == 3 {
            out.push(BoreArcSegment {
                p0: pts[0],
                p_mid: pts[1],
                p1: pts[2],
                center,
                radius,
                sweep,
            });
        }
    }
    out
}

fn pt_near(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).abs() <= 1e-5 && (a.1 - b.1).abs() <= 1e-5
}

/// Sample a bore outline slice into solid-side fill points, offsetting any curved arc segments
/// along their true solid-side circular normal with fine angular sampling (`sagitta <= 0.25 *
/// OVERLAP_MM`) so the fused fill solid never crosses the arc and traps sliver voids (d2o#2352).
fn offset_bore_outline_points(
    sub: &[(f64, f64)],
    arcs: &[BoreArcSegment],
    throat_opt: Option<f64>,
    z_bounds: (f64, f64),
) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    let push_pt = |out: &mut Vec<(f64, f64)>, pt: (f64, f64)| {
        let clamped = (
            pt.0.clamp(z_bounds.0, z_bounds.1),
            match throat_opt {
                Some(th) => pt.1.max(th),
                None => pt.1,
            },
        );
        if out.last().is_none_or(|&last| {
            (last.0 - clamped.0).abs() > 1e-9 || (last.1 - clamped.1).abs() > 1e-9
        }) {
            out.push(clamped);
        }
    };
    let mut i = 0_usize;
    while i < sub.len() {
        let matched = if i + 2 < sub.len() {
            arcs.iter().find_map(|arc| {
                let fwd = pt_near(sub[i], arc.p0)
                    && pt_near(sub[i + 1], arc.p_mid)
                    && pt_near(sub[i + 2], arc.p1);
                let rev = pt_near(sub[i], arc.p1)
                    && pt_near(sub[i + 1], arc.p_mid)
                    && pt_near(sub[i + 2], arc.p0);
                if fwd {
                    Some((arc, false))
                } else if rev {
                    Some((arc, true))
                } else {
                    None
                }
            })
        } else {
            None
        };
        if let Some((arc, reversed)) = matched {
            // Concave arc (`sweep < 0`) has solid material outside the circle (`R + OVERLAP_MM`);
            // convex arc (`sweep > 0`) has solid material inside the circle (`R - OVERLAP_MM`).
            let r_off = if arc.sweep < 0.0 {
                arc.radius + OVERLAP_MM
            } else {
                (arc.radius - OVERLAP_MM).max(1e-4)
            };
            let start_pt = if reversed { arc.p1 } else { arc.p0 };
            let ang0 = (start_pt.1 - arc.center.1).atan2(start_pt.0 - arc.center.0);
            let sweep_dir = if reversed { -arc.sweep } else { arc.sweep };
            let target_sagitta = 0.25 * OVERLAP_MM;
            let cos_arg = (1.0 - target_sagitta / r_off).clamp(-1.0, 1.0);
            let max_step = (2.0 * cos_arg.acos()).max(1e-3);
            let steps = ((sweep_dir.abs() / max_step).ceil() as usize).clamp(4, 64);
            for k in 0..=steps {
                let theta = ang0 + sweep_dir * (k as f64) / (steps as f64);
                push_pt(
                    &mut out,
                    (
                        arc.center.0 + r_off * theta.cos(),
                        arc.center.1 + r_off * theta.sin(),
                    ),
                );
            }
            i += 3;
            continue;
        }
        let (z, r) = sub[i];
        let r_out = match throat_opt {
            Some(th) if r <= th + TOL => r,
            _ => r + OVERLAP_MM,
        };
        push_pt(&mut out, (z, r_out));
        i += 1;
    }
    out
}

// py: lathe_cam/second_setup.py::setup1_fill @ 3cabe518796a
pub fn setup1_fill(zone: &JsonMap<String, Value>, inner_mm: f64) -> ScResult<Vec<(f64, f64)>> {
    let kind = opt_str(zone.get("kind")).ok_or_else(|| ScError::KeyError("kind".into()))?;
    if kind == OUTSIDE {
        let (back, front) =
            pair_f64(zone.get("z_mm")).ok_or_else(|| ScError::KeyError("z_mm".into()))?;
        let outer = val_f64(zone.get("fill_radius_mm"), "fill_radius_mm")?;
        let inner_r = val_f64(zone.get("inner_radius_mm"), "inner_radius_mm")?;
        let inner = if inner_r > 0.0 {
            inner_r + OVERLAP_MM
        } else {
            0.0
        };
        return Ok(vec![
            (front, inner),
            (front, outer),
            (back, outer),
            (back, inner),
        ]);
    }
    if opt_str(zone.get("reason")) == Some("split_through_bore") {
        let lo = val_f64(zone.get("split_lo_z_mm"), "split_lo_z_mm")?;
        let z_cyl = val_f64(zone.get("split_setup1_cyl_z_mm"), "split_setup1_cyl_z_mm")?;
        let z_tip = val_f64(zone.get("split_setup1_tip_z_mm"), "split_setup1_tip_z_mm")?;
        let r = val_f64(zone.get("split_radius_mm"), "split_radius_mm")?;
        return Ok(vec![
            (z_tip, 0.0),
            (z_cyl, r),
            (z_cyl, r + OVERLAP_MM),
            (lo, r + OVERLAP_MM),
            (lo, 0.0),
        ]);
    }
    let outline = parse_points_zr(zone.get("outline"));
    let index = zone
        .get("index")
        .and_then(Value::as_u64)
        .ok_or_else(|| ScError::KeyError("index".into()))? as usize;
    let arcs = parse_zone_arc_segments(zone);
    let z_lo = outline
        .iter()
        .map(|p| p.0)
        .fold(f64::INFINITY, f64::min);
    let z_hi = outline
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    if kind == "blind_back" {
        let bottom = outline[0].0 + OVERLAP_MM;
        let mut points = vec![(bottom, inner_mm), (bottom, outline[0].1 + OVERLAP_MM)];
        if arcs.is_empty() {
            points.extend(outline[1..].iter().map(|&(z, r)| (z, r + OVERLAP_MM)));
        } else {
            points.extend(offset_bore_outline_points(
                &outline[1..],
                &arcs,
                None,
                (z_lo, bottom),
            ));
        }
        points.push((outline[outline.len() - 1].0, inner_mm));
        return Ok(points);
    }
    let throat = val_f64(zone.get("throat_mm"), "throat_mm")?;
    let mut points = vec![(outline[index].0, throat)];
    if outline[index].1 > throat + TOL {
        points.push((outline[index].0, outline[index].1 + OVERLAP_MM));
    }
    if arcs.is_empty() {
        points.extend(
            outline[index + 1..]
                .iter()
                .map(|&(z, r)| (z, if r > throat + TOL { r + OVERLAP_MM } else { r })),
        );
    } else {
        points.extend(offset_bore_outline_points(
            &outline[index + 1..],
            &arcs,
            Some(throat),
            (z_lo, z_hi),
        ));
    }
    points.push((outline[outline.len() - 1].0, throat));
    Ok(points)
}

// py: lathe_cam/second_setup.py::setup2_planning_fill @ 27689885a62d
pub fn setup2_planning_fill(zone: &JsonMap<String, Value>) -> ScResult<Option<Vec<(f64, f64)>>> {
    if opt_str(zone.get("kind")) != Some("through") {
        return Ok(None);
    }
    if opt_str(zone.get("reason")) == Some("socket_under_bore") {
        return Ok(Some(_socket_planning_fill(zone)?));
    }
    if opt_str(zone.get("reason")) == Some("split_through_bore") {
        let hi = val_f64(zone.get("split_hi_z_mm"), "split_hi_z_mm")?;
        let z_cyl = val_f64(zone.get("split_setup2_cyl_z_mm"), "split_setup2_cyl_z_mm")?;
        let z_tip = val_f64(zone.get("split_setup2_tip_z_mm"), "split_setup2_tip_z_mm")?;
        let r = val_f64(zone.get("split_radius_mm"), "split_radius_mm")?;
        return Ok(Some(vec![
            (z_tip, 0.0),
            (z_cyl, r),
            (z_cyl, r + OVERLAP_MM),
            (hi, r + OVERLAP_MM),
            (hi, 0.0),
        ]));
    }
    let outline = parse_points_zr(zone.get("outline"));
    let index = zone
        .get("index")
        .and_then(Value::as_u64)
        .ok_or_else(|| ScError::KeyError("index".into()))? as usize;
    let throat = val_f64(zone.get("throat_mm"), "throat_mm")?;
    let front = &outline[..=index];
    if front.iter().all(|&(_, r)| r <= throat + TOL) {
        return Ok(None);
    }
    let arcs = parse_zone_arc_segments(zone);
    let z_lo = outline
        .iter()
        .map(|p| p.0)
        .fold(f64::INFINITY, f64::min);
    let z_hi = outline
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut points = vec![(front[0].0, throat)];
    if arcs.is_empty() {
        points.extend(
            front[..front.len() - 1]
                .iter()
                .map(|&(z, r)| (z, if r > throat + TOL { r + OVERLAP_MM } else { r })),
        );
    } else {
        points.extend(offset_bore_outline_points(
            &front[..front.len() - 1],
            &arcs,
            Some(throat),
            (z_lo, z_hi),
        ));
    }
    points.push((front[front.len() - 1].0, throat));
    Ok(Some(points))
}

// py: lathe_cam/second_setup.py::_socket_planning_fill @ 9b0c58668f0f
pub fn _socket_planning_fill(zone: &JsonMap<String, Value>) -> ScResult<Vec<(f64, f64)>> {
    let outline = parse_points_zr(zone.get("outline"));
    let index = zone
        .get("index")
        .and_then(Value::as_u64)
        .ok_or_else(|| ScError::KeyError("index".into()))? as usize;
    let (z0, radius) = outline[index];
    let front = &outline[..index];
    let stop = z0 + SOCKET_BAR_OVERRUN_MM;
    let inner = val_f64(zone.get("throat_mm"), "throat_mm")?;
    let mut points = vec![(z0, radius)];
    points.extend(front.iter().rev().map(|&(z, r)| (z, r + OVERLAP_MM)));
    points.push((front[0].0, inner));
    points.push((stop, inner));
    points.push((stop, radius));
    Ok(points)
}

// py: lathe_cam/second_setup.py::flip_points @ 5d2bf070da25
pub fn flip_points(points: &[(f64, f64)], length: f64) -> Vec<(f64, f64)> {
    points.iter().map(|&(z, r)| (-z - length, r)).collect()
}

// py: lathe_cam/second_setup.py::_fuse @ 0c7509d5ba38
pub fn _fuse(shape: &TopoDS_Shape, section: &[(f64, f64)]) -> ScResult<TopoDS_Shape> {
    let rev = _revolved(section)?;
    let op = BRepAlgoAPI_Fuse::new(shape, &rev)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !op.IsDone() {
        return Err(ScError::ValueError(
            "The second setup target fuse failed.".to_string(),
        ));
    }
    let fused = op
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    #[cfg(feature = "probe")]
    probe_keep_fuse(shape, &rev, &fused, section);
    let mut unified = ShapeUpgrade_UnifySameDomain::new(&fused, true, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    unified
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let result = unified
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !BRepCheck_Analyzer::new(&result)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .IsValid()
    {
        return Err(ScError::ValueError(
            "The second setup target is not valid.".to_string(),
        ));
    }
    Ok(result)
}

/// Parity probe only (cargo feature `probe`): write the inputs of the second setup fuse to
/// `$SC_PROBE_FUSE_DIR` (`rs-<pid>-<n>-{shape,rev,fused}.brep` and `-section.json`).
#[cfg(feature = "probe")]
fn probe_keep_fuse(
    shape: &TopoDS_Shape,
    rev: &TopoDS_Shape,
    fused: &TopoDS_Shape,
    section: &[(f64, f64)],
) {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static COUNT: AtomicUsize = AtomicUsize::new(0);
    let Some(dir) = std::env::var_os("SC_PROBE_FUSE_DIR") else {
        return;
    };
    let n = COUNT.fetch_add(1, Ordering::Relaxed);
    let base = std::path::Path::new(&dir).join(format!("rs-{}-{n}", std::process::id()));
    for (tag, s) in [("shape", shape), ("rev", rev), ("fused", fused)] {
        let path = format!("{}-{tag}.brep", base.display());
        if let Err(e) = sc_occ::BRepTools::breptools::Write(s, &path) {
            eprintln!("probe: fuse brep write failed: {e}");
        }
    }
    let text = serde_json::to_string(&section.iter().map(|(z, r)| [*z, *r]).collect::<Vec<_>>())
        .unwrap_or_default();
    let _ = std::fs::write(format!("{}-section.json", base.display()), text);
}

// py: lathe_cam/second_setup.py::filled_geometry @ 58c26ebad637
pub fn filled_geometry(
    geometry: &StepGeometry,
    sections: &[Vec<(f64, f64)>],
) -> ScResult<StepGeometry> {
    let mut shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?
        .clone();
    for section in sections {
        shape = _fuse(&shape, section)?;
    }
    _reload(&shape)
}

// py: lathe_cam/second_setup.py::_revolved_target @ 7b58234cfb6a
pub fn _revolved_target(model: &mut SectionModel) -> ScResult<StepGeometry> {
    let section = canonical_section(model)?;
    let revolved = revolve_section(&section, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))?;
    _reload(&revolved)
}

// py: lathe_cam/second_setup.py::filled_target @ af90980164ef
pub fn filled_target(
    geometry: &StepGeometry,
    sections: &[Vec<(f64, f64)>],
    kind: &str,
    loops_to_add: &[Vec<Edge>],
) -> ScResult<StepGeometry> {
    let res = (|| -> ScResult<StepGeometry> {
        let mut loops = base_section(geometry)?;
        let mut to_fuse: Vec<Vec<Vec<Edge>>> = sections
            .iter()
            .map(|section| polygon(section, &[]))
            .collect();
        for lp in loops_to_add {
            to_fuse.push(vec![lp.clone()]);
        }
        for section in to_fuse {
            loops = _result(boolean("fuse", &loops, &section)?, true);
        }
        let holder: Arc<OnceLock<SectionModel>> = Arc::new(OnceLock::new());
        let holder_clone = Arc::clone(&holder);
        let materialize = Arc::new(move || -> ScResult<StepGeometry> {
            #[cfg(not(feature = "full-3d-sim"))]
            {
                let _ = &holder_clone;
                return Err(ScError::RuntimeError(
                    "3D section materialization is disabled in minimal WebAssembly builds.".to_string(),
                ));
            }
            #[cfg(feature = "full-3d-sim")]
            {
            let mut model = holder_clone
                .get()
                .ok_or_else(|| ScError::RuntimeError("section model not initialized".to_string()))?
                .clone();
            _revolved_target(&mut model)
            }
        });
        let mut prov = JsonMap::new();
        prov.insert(
            "sections".to_string(),
            Value::Array(sections.iter().map(|s| points_to_val(s)).collect()),
        );
        let target = SectionTarget::new(&loops, kind, materialize, Some(prov))?;
        let model = target.section_model((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))?;
        let _ = holder.set(model);
        Ok(attach_section_target(Arc::new(target)))
    })();
    match res {
        Ok(geom) => Ok(geom),
        Err(ScError::Custom {
            kind: err_kind,
            message: exc,
        }) if err_kind == "Unsupported" => {
            if !loops_to_add.is_empty() {
                return Err(ScError::ValueError(format!(
                    "The second setup target needs a verified section: {exc}"
                )));
            }
            let prefix: String = exc.chars().take(60).collect();
            _fallback(kind, &format!("Unsupported:{prefix}"));
            #[cfg(not(feature = "full-3d-sim"))]
            {
                return Err(ScError::ValueError(format!(
                    "3D filled_geometry fallback disabled in minimal WebAssembly build: {exc}"
                )));
            }
            #[cfg(feature = "full-3d-sim")]
            {
                let g3d = geometry_3d(geometry)?;
                filled_geometry(&g3d, sections)
            }
        }
        Err(other) => Err(other),
    }
}

// py: lathe_cam/second_setup.py::cut_target @ 32e54092692e
pub fn cut_target(
    geometry: &StepGeometry,
    sections: &[Vec<(f64, f64)>],
    kind: &str,
) -> ScResult<StepGeometry> {
    let base_geom = geometry.clone();
    let sections_owned: Vec<Vec<(f64, f64)>> = sections.to_vec();
    let materialize = Arc::new(move || -> ScResult<StepGeometry> {
        #[cfg(not(feature = "full-3d-sim"))]
        {
            let _ = (&base_geom, &sections_owned);
            return Err(ScError::RuntimeError(
                "3D cut_target materialization is disabled in minimal WebAssembly builds.".to_string(),
            ));
        }
        #[cfg(feature = "full-3d-sim")]
        {
        let g3d = geometry_3d(&base_geom)?;
        let mut shape = g3d
            .shape_ref()
            .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?
            .clone();
        for section in &sections_owned {
            shape = _boolean("cut", &shape, &_revolved(section)?)?;
        }
        _reload(&shape)
        }
    });
    let res = (|| -> ScResult<StepGeometry> {
        let mut loops = base_section(geometry)?;
        for section in sections {
            loops = _result(boolean("cut", &loops, &polygon(section, &[]))?, true);
        }
        let mut prov = JsonMap::new();
        prov.insert(
            "cut_sections".to_string(),
            Value::Array(sections.iter().map(|s| points_to_val(s)).collect()),
        );
        let target = SectionTarget::new(&loops, kind, materialize, Some(prov))?;
        Ok(attach_section_target(Arc::new(target)))
    })();
    match res {
        Ok(geom) => Ok(geom),
        Err(ScError::Custom {
            kind: err_kind,
            message: exc,
        }) if err_kind == "Unsupported" => Err(ScError::ValueError(format!(
            "The second setup target needs a verified section: {exc}"
        ))),
        Err(other) => Err(other),
    }
}

// py: lathe_cam/second_setup.py::zone_fills @ bbf446a13b95
pub fn zone_fills(zones: &[JsonMap<String, Value>]) -> ScResult<Vec<Vec<(f64, f64)>>> {
    let throat = zones
        .iter()
        .filter(|z| opt_str(z.get("kind")) == Some("through"))
        .filter_map(|z| opt_f64(z.get("throat_mm")))
        .fold(None, |acc: Option<f64>, t| {
            Some(acc.map_or(t, |m| m.max(t)))
        })
        .unwrap_or(0.0);
    let mut out = Vec::with_capacity(zones.len());
    for zone in zones {
        let inner = if opt_str(zone.get("kind")) == Some("blind_back") {
            throat
        } else {
            0.0
        };
        out.push(setup1_fill(zone, inner)?);
    }
    Ok(out)
}

// py: lathe_cam/second_setup.py::setup1_target @ 7e8baa4c3f3f
pub fn setup1_target(
    geometry: &StepGeometry,
    zones: &[JsonMap<String, Value>],
) -> ScResult<StepGeometry> {
    let fills = zone_fills(zones)?;
    filled_target(geometry, &fills, "second_setup_setup1", &[])
}

// py: lathe_cam/second_setup.py::part_length @ 33934968ab82
pub fn part_length(features: &[JsonMap<String, Value>]) -> ScResult<f64> {
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut found = false;
    for f in features {
        for (z, _) in parse_points_zr(f.get("points_zr")) {
            min_z = min_z.min(z);
            max_z = max_z.max(z);
            found = true;
        }
    }
    if !found {
        return Err(ScError::ValueError("max() arg is an empty sequence".into()));
    }
    Ok(max_z - min_z)
}

// --- holding ---------------------------------------------------------------------------------

// py: lathe_cam/second_setup.py::fragment @ 90a8fdd96cc6
pub fn fragment(request: &JsonMap<String, Value>) -> ScResult<(JsonMap<String, Value>, String)> {
    let machine = request.get("machine");
    let (raw_val, path) = if val_truthy(machine) {
        (
            machine
                .and_then(Value::as_object)
                .and_then(|m| m.get("chuck")),
            "machine.chuck".to_string(),
        )
    } else {
        (
            request
                .get("options")
                .and_then(Value::as_object)
                .and_then(|o| o.get("chuck")),
            "options.chuck".to_string(),
        )
    };
    let raw = match raw_val {
        None | Some(Value::Null) => JsonMap::new(),
        Some(Value::Object(m)) => m.clone(),
        Some(_) => {
            return Err(ScError::ValueError(format!("{path} must be an object.")));
        }
    };
    Ok((raw, path))
}

// py: lathe_cam/second_setup.py::_positive @ 11e9ae381ca1
pub fn _positive(value: Option<&Value>) -> bool {
    let Some(v) = value else {
        return false;
    };
    if v.is_boolean() {
        return false;
    }
    let Some(num) = opt_f64(Some(v)) else {
        return false;
    };
    num.is_finite() && num > 0.0
}

// py: lathe_cam/second_setup.py::settings @ 3b277aadfa92
pub fn settings(request: &JsonMap<String, Value>) -> ScResult<JsonMap<String, Value>> {
    let (raw, path) = fragment(request)?;
    let mut out = JsonMap::new();
    out.insert("path".to_string(), Value::String(path.clone()));
    for key in [
        "clamp_force_kn",
        "min_grip_length_mm",
        "reclamp_s",
        "work_zero_s",
    ] {
        let value = raw.get(key);
        let is_time = TIME_KEYS.contains(&key);
        match value {
            None | Some(Value::Null) => {
                out.insert(key.to_string(), Value::Null);
            }
            Some(v) => {
                let is_zero_allowed =
                    is_time && !v.is_boolean() && opt_f64(Some(v)).is_some_and(|n| n == 0.0);
                if !(_positive(Some(v)) || is_zero_allowed) {
                    return Err(ScError::ValueError(format!(
                        "{path}.{key} must be a positive finite number."
                    )));
                }
                let f = opt_f64(Some(v)).unwrap_or(0.0);
                out.insert(key.to_string(), serde_json::json!(f));
            }
        }
    }
    match raw.get("jaw_count") {
        None | Some(Value::Null) => {
            out.insert("jaw_count".to_string(), Value::Null);
        }
        Some(v) => {
            let count = if v.is_boolean() { None } else { v.as_i64() };
            match count {
                Some(c) if c >= 2 => {
                    out.insert("jaw_count".to_string(), serde_json::json!(c));
                }
                _ => {
                    return Err(ScError::ValueError(format!(
                        "{path}.jaw_count must be an integer of 2 or more."
                    )));
                }
            }
        }
    }
    let blank_map = match raw.get("soft_jaw_blank") {
        None | Some(Value::Null) => JsonMap::new(),
        Some(Value::Object(m)) => m.clone(),
        Some(_) => {
            return Err(ScError::ValueError(format!(
                "{path}.soft_jaw_blank must be an object."
            )));
        }
    };
    for key in ["height_mm", "length_mm"] {
        if let Some(v) = blank_map.get(key) {
            if !v.is_null() && !_positive(Some(v)) {
                return Err(ScError::ValueError(format!(
                    "{path}.soft_jaw_blank.{key} must be a positive finite number."
                )));
            }
        }
    }
    if let Some(mat) = blank_map.get("material") {
        if !mat.is_null() {
            let ok = match mat {
                Value::String(s) => !s.is_empty(),
                Value::Object(m) => !m.is_empty(),
                _ => false,
            };
            if !ok {
                return Err(ScError::ValueError(format!(
                    "{path}.soft_jaw_blank.material must be a material grade or object."
                )));
            }
        }
    }
    let mut blank_out = JsonMap::new();
    for key in BLANK_KEYS {
        blank_out.insert(
            key.to_string(),
            blank_map.get(key).cloned().unwrap_or(Value::Null),
        );
    }
    out.insert("soft_jaw_blank".to_string(), Value::Object(blank_out));

    match raw.get("jaw_sets") {
        None | Some(Value::Null) => {
            out.insert("jaw_sets".to_string(), Value::Null);
        }
        Some(Value::Array(arr)) if arr.iter().all(Value::is_string) => {
            out.insert("jaw_sets".to_string(), Value::Array(arr.clone()));
        }
        Some(_) => {
            return Err(ScError::ValueError(format!(
                "{path}.jaw_sets must be a list of names."
            )));
        }
    }

    let mut ranges = Vec::new();
    if let Some(Value::Array(items)) = raw.get("grip_ranges") {
        for item in items {
            let Some(obj) = item.as_object() else {
                continue;
            };
            let Some(kind) = opt_str(obj.get("kind")) else {
                continue;
            };
            if !SOFT_JAW_KINDS.contains(&kind) {
                continue;
            }
            let low_v = obj.get("min_diameter_mm");
            let high_v = obj.get("max_diameter_mm");
            if !(_positive(low_v) && _positive(high_v)) {
                return Err(ScError::ValueError(format!(
                    "{path}.grip_ranges must have finite positive ordered diameters."
                )));
            }
            let low = opt_f64(low_v).unwrap_or(0.0);
            let high = opt_f64(high_v).unwrap_or(0.0);
            if low > high {
                return Err(ScError::ValueError(format!(
                    "{path}.grip_ranges must have finite positive ordered diameters."
                )));
            }
            let mut r = JsonMap::new();
            r.insert("kind".to_string(), Value::String(kind.to_string()));
            r.insert("min_diameter_mm".to_string(), serde_json::json!(low));
            r.insert("max_diameter_mm".to_string(), serde_json::json!(high));
            ranges.push(Value::Object(r));
        }
    }
    out.insert("soft_ranges".to_string(), Value::Array(ranges));

    let through_bore = raw
        .get("through_bore_mm")
        .filter(|v| _positive(Some(*v)))
        .or_else(|| {
            request
                .get("machine")
                .and_then(Value::as_object)
                .and_then(|m| m.get("envelope"))
                .and_then(Value::as_object)
                .and_then(|e| {
                    e.get("spindle_bore_mm")
                        .filter(|v| _positive(Some(*v)))
                        .or_else(|| e.get("bar_capacity_mm").filter(|v| _positive(Some(*v))))
                })
        })
        .and_then(|v| opt_f64(Some(v)));
    if let Some(tb) = through_bore {
        out.insert("through_bore_mm".to_string(), serde_json::json!(tb));
    }
    Ok(out)
}

// py: lathe_cam/second_setup.py::hex_held_features @ 86b568f89ccf
pub fn hex_held_features(
    features: &[JsonMap<String, Value>],
    hex_geometry: &JsonMap<String, Value>,
) -> ScResult<(Vec<JsonMap<String, Value>>, BTreeSet<String>)> {
    let ids = inherited_profile_ids(features, Some(hex_geometry));
    let radius = val_f64(hex_geometry.get("radius_mm"), "radius_mm")?;
    let mut out = Vec::with_capacity(features.len());
    for f in features {
        let fid = opt_str(f.get("feature_id")).unwrap_or("");
        if ids.contains(fid) {
            let mut copy = f.clone();
            let pts: Vec<(f64, f64)> = parse_points_zr(f.get("points_zr"))
                .into_iter()
                .map(|(z, _)| (z, radius))
                .collect();
            copy.insert("points_zr".to_string(), points_to_val(&pts));
            out.push(copy);
        } else {
            out.push(f.clone());
        }
    }
    Ok((out, ids))
}

fn od_thread_spans(threads: &[JsonMap<String, Value>]) -> Vec<(f64, f64)> {
    threads
        .iter()
        .filter(|t| opt_str(t.get("side")) == Some("od"))
        .filter_map(|t| {
            let a = opt_f64(t.get("z_from_mm"))?;
            let b = opt_f64(t.get("z_to_mm"))?;
            Some(sort_pair(a, b))
        })
        .collect()
}

// py: lathe_cam/second_setup.py::grip_surface @ 0b79b9353363
pub fn grip_surface(
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let front = features
        .iter()
        .flat_map(|f| parse_points_zr(f.get("points_zr")))
        .map(|p| p.0)
        .fold(None, |acc: Option<f64>, z| {
            Some(acc.map_or(z, |m| m.max(z)))
        })?;
    let outside: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            opt_str(f.get("side")) == Some("od") && !parse_points_zr(f.get("points_zr")).is_empty()
        })
        .collect();
    let spans = od_thread_spans(threads);
    let sorted_outside = py_sorted_by_key(
        outside,
        |f| {
            let max_z = parse_points_zr(f.get("points_zr"))
                .iter()
                .map(|p| p.0)
                .fold(f64::NEG_INFINITY, f64::max);
            PyFloat(-max_z)
        },
        false,
    );
    let mut clear: Option<f64> = None;
    let mut ahead_non_cyl: Option<f64> = None;
    let mut first: Option<JsonMap<String, Value>> = None;
    for feature in sorted_outside {
        let points = parse_points_zr(feature.get("points_zr"));
        let feat_max_dia = 2.0
            * points
                .iter()
                .map(|p| p.1)
                .fold(0.0_f64, f64::max);
        if opt_str(feature.get("kind")) == Some("cylinder") {
            let z0 = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let z1 = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let diameter = 2.0 * points[0].1;
            let mut out = JsonMap::new();
            out.insert("diameter_mm".to_string(), serde_json::json!(diameter));
            out.insert(
                "available_length_mm".to_string(),
                serde_json::json!(z1 - z0),
            );
            out.insert("z_mm".to_string(), serde_json::json!([z0, z1]));
            out.insert("front_gap_mm".to_string(), serde_json::json!(front - z1));
            out.insert(
                "feature_id".to_string(),
                feature.get("feature_id").cloned().unwrap_or(Value::Null),
            );
            if spans.iter().any(|&(lo, hi)| lo < z1 - TOL && hi > z0 + TOL) {
                clear = Some(clear.unwrap_or(0.0).max(diameter));
                if first.is_none() {
                    first = Some(out);
                }
                continue;
            }
            if let Some(c) = clear {
                if diameter < c - TOL {
                    continue;
                }
                out.insert("seat_z_mm".to_string(), serde_json::json!(z1));
                out.insert("clear_diameter_mm".to_string(), serde_json::json!(c));
            } else if let Some(ac) = ahead_non_cyl {
                if diameter < ac - TOL {
                    continue;
                }
                out.insert("in_jaw_bore".to_string(), Value::Bool(true));
                out.insert("clear_diameter_mm".to_string(), serde_json::json!(ac));
                if let Some(seat) = end_face(features, z1) {
                    if seat.1 >= diameter / 2.0 - 1e-6 {
                        out.insert("seat_z_mm".to_string(), serde_json::json!(z1));
                    }
                }
            }
            return Some(_jaw_stop(&out, features));
        }
        if !matches!(opt_str(feature.get("kind")), Some("chamfer" | "arc")) && clear.is_none() {
            // A front taper/cone (e.g. Morse taper shank) ahead of a cylindrical pad does not
            // preclude gripping the larger cylindrical land behind it with bored soft jaws.
            if matches!(
                opt_str(feature.get("kind")),
                Some("cone" | "taper" | "profile")
            ) {
                ahead_non_cyl = Some(ahead_non_cyl.unwrap_or(0.0).max(feat_max_dia));
                continue;
            }
            return None;
        }
    }
    first
}

// py: lathe_cam/second_setup.py::grip_surfaces @ d614daf23d55
pub fn grip_surfaces(
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let first = grip_surface(features, threads);
    let mut out = Vec::new();
    let first_fid = first
        .as_ref()
        .and_then(|s| opt_str(s.get("feature_id")))
        .map(String::from);
    if let Some(f) = first {
        out.push(f);
    }
    let Some(front) = features
        .iter()
        .flat_map(|f| parse_points_zr(f.get("points_zr")))
        .map(|p| p.0)
        .fold(None, |acc: Option<f64>, z| {
            Some(acc.map_or(z, |m| m.max(z)))
        })
    else {
        return out;
    };
    let spans = od_thread_spans(threads);
    let outside: Vec<(f64, f64)> = features
        .iter()
        .filter(|f| matches!(opt_str(f.get("side")), Some("od" | "radial_wall")))
        .flat_map(|f| parse_points_zr(f.get("points_zr")))
        .collect();
    let ahead_radius = |z: f64| -> f64 {
        outside
            .iter()
            .filter(|&&(pz, _)| pz > z + TOL)
            .map(|&(_, pr)| pr)
            .fold(None, |acc: Option<f64>, r| {
                Some(acc.map_or(r, |m| m.max(r)))
            })
            .unwrap_or(0.0)
    };
    let cylinders: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            opt_str(f.get("side")) == Some("od")
                && opt_str(f.get("kind")) == Some("cylinder")
                && !parse_points_zr(f.get("points_zr")).is_empty()
                && first_fid
                    .as_deref()
                    .is_none_or(|fid| opt_str(f.get("feature_id")) != Some(fid))
        })
        .collect();
    let sorted_cylinders = py_sorted_by_key(
        cylinders,
        |f| {
            let max_z = parse_points_zr(f.get("points_zr"))
                .iter()
                .map(|p| p.0)
                .fold(f64::NEG_INFINITY, f64::max);
            PyFloat(-max_z)
        },
        false,
    );
    let mut recessed_candidates: Vec<JsonMap<String, Value>> = Vec::new();
    for feature in sorted_cylinders {
        let points = parse_points_zr(feature.get("points_zr"));
        let z0 = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let z1 = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let radius = points[0].1;
        if spans.iter().any(|&(lo, hi)| lo < z1 - TOL && hi > z0 + TOL) {
            continue;
        }
        let ahead_r = ahead_radius(z1);
        if ahead_r > radius + MAX_JAW_STROKE_STEP_RADIAL_MM + TOL {
            continue;
        }
        let recessed = ahead_r > radius + TOL;
        let mut surface = JsonMap::new();
        surface.insert("diameter_mm".to_string(), serde_json::json!(2.0 * radius));
        surface.insert(
            "available_length_mm".to_string(),
            serde_json::json!(z1 - z0),
        );
        surface.insert("z_mm".to_string(), serde_json::json!([z0, z1]));
        surface.insert("front_gap_mm".to_string(), serde_json::json!(front - z1));
        surface.insert(
            "feature_id".to_string(),
            feature.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        surface.insert("in_jaw_bore".to_string(), Value::Bool(true));
        if ahead_r > TOL {
            surface.insert(
                "clear_diameter_mm".to_string(),
                serde_json::json!(2.0 * ahead_r),
            );
        }
        if recessed {
            surface.insert("recessed_pocket".to_string(), Value::Bool(true));
        } else if let Some(seat) = end_face(features, z1) {
            if seat.1 >= radius - 1e-6 {
                surface.insert("seat_z_mm".to_string(), serde_json::json!(z1));
            }
        }
        let stopped = _jaw_stop(&surface, features);
        if recessed {
            recessed_candidates.push(stopped);
        } else {
            out.push(stopped);
        }
    }
    out.extend(recessed_candidates);
    for feature in features {
        let centre = pair_f64(feature.get("center_zr_mm"));
        if opt_str(feature.get("side")) != Some("od")
            || opt_str(feature.get("profile_kind")) != Some("arc")
            || opt_str(feature.get("curvature")) != Some("convex")
            || centre.is_none()
            || centre.is_some_and(|c| c.1.abs() > 1e-6)
            || !_positive(feature.get("radius_mm"))
        {
            continue;
        }
        let radius = opt_f64(feature.get("radius_mm")).unwrap_or(0.0);
        let zc = centre.unwrap().0;
        let band = radius * SPHERE_BAND_DEG.to_radians().sin();
        let zs: Vec<f64> = parse_points_zr(feature.get("points_zr"))
            .into_iter()
            .map(|p| p.0)
            .collect();
        if zs.is_empty() {
            continue;
        }
        let min_z = zs.iter().copied().fold(f64::INFINITY, f64::min);
        let max_z = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if min_z > zc + 1e-6 || max_z < zc + band - 1e-6 || ahead_radius(zc) > radius + TOL {
            continue;
        }
        let mut s = JsonMap::new();
        s.insert("diameter_mm".to_string(), serde_json::json!(2.0 * radius));
        s.insert("available_length_mm".to_string(), serde_json::json!(band));
        s.insert("z_mm".to_string(), serde_json::json!([zc, zc + band]));
        s.insert(
            "front_gap_mm".to_string(),
            serde_json::json!(front - zc - band),
        );
        s.insert(
            "feature_id".to_string(),
            feature.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        s.insert("in_jaw_bore".to_string(), Value::Bool(true));
        s.insert(
            "surface".to_string(),
            Value::String("finished_sphere".to_string()),
        );
        s.insert("pocket_depth_mm".to_string(), serde_json::json!(front - zc));
        s.insert(
            "contact_diameter_mm".to_string(),
            serde_json::json!(2.0 * radius * SPHERE_BAND_DEG.to_radians().cos()),
        );
        out.push(s);
    }
    out
}

// py: lathe_cam/second_setup.py::_mandrel_bores @ 296ac66f6698
pub fn _mandrel_bores(features: &[JsonMap<String, Value>]) -> Vec<(String, f64)> {
    let Some(front) = features
        .iter()
        .flat_map(|f| parse_points_zr(f.get("points_zr")))
        .map(|p| p.0)
        .fold(None, |acc: Option<f64>, z| {
            Some(acc.map_or(z, |m| m.max(z)))
        })
    else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for f in features {
        if opt_str(f.get("kind")) != Some("bore") {
            continue;
        }
        let has_front_opening = f
            .get("openings")
            .and_then(Value::as_array)
            .is_some_and(|arr| arr.iter().any(|v| v.as_i64() == Some(1)));
        if !has_front_opening || !_positive(f.get("diameter_min_mm")) {
            continue;
        }
        let pts = parse_points_zr(f.get("points_zr"));
        let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        if (max_z - front).abs() < 1e-4 {
            let fid = opt_str(f.get("feature_id")).unwrap_or("").to_string();
            let dia = opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0);
            out.push((fid, dia));
        }
    }
    out
}

// py: lathe_cam/second_setup.py::_jaw_stop @ 7bed1fe25c74
pub fn _jaw_stop(
    surface: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> JsonMap<String, Value> {
    let Some((z0, z1)) = pair_f64(surface.get("z_mm")) else {
        return surface.clone();
    };
    let radius = opt_f64(surface.get("diameter_mm")).unwrap_or(0.0) / 2.0;
    let mut stop: Option<f64> = None;
    for (_, a, b) in _profile_pieces(features) {
        if a.1.min(b.1) > radius + TOL && a.0.min(b.0) < z1 - TOL && a.0.max(b.0) > z0 + TOL {
            let z = a.0.max(b.0).min(z1);
            stop = Some(stop.map_or(z, |s| s.max(z)));
        }
        for ((za, ra), (zb, rb)) in [(a, b), (b, a)] {
            if ra > radius + TOL && z0 + TOL < za && za < z1 - TOL {
                stop = Some(stop.map_or(za, |s| s.max(za)));
            }
            if (ra - radius - TOL) * (rb - radius - TOL) < 0.0 {
                let z = za + (radius + TOL - ra) * (zb - za) / (rb - ra);
                if z0 + TOL < z && z < z1 - TOL {
                    stop = Some(stop.map_or(z, |s| s.max(z)));
                }
            }
        }
    }
    let Some(stop_z) = stop else {
        return surface.clone();
    };
    let mut out = surface.clone();
    out.insert(
        "available_length_mm".to_string(),
        serde_json::json!((z1 - stop_z - JAW_FACE_CLEARANCE_MM).max(0.0)),
    );
    out.insert("jaw_stop_z_mm".to_string(), serde_json::json!(stop_z));
    out
}

// py: lathe_cam/second_setup.py::end_face @ bf6489de15b9
pub fn end_face(features: &[JsonMap<String, Value>], front: f64) -> Option<(f64, f64)> {
    let mut min_r = f64::INFINITY;
    let mut max_r = f64::NEG_INFINITY;
    let mut found = false;
    for f in features {
        if opt_str(f.get("side")) != Some("radial_wall") {
            continue;
        }
        let pts = parse_points_zr(f.get("points_zr"));
        if pts.is_empty() || !pts.iter().all(|p| (p.0 - front).abs() <= 1e-6) {
            continue;
        }
        for (_, r) in pts {
            min_r = min_r.min(r);
            max_r = max_r.max(r);
            found = true;
        }
    }
    if !found {
        None
    } else {
        Some((min_r, max_r))
    }
}

// py: lathe_cam/second_setup.py::force_data_sent @ db3819dc2e61
pub fn force_data_sent(limits: &JsonMap<String, Value>) -> bool {
    let has_clamp = limits.get("clamp_force_kn").is_some_and(|v| !v.is_null());
    let has_count = limits.get("jaw_count").is_some_and(|v| !v.is_null());
    let has_blank = limits
        .get("soft_jaw_blank")
        .and_then(Value::as_object)
        .is_some_and(|m| m.values().any(|v| !v.is_null()));
    has_clamp || has_count || has_blank
}

// py: lathe_cam/second_setup.py::holding @ 8b3067a503f0
pub fn holding(
    limits: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
    limit_mm: Option<f64>,
    max_rpm: Option<f64>,
    finished_from_z_mm: Option<f64>,
) -> ScResult<(
    Option<JsonMap<String, Value>>,
    Vec<String>,
    Option<String>,
    JsonMap<String, Value>,
)> {
    let mut surfaces = grip_surfaces(features, threads);
    if let Some(back_step) = back_stepped_od_zone(features) {
        if let Some((_, z_split)) = pair_f64(back_step.get("z_mm")) {
            for s in &mut surfaces {
                if let Some((z0, z1)) = pair_f64(s.get("z_mm")) {
                    let span = z1 - z_split;
                    if span > MIN_BACK_SHOULDER_JAW_CLEARANCE_MM + TOL && z0 < z_split + BACK_SHOULDER_JAW_CLEARANCE_MM {
                        let clearance = BACK_SHOULDER_JAW_CLEARANCE_MM
                            .min((span * 0.45).max(MIN_BACK_SHOULDER_JAW_CLEARANCE_MM));
                        let safe_min_z = z_split + clearance;
                        if z1 > safe_min_z + TOL && z0 < safe_min_z - TOL {
                            let avail = opt_f64(s.get("available_length_mm")).unwrap_or(0.0);
                            s.insert(
                                "available_length_mm".to_string(),
                                serde_json::json!(avail.min(z1 - safe_min_z)),
                            );
                            s.insert("z_mm".to_string(), serde_json::json!([safe_min_z, z1]));
                        }
                    }
                }
            }
        }
    }
    if let Some(z_min) = finished_from_z_mm {
        surfaces = surfaces
            .iter()
            .filter_map(|s| finished_part(s, z_min))
            .collect();
    }
    let mut part_front: Option<f64> = None;
    let mut part_back: Option<f64> = None;
    let mut min_od_dia: Option<f64> = None;
    for f in features {
        let is_od = opt_str(f.get("side")) == Some("od");
        for (z, r) in parse_points_zr(f.get("points_zr")) {
            part_front = Some(part_front.map_or(z, |m| m.max(z)));
            part_back = Some(part_back.map_or(z, |m| m.min(z)));
            if is_od && r > TOL {
                let d = 2.0 * r;
                min_od_dia = Some(min_od_dia.map_or(d, |m| m.min(d)));
            }
        }
    }
    let part_length = match (part_front, part_back) {
        (Some(f), Some(b)) if f > b + TOL => f - b,
        _ => 0.0,
    };

    let mut tried: Vec<Value> = Vec::new();
    let mut failed: Option<(String, JsonMap<String, Value>)> = None;
    let mut initial_valid: Option<(JsonMap<String, Value>, JsonMap<String, Value>)> = None;
    for surface in &surfaces {
        let (grip, missing, reason, values) =
            _holding_on(limits, features, threads, surface, limit_mm, max_rpm)?;
        if !missing.is_empty() {
            return Ok((grip, missing, reason, values));
        }
        if let Some(g) = grip {
            initial_valid = Some((g, values));
            break;
        }
        let reason_str = reason.unwrap_or_default();
        let dia = opt_f64(surface.get("diameter_mm")).unwrap_or(0.0);
        let mut entry = JsonMap::new();
        entry.insert(
            "feature_id".to_string(),
            surface.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        entry.insert(
            "surface".to_string(),
            Value::String(
                opt_str(surface.get("surface"))
                    .unwrap_or("finished_od")
                    .to_string(),
            ),
        );
        entry.insert(
            "diameter_mm".to_string(),
            serde_json::json!(py_round(dia, 6)),
        );
        entry.insert("reason".to_string(), Value::String(reason_str.clone()));
        tried.push(Value::Object(entry));
        if failed.is_none() {
            failed = Some((reason_str, values));
        }
    }
    if let Some((best_grip, best_values)) = initial_valid {
        // When gripping the front-most tip leaves a slender cantilever (L/D > 3.5) on a long
        // shaft, check if sliding the shaft deeper through plain soft jaws into the chuck/spindle
        // through-bore achieves a much shorter, rigid stick-out with full grip length.
        if finished_from_z_mm.is_none() && part_length > TOL {
            let front_z = part_front.unwrap_or(0.0);
            let back_z = part_back.unwrap_or(0.0);
            let stick_out_of = |g: &JsonMap<String, Value>| -> f64 {
                let gl = opt_f64(g.get("length_mm")).unwrap_or(0.0);
                let fg = opt_f64(g.get("front_gap_mm")).unwrap_or(0.0);
                (part_length - gl - fg).max(0.0)
            };
            let init_stick = stick_out_of(&best_grip);
            let init_dia = opt_f64(best_grip.get("diameter_mm")).unwrap_or(1.0);
            let ref_dia = min_od_dia.unwrap_or(init_dia).min(init_dia).max(1.0);
            if init_stick / ref_dia > 3.5 {
                let through_bore =
                    opt_f64(limits.get("through_bore_mm")).unwrap_or(DEFAULT_THROUGH_BORE_MM);
                let max_pass_dia = through_bore - THROUGH_BORE_CLEARANCE_MM + TOL;
                let target_len = if force_data_sent(limits) {
                    limits
                        .get("soft_jaw_blank")
                        .and_then(Value::as_object)
                        .and_then(|b| opt_f64(b.get("height_mm")))
                        .map(|h| (POCKET_HEIGHT_SHARE * h).min(limit_mm.unwrap_or(f64::INFINITY)))
                } else {
                    opt_f64(limits.get("min_grip_length_mm"))
                };
                if let Some(target_len) = target_len.filter(|&l| l > TOL) {
                    let mut chosen = (best_grip, best_values, init_stick, init_dia);
                    for surface in &surfaces {
                        if opt_str(surface.get("surface")) == Some("finished_sphere")
                            || val_truthy(surface.get("recessed_pocket"))
                        {
                            continue;
                        }
                        let Some(dia) = opt_f64(surface.get("diameter_mm")) else {
                            continue;
                        };
                        let clear_dia = opt_f64(surface.get("clear_diameter_mm")).unwrap_or(0.0);
                        if dia > max_pass_dia || clear_dia > max_pass_dia {
                            continue;
                        }
                        let Some((z0, z1)) = pair_f64(surface.get("z_mm")) else {
                            continue;
                        };
                        let min_jaw_z = z0.max(back_z + BACK_SHOULDER_JAW_CLEARANCE_MM);
                        let jaw_face_z = if z1 - (min_jaw_z + JAW_FACE_CLEARANCE_MM) >= target_len - TOL {
                            min_jaw_z + JAW_FACE_CLEARANCE_MM
                        } else {
                            min_jaw_z
                        };
                        if z1 - jaw_face_z + TOL < target_len {
                            continue;
                        }
                        let slid_z1 = jaw_face_z + target_len;
                        let mut slid = surface.clone();
                        slid.insert("z_mm".to_string(), serde_json::json!([jaw_face_z, slid_z1]));
                        slid.insert(
                            "available_length_mm".to_string(),
                            serde_json::json!(target_len),
                        );
                        slid.insert(
                            "front_gap_mm".to_string(),
                            serde_json::json!((front_z - slid_z1).max(0.0)),
                        );
                        slid.insert("in_jaw_bore".to_string(), Value::Bool(true));
                        slid.insert("through_bore_slide".to_string(), Value::Bool(true));
                        slid.remove("seat_z_mm");
                        let (cand_grip, cand_missing, _, cand_values) =
                            _holding_on(limits, features, threads, &slid, limit_mm, max_rpm)?;
                        if !cand_missing.is_empty() {
                            continue;
                        }
                        if let Some(cg) = cand_grip {
                            let c_stick = stick_out_of(&cg);
                            let c_dia = opt_f64(cg.get("diameter_mm")).unwrap_or(0.0);
                            if c_stick + TOL < chosen.2
                                || ((c_stick - chosen.2).abs() <= TOL && c_dia > chosen.3 + TOL)
                            {
                                chosen = (cg, cand_values, c_stick, c_dia);
                            }
                        }
                    }
                    return Ok((Some(chosen.0), Vec::new(), None, chosen.1));
                }
            }
        }
        return Ok((Some(best_grip), Vec::new(), None, best_values));
    }
    // Fallback to internal soft-jaw chucking (ID grip) on concentric front-opening bores
    // (e.g. wide rings/rollers like PT-008870 Ø60x20 with Ø32 bore & contoured R2 nose) before
    // concluding that an expanding mandrel is required.
    let mut id_surfaces = id_grip_surfaces(features, threads);
    if let Some(z_min) = finished_from_z_mm {
        id_surfaces = id_surfaces
            .iter()
            .filter_map(|s| finished_part(s, z_min))
            .collect();
    }
    let mut tried_bore_ids: BTreeSet<String> = BTreeSet::new();
    for bore_surface in &id_surfaces {
        if let Some(fid) = opt_str(bore_surface.get("feature_id")) {
            tried_bore_ids.insert(fid.to_string());
        }
        let (grip, missing, reason, values) =
            _holding_on_bore(limits, features, threads, bore_surface, limit_mm, max_rpm)?;
        if grip.is_some() || !missing.is_empty() {
            return Ok((grip, missing, reason, values));
        }
        let reason_str = reason.unwrap_or_default();
        let dia = opt_f64(bore_surface.get("diameter_mm")).unwrap_or(0.0);
        let mut entry = JsonMap::new();
        entry.insert(
            "feature_id".to_string(),
            bore_surface.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        entry.insert(
            "surface".to_string(),
            Value::String("finished_bore".to_string()),
        );
        entry.insert(
            "diameter_mm".to_string(),
            serde_json::json!(py_round(dia, 6)),
        );
        entry.insert("reason".to_string(), Value::String(reason_str.clone()));
        tried.push(Value::Object(entry));
        if failed.is_none() {
            failed = Some((reason_str, values));
        }
    }

    let (reason, mut values) =
        failed.unwrap_or_else(|| ("second_setup_no_grip_surface".to_string(), JsonMap::new()));
    for (fid, diameter) in _mandrel_bores(features) {
        if tried_bore_ids.contains(&fid) {
            continue;
        }
        let mut entry = JsonMap::new();
        entry.insert("feature_id".to_string(), Value::String(fid));
        entry.insert(
            "surface".to_string(),
            Value::String("finished_bore".to_string()),
        );
        entry.insert(
            "diameter_mm".to_string(),
            serde_json::json!(py_round(diameter, 6)),
        );
        entry.insert(
            "reason".to_string(),
            Value::String("second_setup_no_mandrel_data".to_string()),
        );
        tried.push(Value::Object(entry));
    }
    values.insert("holding_surfaces".to_string(), Value::Array(tried));
    Ok((None, Vec::new(), Some(reason), values))
}

fn id_thread_spans(threads: &[JsonMap<String, Value>]) -> Vec<(f64, f64)> {
    threads
        .iter()
        .filter(|t| opt_str(t.get("side")) == Some("id"))
        .filter_map(|t| {
            let a = opt_f64(t.get("z_from_mm"))?;
            let b = opt_f64(t.get("z_to_mm"))?;
            Some(sort_pair(a, b))
        })
        .collect()
}

/// Candidate front-opening cylindrical bores eligible for 3-jaw internal soft-jaw chucking
/// (ID chucking on rings, rollers, and spacers with contoured or non-cylindrical ODs).
pub fn id_grip_surfaces(
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let Some(front) = features
        .iter()
        .flat_map(|f| parse_points_zr(f.get("points_zr")))
        .map(|p| p.0)
        .fold(None, |acc: Option<f64>, z| {
            Some(acc.map_or(z, |m| m.max(z)))
        })
    else {
        return Vec::new();
    };
    let spans = id_thread_spans(threads);
    let mut out = Vec::new();
    for f in features {
        if opt_str(f.get("kind")) != Some("bore") {
            continue;
        }
        let has_front_opening = f
            .get("openings")
            .and_then(Value::as_array)
            .is_some_and(|arr| arr.iter().any(|v| v.as_i64() == Some(1)));
        if !has_front_opening {
            continue;
        }
        let outline = _outline(f);
        if outline.len() < 2 || (outline[0].0 - front).abs() > 1e-3 {
            continue;
        }
        // Walk from the front opening backward to find the front-most cylindrical bore land
        // (skipping a leading entry chamfer if present, provided no smaller restriction blocks entry).
        let mut cyl_r: Option<f64> = None;
        let mut z_hi = outline[0].0;
        let mut z_lo = outline[0].0;
        for seg in outline.windows(2) {
            let (a, b) = (seg[0], seg[1]);
            let dz = (a.0 - b.0).abs();
            let dr = (a.1 - b.1).abs();
            if dz < 1e-4 {
                if cyl_r.is_some() {
                    break;
                }
                continue;
            }
            if dr <= 1e-3 {
                match cyl_r {
                    None => {
                        cyl_r = Some((a.1 + b.1) / 2.0);
                        z_hi = a.0.max(b.0);
                        z_lo = a.0.min(b.0);
                    }
                    Some(r0) if (r0 - a.1).abs() <= 1e-3 => {
                        z_lo = z_lo.min(a.0.min(b.0));
                    }
                    Some(_) => break,
                }
            } else if cyl_r.is_none() && a.1 >= b.1 - 1e-3 && (front - b.0) <= 5.0 {
                // Entry chamfer/funnel narrowing into the bore cylinder.
                continue;
            } else {
                break;
            }
        }
        let Some(radius) = cyl_r else {
            continue;
        };
        let diameter = 2.0 * radius;
        if diameter < MIN_ID_SOFT_JAW_DIAMETER_MM - TOL || z_hi - z_lo <= TOL {
            continue;
        }
        if spans
            .iter()
            .any(|&(lo, hi)| lo < z_hi - TOL && hi > z_lo + TOL)
        {
            continue;
        }
        let mut s = JsonMap::new();
        s.insert("diameter_mm".to_string(), serde_json::json!(diameter));
        s.insert(
            "available_length_mm".to_string(),
            serde_json::json!(z_hi - z_lo),
        );
        s.insert("z_mm".to_string(), serde_json::json!([z_lo, z_hi]));
        s.insert("front_gap_mm".to_string(), serde_json::json!(front - z_hi));
        s.insert(
            "feature_id".to_string(),
            f.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        s.insert(
            "surface".to_string(),
            Value::String("finished_bore".to_string()),
        );
        s.insert("grip_mode".to_string(), Value::String("id".to_string()));
        out.push(s);
    }
    out
}

pub fn _holding_on_bore(
    limits: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
    surface: &JsonMap<String, Value>,
    limit_mm: Option<f64>,
    max_rpm: Option<f64>,
) -> ScResult<(
    Option<JsonMap<String, Value>>,
    Vec<String>,
    Option<String>,
    JsonMap<String, Value>,
)> {
    let path = opt_str(limits.get("path")).ok_or_else(|| ScError::KeyError("path".into()))?;
    let diameter = val_f64(surface.get("diameter_mm"), "diameter_mm")?;
    let avail_len = val_f64(surface.get("available_length_mm"), "available_length_mm")?;
    let mut values = JsonMap::new();
    values.insert("grip_diameter_mm".to_string(), serde_json::json!(diameter));
    values.insert(
        "grip_length_available_mm".to_string(),
        serde_json::json!(avail_len),
    );
    if let Some(Value::Array(jaw_sets)) = limits.get("jaw_sets") {
        if !jaw_sets.iter().any(|v| v.as_str() == Some("soft")) {
            return Ok((
                None,
                Vec::new(),
                Some("second_setup_no_soft_jaws".to_string()),
                values,
            ));
        }
    }
    let soft_ranges: Vec<&JsonMap<String, Value>> = limits
        .get("soft_ranges")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    if soft_ranges.is_empty() {
        return Ok((
            None,
            vec![format!("{path}.grip_ranges (soft_s or soft_l)")],
            Some("second_setup_holding_missing".to_string()),
            values,
        ));
    }
    let kind = soft_ranges.iter().find_map(|r| {
        let lo = opt_f64(r.get("min_diameter_mm"))?;
        let hi = opt_f64(r.get("max_diameter_mm"))?;
        if lo - TOL <= diameter && diameter <= hi + TOL {
            opt_str(r.get("kind")).map(String::from)
        } else {
            None
        }
    });
    let Some(kind) = kind else {
        return Ok((
            None,
            Vec::new(),
            Some("second_setup_grip_diameter_out_of_range".to_string()),
            values,
        ));
    };

    let (_, surf_z1) =
        pair_f64(surface.get("z_mm")).ok_or_else(|| ScError::KeyError("z_mm".into()))?;
    let front_gap = opt_f64(surface.get("front_gap_mm")).unwrap_or(0.0);
    if !force_data_sent(limits) {
        let Some(min_len) = opt_f64(limits.get("min_grip_length_mm")) else {
            return Ok((
                None,
                vec![format!("{path}.min_grip_length_mm")],
                Some("second_setup_holding_missing".to_string()),
                values,
            ));
        };
        values.insert("min_grip_length_mm".to_string(), serde_json::json!(min_len));
        if avail_len + TOL < min_len {
            return Ok((
                None,
                Vec::new(),
                Some("second_setup_grip_too_short".to_string()),
                values,
            ));
        }
        let grip_z = (surf_z1 - min_len, surf_z1);
        let mut grip = JsonMap::new();
        grip.insert("diameter_mm".to_string(), serde_json::json!(diameter));
        grip.insert("length_mm".to_string(), serde_json::json!(min_len));
        grip.insert("jaw_set".to_string(), Value::String("soft".to_string()));
        grip.insert("jaw_kind".to_string(), Value::String(kind));
        grip.insert(
            "available_length_mm".to_string(),
            serde_json::json!(avail_len),
        );
        grip.insert(
            "surface".to_string(),
            Value::String("finished_bore".to_string()),
        );
        grip.insert("grip_mode".to_string(), Value::String("id".to_string()));
        grip.insert(
            "feature_id".to_string(),
            surface.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        grip.insert("z_mm".to_string(), serde_json::json!([grip_z.0, grip_z.1]));
        grip.insert("clamp_force_checked".to_string(), Value::Bool(false));
        return Ok((Some(grip), Vec::new(), None, values));
    }

    let mut missing = Vec::new();
    for key in ["clamp_force_kn", "jaw_count"] {
        if limits.get(key).is_none_or(Value::is_null) {
            missing.push(format!("{path}.{key}"));
        }
    }
    if let Some(blank) = limits.get("soft_jaw_blank").and_then(Value::as_object) {
        for key in BLANK_KEYS {
            if blank.get(key).is_none_or(Value::is_null) {
                missing.push(format!("{path}.soft_jaw_blank.{key}"));
            }
        }
    }
    if !missing.is_empty() {
        return Ok((
            None,
            missing,
            Some("second_setup_holding_missing".to_string()),
            values,
        ));
    }
    let blank = limits
        .get("soft_jaw_blank")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("soft_jaw_blank".into()))?;
    let blank_height = val_f64(blank.get("height_mm"), "height_mm")?;
    let blank_length = val_f64(blank.get("length_mm"), "length_mm")?;
    let blank_material = blank.get("material").cloned().unwrap_or(Value::Null);
    let length = avail_len
        .min(POCKET_HEIGHT_SHARE * blank_height)
        .min(limit_mm.unwrap_or(f64::INFINITY));
    if length <= TOL {
        return Ok((
            None,
            Vec::new(),
            Some("second_setup_no_grip_surface".to_string()),
            values,
        ));
    }
    let grip_z = (surf_z1 - length, surf_z1);
    for thread in threads {
        let (Some(a), Some(b)) = (
            opt_f64(thread.get("z_from_mm")),
            opt_f64(thread.get("z_to_mm")),
        ) else {
            continue;
        };
        let (lo, hi) = sort_pair(a, b);
        if opt_str(thread.get("side")) == Some("id") && lo < grip_z.1 - TOL && hi > grip_z.0 + TOL {
            return Ok((
                None,
                Vec::new(),
                Some("second_setup_grip_on_thread".to_string()),
                values,
            ));
        }
    }

    let radius = diameter / 2.0;
    let face = end_face(features, surf_z1 + front_gap);
    let mut step: Option<JsonMap<String, Value>> = None;
    if let Some((_f0, f1)) = face {
        if f1 > radius + TOL {
            let width = (f1 - radius).min(blank_length).min(radius);
            if width > TOL {
                let mut s = JsonMap::new();
                s.insert(
                    "diameter_mm".to_string(),
                    serde_json::json!(py_round(2.0 * (radius + width), 6)),
                );
                s.insert(
                    "width_mm".to_string(),
                    serde_json::json!(py_round(width, 6)),
                );
                step = Some(s);
            }
        }
    }
    let form = if step.is_some() {
        "id_stepped"
    } else {
        "id_plain"
    };
    let mut jaws = JsonMap::new();
    jaws.insert("form".to_string(), Value::String(form.to_string()));
    jaws.insert(
        "bore_diameter_mm".to_string(),
        serde_json::json!(py_round(diameter, 6)),
    );
    jaws.insert(
        "spigot_diameter_mm".to_string(),
        serde_json::json!(py_round(diameter, 6)),
    );
    jaws.insert(
        "grip_length_mm".to_string(),
        serde_json::json!(py_round(length, 6)),
    );
    jaws.insert(
        "step".to_string(),
        step.map(Value::Object).unwrap_or(Value::Null),
    );
    jaws.insert("material".to_string(), blank_material);
    for (k, v) in jaw_boring(&jaws, max_rpm)? {
        jaws.insert(k, v);
    }

    let clamp_force_kn = val_f64(limits.get("clamp_force_kn"), "clamp_force_kn")?;
    let force = clamp_force_kn * 1000.0;
    let axial_cap = if form == "id_stepped" {
        Value::Null
    } else {
        serde_json::json!(py_round(SOFT_JAW_FRICTION * force, 6))
    };
    let mut capacity = JsonMap::new();
    capacity.insert(
        "clamp_force_kn".to_string(),
        serde_json::json!(clamp_force_kn),
    );
    capacity.insert(
        "jaw_count".to_string(),
        limits.get("jaw_count").cloned().unwrap_or(Value::Null),
    );
    capacity.insert("friction".to_string(), serde_json::json!(SOFT_JAW_FRICTION));
    capacity.insert("safety_factor".to_string(), serde_json::json!(GRIP_SAFETY));
    capacity.insert(
        "torque_capacity_nm".to_string(),
        serde_json::json!(py_round(
            SOFT_JAW_FRICTION * force * diameter / 2.0 / 1000.0,
            6
        )),
    );
    capacity.insert("axial_capacity_n".to_string(), axial_cap);

    let mut grip = JsonMap::new();
    grip.insert("diameter_mm".to_string(), serde_json::json!(diameter));
    grip.insert("length_mm".to_string(), serde_json::json!(length));
    grip.insert("jaw_set".to_string(), Value::String("soft".to_string()));
    grip.insert("jaw_kind".to_string(), Value::String(kind));
    grip.insert(
        "available_length_mm".to_string(),
        serde_json::json!(avail_len),
    );
    grip.insert(
        "surface".to_string(),
        Value::String("finished_bore".to_string()),
    );
    grip.insert("grip_mode".to_string(), Value::String("id".to_string()));
    grip.insert(
        "feature_id".to_string(),
        surface.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    grip.insert("z_mm".to_string(), serde_json::json!([grip_z.0, grip_z.1]));
    grip.insert("soft_jaws".to_string(), Value::Object(jaws));
    grip.insert("capacity".to_string(), Value::Object(capacity));
    Ok((Some(grip), Vec::new(), None, values))
}

// py: lathe_cam/second_setup.py::finished_part @ 391eb78f8428
pub fn finished_part(
    surface: &JsonMap<String, Value>,
    z_min: f64,
) -> Option<JsonMap<String, Value>> {
    let (z0, z1) = pair_f64(surface.get("z_mm"))?;
    if opt_str(surface.get("surface")) == Some("finished_sphere") {
        return if z0 >= z_min - TOL {
            Some(surface.clone())
        } else {
            None
        };
    }
    // In a sawn-slice Setup 2, the OD tool stops `JAW_CLEARANCE_MM` in front of the Setup-2
    // jaw face. When this cylinder continues into the raw Setup-1 jaw zone (`z0 < z_min`),
    // reserve `JAW_CLEARANCE_MM` of finished surface ahead of `z_min` so Setup 2 clears all raw bar.
    let effective_min = if z0 < z_min - TOL && opt_str(surface.get("grip_mode")) != Some("id") {
        z_min + crate::sawn_blank::JAW_CLEARANCE_MM
    } else {
        z_min
    };
    if z1 <= effective_min + TOL {
        return None;
    }
    if z0 >= effective_min - TOL {
        return Some(surface.clone());
    }
    let avail = opt_f64(surface.get("available_length_mm")).unwrap_or(0.0);
    let mut out = surface.clone();
    out.insert("z_mm".to_string(), serde_json::json!([effective_min, z1]));
    out.insert(
        "available_length_mm".to_string(),
        serde_json::json!(avail.min(z1 - effective_min)),
    );
    Some(out)
}

// py: lathe_cam/second_setup.py::_holding_on @ 018086b67252
pub fn _holding_on(
    limits: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
    surface: &JsonMap<String, Value>,
    limit_mm: Option<f64>,
    max_rpm: Option<f64>,
) -> ScResult<(
    Option<JsonMap<String, Value>>,
    Vec<String>,
    Option<String>,
    JsonMap<String, Value>,
)> {
    let path = opt_str(limits.get("path")).ok_or_else(|| ScError::KeyError("path".into()))?;
    let diameter = val_f64(surface.get("diameter_mm"), "diameter_mm")?;
    let avail_len = val_f64(surface.get("available_length_mm"), "available_length_mm")?;
    let mut values = JsonMap::new();
    values.insert("grip_diameter_mm".to_string(), serde_json::json!(diameter));
    values.insert(
        "grip_length_available_mm".to_string(),
        serde_json::json!(avail_len),
    );
    let mut missing = Vec::new();
    if let Some(Value::Array(jaw_sets)) = limits.get("jaw_sets") {
        if !jaw_sets.iter().any(|v| v.as_str() == Some("soft")) {
            return Ok((
                None,
                Vec::new(),
                Some("second_setup_no_soft_jaws".to_string()),
                values,
            ));
        }
    }
    let soft_ranges: Vec<&JsonMap<String, Value>> = limits
        .get("soft_ranges")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    if soft_ranges.is_empty() {
        missing.push(format!("{path}.grip_ranges (soft_s or soft_l)"));
    }
    if !force_data_sent(limits) {
        return Ok(_min_grip_holding(limits, surface, threads, missing, values));
    }
    for key in ["clamp_force_kn", "jaw_count"] {
        if limits.get(key).is_none_or(Value::is_null) {
            missing.push(format!("{path}.{key}"));
        }
    }
    if let Some(blank) = limits.get("soft_jaw_blank").and_then(Value::as_object) {
        for key in BLANK_KEYS {
            if blank.get(key).is_none_or(Value::is_null) {
                missing.push(format!("{path}.soft_jaw_blank.{key}"));
            }
        }
    }
    if !missing.is_empty() {
        return Ok((
            None,
            missing,
            Some("second_setup_holding_missing".to_string()),
            values,
        ));
    }
    let kind = soft_ranges.iter().find_map(|r| {
        let lo = opt_f64(r.get("min_diameter_mm"))?;
        let hi = opt_f64(r.get("max_diameter_mm"))?;
        if lo - TOL <= diameter && diameter <= hi + TOL {
            opt_str(r.get("kind")).map(String::from)
        } else {
            None
        }
    });
    let Some(kind) = kind else {
        let min_d = soft_ranges
            .iter()
            .filter_map(|r| opt_f64(r.get("min_diameter_mm")))
            .fold(f64::INFINITY, f64::min);
        let max_d = soft_ranges
            .iter()
            .filter_map(|r| opt_f64(r.get("max_diameter_mm")))
            .fold(f64::NEG_INFINITY, f64::max);
        values.insert("min_grip_diameter_mm".to_string(), serde_json::json!(min_d));
        values.insert("max_grip_diameter_mm".to_string(), serde_json::json!(max_d));
        return Ok((
            None,
            Vec::new(),
            Some("second_setup_grip_diameter_out_of_range".to_string()),
            values,
        ));
    };
    let (surf_z0, surf_z1) =
        pair_f64(surface.get("z_mm")).ok_or_else(|| ScError::KeyError("z_mm".into()))?;
    let front_gap = val_f64(surface.get("front_gap_mm"), "front_gap_mm")?;
    let seat_z = opt_f64(surface.get("seat_z_mm")).unwrap_or(surf_z1 + front_gap);
    let jaws = soft_jaws(
        surface,
        end_face(features, seat_z),
        limits,
        limit_mm,
        max_rpm,
    )?;
    let Some(jaws) = jaws else {
        return Ok((
            None,
            Vec::new(),
            Some("second_setup_no_grip_surface".to_string()),
            values,
        ));
    };
    let length = val_f64(jaws.get("grip_length_mm"), "grip_length_mm")?;
    let grip_z = if opt_str(surface.get("surface")) == Some("finished_sphere") {
        (surf_z0, surf_z1)
    } else {
        (surf_z1 - length, surf_z1)
    };
    for thread in threads {
        let (Some(a), Some(b)) = (
            opt_f64(thread.get("z_from_mm")),
            opt_f64(thread.get("z_to_mm")),
        ) else {
            continue;
        };
        let (lo, hi) = sort_pair(a, b);
        if opt_str(thread.get("side")) == Some("od") && lo < grip_z.1 - TOL && hi > grip_z.0 + TOL {
            return Ok((
                None,
                Vec::new(),
                Some("second_setup_grip_on_thread".to_string()),
                values,
            ));
        }
    }
    let clamp_force_kn = val_f64(limits.get("clamp_force_kn"), "clamp_force_kn")?;
    let force = clamp_force_kn * 1000.0;
    let contact = opt_f64(surface.get("contact_diameter_mm")).unwrap_or(diameter);
    let jaws_form = opt_str(jaws.get("form")).unwrap_or("");
    let axial_cap = if matches!(jaws_form, "stepped" | "spherical_seat") {
        Value::Null
    } else {
        serde_json::json!(py_round(SOFT_JAW_FRICTION * force, 6))
    };
    let mut capacity = JsonMap::new();
    capacity.insert(
        "clamp_force_kn".to_string(),
        serde_json::json!(clamp_force_kn),
    );
    capacity.insert(
        "jaw_count".to_string(),
        limits.get("jaw_count").cloned().unwrap_or(Value::Null),
    );
    capacity.insert("friction".to_string(), serde_json::json!(SOFT_JAW_FRICTION));
    capacity.insert("safety_factor".to_string(), serde_json::json!(GRIP_SAFETY));
    capacity.insert(
        "torque_capacity_nm".to_string(),
        serde_json::json!(py_round(
            SOFT_JAW_FRICTION * force * contact / 2.0 / 1000.0,
            6
        )),
    );
    capacity.insert("axial_capacity_n".to_string(), axial_cap);

    let mut grip = JsonMap::new();
    grip.insert("diameter_mm".to_string(), serde_json::json!(diameter));
    grip.insert("length_mm".to_string(), serde_json::json!(length));
    grip.insert("jaw_set".to_string(), Value::String("soft".to_string()));
    grip.insert("jaw_kind".to_string(), Value::String(kind));
    grip.insert(
        "available_length_mm".to_string(),
        serde_json::json!(avail_len),
    );
    grip.insert(
        "surface".to_string(),
        Value::String(
            opt_str(surface.get("surface"))
                .unwrap_or("finished_od")
                .to_string(),
        ),
    );
    grip.insert(
        "feature_id".to_string(),
        surface.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    grip.insert("z_mm".to_string(), serde_json::json!([grip_z.0, grip_z.1]));
    grip.insert("soft_jaws".to_string(), Value::Object(jaws));
    grip.insert("capacity".to_string(), Value::Object(capacity));
    let in_jaw_bore = val_truthy(surface.get("in_jaw_bore"));
    if surface.contains_key("clear_diameter_mm") || in_jaw_bore {
        grip.insert(
            "front_gap_mm".to_string(),
            serde_json::json!(py_round(front_gap, 6)),
        );
    }
    if in_jaw_bore {
        grip.insert("part_in_jaw_bore".to_string(), Value::Bool(true));
    }
    if surface.contains_key("contact_diameter_mm") {
        grip.insert(
            "contact_diameter_mm".to_string(),
            serde_json::json!(py_round(contact, 6)),
        );
    }
    Ok((Some(grip), Vec::new(), None, values))
}

// py: lathe_cam/second_setup.py::_min_grip_holding @ b554eb0729ec
pub fn _min_grip_holding(
    limits: &JsonMap<String, Value>,
    surface: &JsonMap<String, Value>,
    threads: &[JsonMap<String, Value>],
    mut missing: Vec<String>,
    mut values: JsonMap<String, Value>,
) -> (
    Option<JsonMap<String, Value>>,
    Vec<String>,
    Option<String>,
    JsonMap<String, Value>,
) {
    let path = opt_str(limits.get("path")).unwrap_or("");
    let in_jaw_bore = val_truthy(surface.get("in_jaw_bore"));
    if in_jaw_bore && val_truthy(surface.get("recessed_pocket")) {
        return (
            None,
            Vec::new(),
            Some("second_setup_no_grip_surface".to_string()),
            values,
        );
    }
    if limits.get("min_grip_length_mm").is_none_or(Value::is_null) {
        missing.push(format!("{path}.min_grip_length_mm"));
    }
    if !missing.is_empty() {
        return (
            None,
            missing,
            Some("second_setup_holding_missing".to_string()),
            values,
        );
    }
    let diameter = opt_f64(surface.get("diameter_mm")).unwrap_or(0.0);
    let soft_ranges: Vec<&JsonMap<String, Value>> = limits
        .get("soft_ranges")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    let kind = soft_ranges.iter().find_map(|r| {
        let lo = opt_f64(r.get("min_diameter_mm"))?;
        let hi = opt_f64(r.get("max_diameter_mm"))?;
        if lo - TOL <= diameter && diameter <= hi + TOL {
            opt_str(r.get("kind")).map(String::from)
        } else {
            None
        }
    });
    let Some(kind) = kind else {
        let min_d = soft_ranges
            .iter()
            .filter_map(|r| opt_f64(r.get("min_diameter_mm")))
            .fold(f64::INFINITY, f64::min);
        let max_d = soft_ranges
            .iter()
            .filter_map(|r| opt_f64(r.get("max_diameter_mm")))
            .fold(f64::NEG_INFINITY, f64::max);
        values.insert("min_grip_diameter_mm".to_string(), serde_json::json!(min_d));
        values.insert("max_grip_diameter_mm".to_string(), serde_json::json!(max_d));
        return (
            None,
            Vec::new(),
            Some("second_setup_grip_diameter_out_of_range".to_string()),
            values,
        );
    };
    let length = opt_f64(limits.get("min_grip_length_mm")).unwrap_or(0.0);
    values.insert("min_grip_length_mm".to_string(), serde_json::json!(length));
    let avail = opt_f64(surface.get("available_length_mm")).unwrap_or(0.0);
    if avail + TOL < length {
        return (
            None,
            Vec::new(),
            Some("second_setup_grip_too_short".to_string()),
            values,
        );
    }
    let (_, surf_z1) = pair_f64(surface.get("z_mm")).unwrap_or((0.0, 0.0));
    let grip_z = (surf_z1 - length, surf_z1);
    for thread in threads {
        let (Some(a), Some(b)) = (
            opt_f64(thread.get("z_from_mm")),
            opt_f64(thread.get("z_to_mm")),
        ) else {
            continue;
        };
        let (lo, hi) = sort_pair(a, b);
        if opt_str(thread.get("side")) == Some("od") && lo < grip_z.1 - TOL && hi > grip_z.0 + TOL {
            return (
                None,
                Vec::new(),
                Some("second_setup_grip_on_thread".to_string()),
                values,
            );
        }
    }
    let mut grip = JsonMap::new();
    grip.insert("diameter_mm".to_string(), serde_json::json!(diameter));
    grip.insert("length_mm".to_string(), serde_json::json!(length));
    grip.insert("jaw_set".to_string(), Value::String("soft".to_string()));
    grip.insert("jaw_kind".to_string(), Value::String(kind));
    grip.insert("available_length_mm".to_string(), serde_json::json!(avail));
    grip.insert(
        "surface".to_string(),
        Value::String("finished_od".to_string()),
    );
    grip.insert(
        "feature_id".to_string(),
        surface.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    grip.insert("z_mm".to_string(), serde_json::json!([grip_z.0, grip_z.1]));
    grip.insert("clamp_force_checked".to_string(), Value::Bool(false));
    if surface.contains_key("clear_diameter_mm") || in_jaw_bore {
        let fg = opt_f64(surface.get("front_gap_mm")).unwrap_or(0.0);
        grip.insert(
            "front_gap_mm".to_string(),
            serde_json::json!(py_round(fg, 6)),
        );
    }
    if in_jaw_bore {
        grip.insert("part_in_jaw_bore".to_string(), Value::Bool(true));
    }
    (Some(grip), Vec::new(), None, values)
}

// py: lathe_cam/second_setup.py::soft_jaws @ bdacc35e8704
pub fn soft_jaws(
    surface: &JsonMap<String, Value>,
    face: Option<(f64, f64)>,
    limits: &JsonMap<String, Value>,
    limit_mm: Option<f64>,
    max_rpm: Option<f64>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let blank = limits
        .get("soft_jaw_blank")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("soft_jaw_blank".into()))?;
    let blank_height = val_f64(blank.get("height_mm"), "height_mm")?;
    let blank_length = val_f64(blank.get("length_mm"), "length_mm")?;
    let blank_material = blank.get("material").cloned().unwrap_or(Value::Null);
    let radius = val_f64(surface.get("diameter_mm"), "diameter_mm")? / 2.0;
    let avail = val_f64(surface.get("available_length_mm"), "available_length_mm")?;
    let mut length = avail
        .min(POCKET_HEIGHT_SHARE * blank_height)
        .min(limit_mm.unwrap_or(f64::INFINITY));
    let mut passes_through_bore = false;
    let through_bore_slide = val_truthy(surface.get("through_bore_slide"));
    if val_truthy(surface.get("in_jaw_bore")) {
        let front_gap = val_f64(surface.get("front_gap_mm"), "front_gap_mm")?;
        let is_sphere = opt_str(surface.get("surface")) == Some("finished_sphere");
        let is_recessed = val_truthy(surface.get("recessed_pocket"));
        let through_bore =
            opt_f64(limits.get("through_bore_mm")).unwrap_or(DEFAULT_THROUGH_BORE_MM);
        let clear_dia = opt_f64(surface.get("clear_diameter_mm")).unwrap_or(2.0 * radius);
        // When a narrower front shank/taper (e.g. MT2 Ø17.78 mm) or a long stepped shaft fits
        // inside both the jaw bore and the chuck/spindle through-bore, it extends through the jaws
        // into the spindle bore rather than bottoming against the jaw blank height.
        passes_through_bore = !is_sphere
            && !is_recessed
            && if through_bore_slide {
                clear_dia.max(2.0 * radius) <= through_bore - THROUGH_BORE_CLEARANCE_MM + TOL
            } else {
                clear_dia < 2.0 * radius - TOL
                    && clear_dia <= through_bore - THROUGH_BORE_CLEARANCE_MM + TOL
            };
        if !passes_through_bore {
            length = length.min(blank_height - front_gap);
        } else if front_gap > blank_height + TOL {
            // Require a physically rigid grip length when a long shank extends through the chuck bore
            // so degenerate 1–2 mm slivers reject and allow flipped-orientation planning.
            let min_rigid = opt_f64(limits.get("min_grip_length_mm"))
                .unwrap_or(5.0)
                .min(POCKET_HEIGHT_SHARE * blank_height)
                .min(5.0);
            if length + TOL < min_rigid {
                return Ok(None);
            }
        }
    }
    if length <= TOL {
        return Ok(None);
    }
    if opt_str(surface.get("surface")) == Some("finished_sphere") {
        let pocket_depth = val_f64(surface.get("pocket_depth_mm"), "pocket_depth_mm")?;
        if pocket_depth > POCKET_HEIGHT_SHARE * blank_height + TOL || length < avail - TOL {
            return Ok(None);
        }
        let contact_dia = val_f64(surface.get("contact_diameter_mm"), "contact_diameter_mm")?;
        let mut jaws = JsonMap::new();
        jaws.insert(
            "form".to_string(),
            Value::String("spherical_seat".to_string()),
        );
        jaws.insert(
            "bore_diameter_mm".to_string(),
            serde_json::json!(py_round(2.0 * radius, 6)),
        );
        jaws.insert(
            "grip_length_mm".to_string(),
            serde_json::json!(py_round(length, 6)),
        );
        jaws.insert(
            "pocket_depth_mm".to_string(),
            serde_json::json!(py_round(pocket_depth, 6)),
        );
        jaws.insert(
            "contact_diameter_mm".to_string(),
            serde_json::json!(py_round(contact_dia, 6)),
        );
        jaws.insert("step".to_string(), Value::Null);
        jaws.insert("material".to_string(), blank_material);
        let mut boring_in = jaws.clone();
        boring_in.insert(
            "grip_length_mm".to_string(),
            serde_json::json!(pocket_depth),
        );
        for (k, v) in jaw_boring(&boring_in, max_rpm)? {
            jaws.insert(k, v);
        }
        return Ok(Some(jaws));
    }
    let mut step: Option<JsonMap<String, Value>> = None;
    if !through_bore_slide {
        if let Some((f0, f1)) = face {
            if f1 > f0 + TOL {
                let mut width = (radius - f0).min(blank_length).min(radius / 2.0);
                if let Some(clear_dia) = opt_f64(surface.get("clear_diameter_mm")) {
                    width = width.min(radius - clear_dia / 2.0 - THREAD_CLEARANCE_MM);
                }
                if width > TOL {
                    let mut s = JsonMap::new();
                    s.insert(
                        "diameter_mm".to_string(),
                        serde_json::json!(py_round(2.0 * (radius - width), 6)),
                    );
                    s.insert(
                        "width_mm".to_string(),
                        serde_json::json!(py_round(width, 6)),
                    );
                    step = Some(s);
                }
            }
        }
    }
    let mut jaws = JsonMap::new();
    jaws.insert(
        "form".to_string(),
        Value::String(if step.is_some() { "stepped" } else { "plain" }.to_string()),
    );
    jaws.insert(
        "bore_diameter_mm".to_string(),
        serde_json::json!(py_round(2.0 * radius, 6)),
    );
    jaws.insert(
        "grip_length_mm".to_string(),
        serde_json::json!(py_round(length, 6)),
    );
    jaws.insert(
        "step".to_string(),
        step.map(Value::Object).unwrap_or(Value::Null),
    );
    jaws.insert("material".to_string(), blank_material);
    if passes_through_bore {
        jaws.insert("through_bore_clearance".to_string(), Value::Bool(true));
    }
    for (k, v) in jaw_boring(&jaws, max_rpm)? {
        jaws.insert(k, v);
    }
    Ok(Some(jaws))
}

fn pair_avg(v: Option<&Value>, key: &str) -> ScResult<f64> {
    let arr = v
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError(key.to_string()))?;
    let sum: f64 = arr.iter().filter_map(|x| opt_f64(Some(x))).sum();
    Ok(sum / 2.0)
}

// py: lathe_cam/second_setup.py::jaw_boring @ a3339bb4444c
pub fn jaw_boring(
    jaws: &JsonMap<String, Value>,
    max_rpm: Option<f64>,
) -> ScResult<JsonMap<String, Value>> {
    let material = jaws
        .get("material")
        .ok_or_else(|| ScError::KeyError("material".into()))?;
    let rough = lookup_cutting_data(material, "id_rough", "carbide")?;
    let finish = lookup_cutting_data(material, "id_finish", "carbide")?;
    let diameter = val_f64(jaws.get("bore_diameter_mm"), "bore_diameter_mm")?;
    let depth = val_f64(jaws.get("grip_length_mm"), "grip_length_mm")?;
    let rough_max_ap = val_f64(rough.get("max_ap_mm"), "max_ap_mm")?;
    let step_width = jaws
        .get("step")
        .and_then(Value::as_object)
        .and_then(|s| opt_f64(s.get("width_mm")));
    let width = step_width.filter(|&w| w != 0.0).unwrap_or(rough_max_ap);
    let rpm = |row: &JsonMap<String, Value>| -> ScResult<f64> {
        let vc_mid = pair_avg(row.get("vc_m_min"), "vc_m_min")?;
        let speed = 1000.0 * vc_mid / (PI * diameter);
        Ok(match max_rpm {
            Some(m) if m != 0.0 => speed.min(m),
            _ => speed,
        })
    };
    let passes = py_ceil(width / rough_max_ap - TOL)?;
    let rough_feed = pair_avg(rough.get("feed_mm_rev"), "feed_mm_rev")?;
    let finish_feed = pair_avg(finish.get("feed_mm_rev"), "feed_mm_rev")?;
    let minutes = (passes as f64) * depth / (rough_feed * rpm(&rough)?)
        + (depth + step_width.unwrap_or(0.0)) / (finish_feed * rpm(&finish)?);
    let mut out = JsonMap::new();
    out.insert("boring_passes".to_string(), serde_json::json!(passes));
    out.insert(
        "boring_s".to_string(),
        serde_json::json!(py_round(60.0 * minutes, 3)),
    );
    Ok(out)
}

// py: lathe_cam/second_setup.py::_cut_forces @ 94a04f858165
pub fn _cut_forces(
    task: &JsonMap<String, Value>,
    tool: Option<&JsonMap<String, Value>>,
    features: &[JsonMap<String, Value>],
    material: &Value,
) -> ScResult<Option<(f64, f64, String)>> {
    let cutting = task.get("cutting").and_then(Value::as_object);
    let feed_v = cutting.and_then(|c| c.get("feed"));
    if !_positive(feed_v) {
        return Ok(None);
    }
    let feed = opt_f64(feed_v).unwrap_or(0.0);
    let kc = specific_cutting_force(material, feed)?;
    let strategy =
        opt_str(task.get("strategy")).ok_or_else(|| ScError::KeyError("strategy".into()))?;
    if matches!(strategy, "drilling" | "pilot_drilling") {
        let dia_v = tool.and_then(|t| call_uploaded_turning_quantity(t, "drill_dia_mm"));
        if !_positive(dia_v.as_ref()) {
            return Ok(None);
        }
        let diameter = opt_f64(dia_v.as_ref()).unwrap_or(0.0);
        let angle_v = tool.and_then(|t| call_uploaded_turning_quantity(t, "point_angle_deg"));
        let angle = opt_f64(angle_v.as_ref())
            .filter(|&a| a != 0.0)
            .unwrap_or(118.0);
        return Ok(Some((
            diameter * diameter * feed * kc / 8000.0,
            0.5 * kc * diameter / 2.0 * feed * (angle / 2.0).to_radians().sin(),
            "drilling".to_string(),
        )));
    }
    let depth_v = cutting.and_then(|c| c.get("radial_step_mm"));
    if matches!(strategy, "tapping" | "g76" | "parting" | "form_knurl") || !_positive(depth_v) {
        return Ok(None);
    }
    let depth = opt_f64(depth_v).unwrap_or(0.0);
    let mut ids = BTreeSet::new();
    if let Some(fid) = opt_str(task.get("feature_id")) {
        ids.insert(fid.to_string());
    }
    if let Some(Value::Array(covered)) = task.get("covered_feature_ids") {
        for c in covered {
            if let Some(s) = c.as_str() {
                ids.insert(s.to_string());
            }
        }
    }
    let mut max_r: Option<f64> = None;
    for f in features {
        if opt_str(f.get("feature_id")).is_some_and(|fid| ids.contains(fid)) {
            for (_, r) in parse_points_zr(f.get("points_zr")) {
                max_r = Some(max_r.map_or(r, |m| m.max(r)));
            }
        }
    }
    let Some(r_max) = max_r else {
        return Ok(None);
    };
    let force = kc * depth * feed;
    Ok(Some((
        force * r_max / 1000.0,
        FEED_FORCE_RATIO * force,
        "turning".to_string(),
    )))
}

// py: lathe_cam/second_setup.py::grip_check @ 880029f6c2ff
pub fn grip_check(
    tasks: &mut [JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    grip: &JsonMap<String, Value>,
    material: &Value,
    tools: &HashMap<String, JsonMap<String, Value>>,
) -> ScResult<(JsonMap<String, Value>, Vec<JsonMap<String, Value>>)> {
    let capacity = grip
        .get("capacity")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("capacity".into()))?;
    let torque_limit =
        val_f64(capacity.get("torque_capacity_nm"), "torque_capacity_nm")? / GRIP_SAFETY;
    let axial_limit = opt_f64(capacity.get("axial_capacity_n")).map(|a| a / GRIP_SAFETY);
    let cd = load_cutting_data()?;
    let floor_depth = val_f64(cd.get("finish_allowance_mm"), "finish_allowance_mm")?;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut refused: Vec<JsonMap<String, Value>> = Vec::new();
    let ratio = |value: f64, limit: Option<f64>| -> f64 {
        match limit {
            None => f64::INFINITY,
            Some(_) if value <= 0.0 => f64::INFINITY,
            Some(lim) => lim / value,
        }
    };
    for (index, task) in tasks.iter_mut().enumerate() {
        let tool = opt_str(task.get("tool_id")).and_then(|id| tools.get(id));
        let Some((mut torque, mut axial, mut model)) = _cut_forces(task, tool, features, material)?
        else {
            continue;
        };
        let before_feed = task
            .get("cutting")
            .and_then(Value::as_object)
            .and_then(|c| opt_f64(c.get("feed")))
            .ok_or_else(|| ScError::KeyError("feed".into()))?;
        let before_depth = task
            .get("cutting")
            .and_then(Value::as_object)
            .and_then(|c| c.get("radial_step_mm"))
            .cloned()
            .unwrap_or(Value::Null);
        let mut before = JsonMap::new();
        before.insert("feed_mm_rev".to_string(), serde_json::json!(before_feed));
        before.insert("depth_mm".to_string(), before_depth.clone());

        let mut need = ratio(torque, Some(torque_limit)).min(ratio(axial, axial_limit));
        if need < 1.0 {
            let group = _group(material)?;
            let mc = cd
                .get("materials")
                .and_then(Value::as_object)
                .and_then(|m| m.get(&group))
                .and_then(Value::as_object)
                .and_then(|g| g.get("specific_cutting_force"))
                .and_then(Value::as_object)
                .and_then(|s| opt_f64(s.get("mc")))
                .ok_or_else(|| ScError::KeyError("mc".into()))?;
            let (low, cur_feed) = {
                let cutting = task
                    .get("cutting")
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError("cutting".into()))?;
                let cf = val_f64(cutting.get("feed"), "feed")?;
                let low_v = cutting
                    .get("cutting_data")
                    .and_then(Value::as_object)
                    .and_then(|d| d.get("feed_mm_rev"))
                    .and_then(Value::as_array)
                    .and_then(|a| opt_f64(a.first()))
                    .unwrap_or(cf);
                (low_v, cf)
            };
            let new_feed = low.max(cur_feed * need.powf(1.0 / (1.0 - mc)));
            if let Some(cutting) = task.get_mut("cutting").and_then(Value::as_object_mut) {
                cutting.insert("feed".to_string(), serde_json::json!(new_feed));
            }
            if let Some((t2, a2, m2)) = _cut_forces(task, tool, features, material)? {
                torque = t2;
                axial = a2;
                model = m2;
            }
            need = ratio(torque, Some(torque_limit)).min(ratio(axial, axial_limit));
            let cur_depth = task
                .get("cutting")
                .and_then(Value::as_object)
                .and_then(|c| opt_f64(c.get("radial_step_mm")));
            if need < 1.0 && model == "turning" && cur_depth.is_some_and(|d| d > floor_depth) {
                let new_depth = floor_depth.max(cur_depth.unwrap() * need);
                if let Some(cutting) = task.get_mut("cutting").and_then(Value::as_object_mut) {
                    cutting.insert("radial_step_mm".to_string(), serde_json::json!(new_depth));
                }
                if let Some((t2, a2, m2)) = _cut_forces(task, tool, features, material)? {
                    torque = t2;
                    axial = a2;
                    model = m2;
                }
                need = ratio(torque, Some(torque_limit)).min(ratio(axial, axial_limit));
            }
            let (vc_opt, ap_opt, final_feed) = {
                let cutting = task
                    .get("cutting")
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError("cutting".into()))?;
                (
                    opt_f64(cutting.get("vc_m_min")).filter(|&v| v != 0.0),
                    opt_f64(cutting.get("radial_step_mm")).filter(|&v| v != 0.0),
                    val_f64(cutting.get("feed"), "feed")?,
                )
            };
            if let (Some(vc), Some(ap)) = (vc_opt, ap_opt) {
                let pkw = cutting_power_kw(material, vc, ap, final_feed)?;
                if let Some(cutting) = task.get_mut("cutting").and_then(Value::as_object_mut) {
                    cutting.insert("cutting_power_kw".to_string(), serde_json::json!(pkw));
                }
            }
            let depth_suffix = if model != "turning" {
                String::new()
            } else {
                let d = task
                    .get("cutting")
                    .and_then(Value::as_object)
                    .and_then(|c| opt_f64(c.get("radial_step_mm")))
                    .unwrap_or(0.0);
                format!(", depth {} mm", fmt_3f(d))
            };
            let note = format!(
                "The soft-jaw grip limits this cut: feed {} mm/rev{}.",
                fmt_3f(final_feed),
                depth_suffix
            );
            let notes_entry = task
                .entry("notes".to_string())
                .or_insert_with(|| Value::Array(Vec::new()));
            if let Some(arr) = notes_entry.as_array_mut() {
                arr.push(Value::String(note));
            }
        }
        let final_feed = task
            .get("cutting")
            .and_then(Value::as_object)
            .and_then(|c| opt_f64(c.get("feed")))
            .unwrap_or(before_feed);
        let final_depth_val = task
            .get("cutting")
            .and_then(Value::as_object)
            .and_then(|c| c.get("radial_step_mm"))
            .cloned()
            .unwrap_or(Value::Null);
        let depth_changed = opt_f64(Some(&final_depth_val)) != opt_f64(Some(&before_depth));
        let reduced = final_feed != before_feed || depth_changed;
        let mut row = JsonMap::new();
        row.insert("task_index".to_string(), serde_json::json!(index));
        row.insert("model".to_string(), Value::String(model));
        row.insert(
            "torque_nm".to_string(),
            serde_json::json!(py_round(torque, 6)),
        );
        row.insert("axial_n".to_string(), serde_json::json!(py_round(axial, 6)));
        row.insert("reduced".to_string(), Value::Bool(reduced));
        row.insert("before".to_string(), Value::Object(before));
        row.insert("feed_mm_rev".to_string(), serde_json::json!(final_feed));
        row.insert("depth_mm".to_string(), final_depth_val);
        if need < 1.0 - 1e-9 {
            refused.push(row.clone());
        }
        rows.push(row);
    }
    let max_torque = rows
        .iter()
        .filter_map(|r| opt_f64(r.get("torque_nm")))
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |m| m.max(v)))
        })
        .unwrap_or(0.0);
    let max_axial = rows
        .iter()
        .filter_map(|r| opt_f64(r.get("axial_n")))
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |m| m.max(v)))
        })
        .unwrap_or(0.0);
    let reduced_cuts = rows
        .iter()
        .filter(|r| r.get("reduced").and_then(Value::as_bool).unwrap_or(false))
        .count();
    let mut report = capacity.clone();
    report.insert(
        "torque_limit_nm".to_string(),
        serde_json::json!(py_round(torque_limit, 6)),
    );
    report.insert(
        "axial_limit_n".to_string(),
        match axial_limit {
            None => Value::Null,
            Some(a) => serde_json::json!(py_round(a, 6)),
        },
    );
    report.insert(
        "max_torque_nm".to_string(),
        serde_json::json!(py_round(max_torque, 6)),
    );
    report.insert(
        "max_axial_n".to_string(),
        serde_json::json!(py_round(max_axial, 6)),
    );
    report.insert("reduced_cuts".to_string(), serde_json::json!(reduced_cuts));
    report.insert(
        "cuts".to_string(),
        Value::Array(rows.into_iter().map(Value::Object).collect()),
    );
    report.insert(
        "basis".to_string(),
        Value::String(
            "S x Mc <= mu x F x r_grip; plain bore: S x Ff <= mu x F; Mc and Ff from kc1, mc"
                .to_string(),
        ),
    );
    Ok((report, refused))
}

// py: lathe_cam/second_setup.py::_group @ ae7254246963
pub fn _group(material: &Value) -> ScResult<String> {
    Ok(material_key(material)?.0)
}

// py: lathe_cam/second_setup.py::missing_times @ b09777ba0772
pub fn missing_times(limits: &JsonMap<String, Value>) -> Vec<String> {
    let path = opt_str(limits.get("path")).unwrap_or("");
    TIME_KEYS
        .iter()
        .filter(|&&key| limits.get(key).is_none_or(Value::is_null))
        .map(|key| format!("{path}.{key}"))
        .collect()
}

// --- coverage --------------------------------------------------------------------------------

// py: lathe_cam/second_setup.py::_segments @ e56901a3b7ea
pub fn _segments(points: &[(f64, f64)]) -> Vec<((f64, f64), (f64, f64))> {
    points.windows(2).map(|w| (w[0], w[1])).collect()
}

// py: lathe_cam/second_setup.py::_overlap @ 7fa3a5f87add
pub fn _overlap(a: ((f64, f64), (f64, f64)), b: ((f64, f64), (f64, f64))) -> bool {
    let ((az0, ar0), (az1, ar1)) = a;
    let dz = az1 - az0;
    let dr = ar1 - ar0;
    let length = sc_py::py_hypot(dz, dr);
    if length < TOL {
        return false;
    }
    for (z, r) in [b.0, b.1] {
        if ((z - az0) * dr - (r - ar0) * dz).abs() / length > 1e-5 {
            return false;
        }
    }
    let ta = (0.0_f64, 1.0_f64);
    let raw_tb = sort_pair(
        (b.0 .0 - az0) * dz + (b.0 .1 - ar0) * dr,
        (b.1 .0 - az0) * dz + (b.1 .1 - ar0) * dr,
    );
    let tb = (raw_tb.0 / length / length, raw_tb.1 / length / length);
    ta.1.min(tb.1) - ta.0.max(tb.0) > 1e-6
}

// py: lathe_cam/second_setup.py::shares_surface @ a12227c805b7
pub fn shares_surface(points: &[(f64, f64)], other: &[(f64, f64)]) -> bool {
    let segs_a = _segments(points);
    let segs_b = _segments(other);
    segs_a
        .iter()
        .any(|&a| segs_b.iter().any(|&b| _overlap(a, b)))
}

// py: lathe_cam/second_setup.py::flip_regions @ fc989f74a255
pub fn flip_regions(regions: &JsonMap<String, Value>, length: f64) -> JsonMap<String, Value> {
    let mut loops_out = Vec::new();
    if let Some(Value::Array(loops)) = regions.get("loops") {
        for lp in loops {
            let Some(lp_obj) = lp.as_object() else {
                continue;
            };
            let mut edges_out = Vec::new();
            if let Some(Value::Array(edges)) = lp_obj.get("edges") {
                for edge in edges {
                    let Some(edge_obj) = edge.as_object() else {
                        continue;
                    };
                    let mut flipped = edge_obj.clone();
                    let pts = parse_points_zr(edge_obj.get("points_zr"));
                    flipped.insert(
                        "points_zr".to_string(),
                        points_to_val(&flip_points(&pts, length)),
                    );
                    if let Some(c) = pair_f64(edge_obj.get("center_zr_mm")) {
                        let fc = flip_points(&[c], length)[0];
                        flipped.insert("center_zr_mm".to_string(), serde_json::json!([fc.0, fc.1]));
                    }
                    if let Some(sw) = opt_f64(edge_obj.get("sweep_rad")) {
                        flipped.insert("sweep_rad".to_string(), serde_json::json!(-sw));
                    }
                    edges_out.push(Value::Object(flipped));
                }
            }
            let mut lp_copy = lp_obj.clone();
            lp_copy.insert("edges".to_string(), Value::Array(edges_out));
            loops_out.push(Value::Object(lp_copy));
        }
    }
    let mut out = JsonMap::new();
    out.insert("loops".to_string(), Value::Array(loops_out));
    out
}

// py: lathe_cam/second_setup.py::with_residuals @ c3844c7ec9f9
pub fn with_residuals(
    regions: &JsonMap<String, Value>,
    residuals: &[Vec<Edge>],
) -> ScResult<JsonMap<String, Value>> {
    let loops_data: Vec<JsonMap<String, Value>> = regions
        .get("loops")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("loops".into()))?
        .iter()
        .filter_map(|v| v.as_object().cloned())
        .collect();
    let mut loops = from_section(&loops_data)?;
    for lp in residuals {
        loops = _result(boolean("fuse", &loops, std::slice::from_ref(lp))?, true);
    }
    let loops_out: Vec<Value> = loops
        .into_iter()
        .map(|lp| {
            let edges: Vec<Value> = lp
                .into_iter()
                .map(|e| {
                    let mut m = JsonMap::new();
                    m.insert("kind".to_string(), Value::String(e.kind));
                    m.insert(
                        "points_zr".to_string(),
                        serde_json::json!([[e.a.0, e.a.1], [e.b.0, e.b.1]]),
                    );
                    m.insert(
                        "center_zr_mm".to_string(),
                        match e.c {
                            None => Value::Null,
                            Some((cz, cr)) => serde_json::json!([cz, cr]),
                        },
                    );
                    m.insert(
                        "radius_mm".to_string(),
                        e.radius
                            .map(|r| serde_json::json!(r))
                            .unwrap_or(Value::Null),
                    );
                    m.insert(
                        "sweep_rad".to_string(),
                        e.sweep.map(|s| serde_json::json!(s)).unwrap_or(Value::Null),
                    );
                    m.insert(
                        "face_ids".to_string(),
                        Value::Array(
                            e.face_ids
                                .into_iter()
                                .map(|id| serde_json::json!(id))
                                .collect(),
                        ),
                    );
                    Value::Object(m)
                })
                .collect();
            let mut lp_map = JsonMap::new();
            lp_map.insert("edges".to_string(), Value::Array(edges));
            Value::Object(lp_map)
        })
        .collect();
    let mut out = JsonMap::new();
    out.insert("loops".to_string(), Value::Array(loops_out));
    Ok(out)
}

// py: lathe_cam/second_setup.py::corner_residuals @ fbefac4b52b0
pub fn corner_residuals(
    specs: &[JsonMap<String, Value>],
    tools: &HashMap<String, ToolContract>,
) -> ScResult<Vec<Vec<Edge>>> {
    let mut loops = Vec::new();
    for spec in specs {
        let tool_id =
            opt_str(spec.get("tool_id")).ok_or_else(|| ScError::KeyError("tool_id".into()))?;
        let tool = tools
            .get(tool_id)
            .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;
        let body = _tool_body(spec, &cutting_polygon(tool)?);
        let region = parse_points_zr(spec.get("region_polygon_zr"));
        loops.extend(boolean(
            "cut",
            &polygon(&region, &[]),
            &polygon(&body, &[]),
        )?);
    }
    Ok(loops)
}

// py: lathe_cam/second_setup.py::held_residuals @ d48a9af5503a
pub fn held_residuals(loops: &[Vec<Edge>], stock: &TopoDS_Shape) -> Vec<Vec<Edge>> {
    let mut geom = StepGeometry::new(PathBuf::new(), String::new());
    geom.source_sha256 = Some("setup_1_stock".to_string());
    geom.body_count = 1;
    geom.shape = Some(OpaqueShape(Arc::new(stock.clone())));
    let section = match base_section(&geom) {
        Ok(s) => s,
        Err(_) => return loops.to_vec(),
    };
    let mut held = Vec::new();
    for lp in loops {
        let common = match boolean("common", &section, std::slice::from_ref(lp)) {
            Ok(res) => Some(_result(res, true)),
            Err(ScError::Custom { kind, .. }) if kind == "Unsupported" => None,
            Err(_) => Some(Vec::new()),
        };
        let keep = match common {
            None => true,
            Some(ref cs) => cs.iter().map(|c| signed_area(c).abs()).sum::<f64>() > 1e-9,
        };
        if keep {
            held.push(lp.clone());
        }
    }
    held
}

// py: lathe_cam/second_setup.py::flip_edge_loops @ d2bf9f7bcb60
pub fn flip_edge_loops(loops: &[Vec<Edge>], length: f64) -> Vec<Vec<Edge>> {
    let point = |p: (f64, f64)| -> (f64, f64) { (-p.0 - length, p.1) };
    loops
        .iter()
        .map(|lp| {
            lp.iter()
                .map(|e| Edge {
                    kind: e.kind.clone(),
                    a: point(e.a),
                    b: point(e.b),
                    c: e.c.map(point),
                    radius: e.radius,
                    sweep: e.sweep.map(|s| -s),
                    face_ids: e.face_ids.clone(),
                    axis: e.axis,
                })
                .collect()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::v1_engine::part_07::{_step_bytes, run_v1_job};

    fn default_test_limits() -> JsonMap<String, Value> {
        let req: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "machine": {
                "envelope": { "bar_capacity_mm": 65.0 },
                "chuck": {
                    "clamp_force_kn": 35.0,
                    "min_grip_length_mm": 10.0,
                    "jaw_count": 3,
                    "reclamp_s": 45.0,
                    "work_zero_s": 30.0,
                    "jaw_sets": ["hard", "soft"],
                    "soft_jaw_blank": {
                        "height_mm": 40.0,
                        "length_mm": 80.0,
                        "material": "mild_steel"
                    },
                    "grip_ranges": [
                        { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                        { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                        { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                    ]
                }
            }
        }))
        .unwrap();
        settings(&req).expect("settings")
    }

    fn lathe_request_for_material(family: &str, grade: &str, iso: &str) -> JsonMap<String, Value> {
        serde_json::from_value(serde_json::json!({
            "routing": { "family": "turn_mill" },
            "client_ref": { "purpose": "quote" },
            "stock": {
                "form": "round_bar",
                "available_diameters_mm": [20.0, 25.0, 32.0, 40.0, 50.0, 63.0, 65.0, 75.0, 80.0, 100.0]
            },
            "material": {
                "family": family,
                "grade": grade,
                "name": grade,
                "iso_group": iso
            },
            "machine": {
                "controller": "syntec_22ta",
                "nc_dialect": "syntec_22ta_lathe",
                "max_spindle_rpm": 3500,
                "turret": { "insert_change_s": 120.0 },
                "chuck": {
                    "clamp_force_kn": 35.0,
                    "min_grip_length_mm": 10.0,
                    "jaw_count": 3,
                    "reclamp_s": 45.0,
                    "work_zero_s": 30.0,
                    "jaw_sets": ["hard", "soft"],
                    "soft_jaw_blank": {
                        "height_mm": 40.0,
                        "length_mm": 80.0,
                        "material": "mild_steel"
                    },
                    "grip_ranges": [
                        { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                        { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                        { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                    ]
                },
                "tailstock": {
                    "present": true,
                    "max_slenderness_chuck_only": 3.5,
                    "max_slenderness_with_tailstock": 15.0,
                    "centre_body_diameter_mm": 40.0,
                    "centre_point_length_mm": 28.0,
                    "tailstock_stop_s": 30.0,
                    "centre_type": "live"
                }
            },
            "machines": {
                "saws": [{
                    "id": "supplier-cut-to-length",
                    "method": "saw",
                    "max_bar_diameter_mm": 1000.0,
                    "kerf_mm": 3.0,
                    "cut_accuracy_mm": 1.0,
                    "min_slice_mm": 10.0,
                    "materials": ["steel", "alloy_steel", "tool_steel", "stainless_steel", "aluminum", "brass"],
                    "cut_rate_mm2_min": 1000.0
                }]
            },
            "options": {
                "plan_only": false,
                "optimize": { "enabled": false },
                "procurable_tools": true,
                "standard_thread_profiles": true
            }
        }))
        .unwrap()
    }

    fn write_revolved_step(tag: &str, section: &[(f64, f64)]) -> (crate::v1_engine::TempDirGuard, String) {
        let dir = crate::v1_engine::temp_dir_guard(tag).expect("temp_dir_guard");
        let shape = _revolved(section).expect("revolve synthetic section");
        let bytes = _step_bytes(&shape).expect("export synthetic STEP");
        let path = dir.path().join(format!("{tag}.step"));
        std::fs::write(&path, bytes).expect("write synthetic STEP");
        (dir, path.to_string_lossy().to_string())
    }

    fn feat(val: Value) -> JsonMap<String, Value> {
        val.as_object().unwrap().clone()
    }

    #[test]
    fn grip_surface_and_soft_jaws_accept_mt2_taper_plus_cylindrical_pad() {
        let limits = default_test_limits();
        // PT-008869 cover_pad: MT2 taper (Z=0..-64, Ø14.5..Ø17.78) + Ø60 pad (Z=-64..-84)
        let features = vec![
            feat(serde_json::json!({
                "feature_id": "f_front", "kind": "face", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[0.0, 0.0], [0.0, 7.25]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_mt2", "kind": "cone", "side": "od",
                "capability": "turning_profile", "points_zr": [[0.0, 7.25], [-64.0, 8.89]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_wall", "kind": "shoulder", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[-64.0, 8.89], [-64.0, 30.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_pad", "kind": "cylinder", "side": "od",
                "capability": "turning_profile", "points_zr": [[-64.0, 30.0], [-84.0, 30.0]]
            })),
        ];

        let surf = grip_surface(&features, &[]).expect("should find Ø60 pad behind MT2 taper");
        assert_eq!(opt_str(surf.get("feature_id")), Some("f_pad"));
        assert!((opt_f64(surf.get("diameter_mm")).unwrap() - 60.0).abs() < 1e-6);

        let (grip_opt, missing, reason, _vals) =
            holding(&limits, &features, &[], None, Some(3500.0), None).expect("holding");
        assert!(missing.is_empty(), "unexpected missing: {missing:?}");
        assert!(reason.is_none(), "unexpected reason: {reason:?}");
        let grip = grip_opt.expect("expected valid soft-jaw grip on Ø60 pad");
        assert_eq!(opt_str(grip.get("feature_id")), Some("f_pad"));
        assert_eq!(
            grip.get("soft_jaws")
                .and_then(Value::as_object)
                .and_then(|j| j.get("through_bore_clearance"))
                .and_then(Value::as_bool),
            Some(true),
            "MT2 shank should clear through chuck bore"
        );

        // Also check flipped orientation (Ø31 pad at front Z=0..-15, MT2 at back Z=-15..-79 like PT-008881)
        let flipped_features = vec![
            feat(serde_json::json!({
                "feature_id": "f_pad", "kind": "cylinder", "side": "od",
                "capability": "turning_profile", "points_zr": [[0.0, 15.5], [-15.0, 15.5]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_wall", "kind": "shoulder", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[-15.0, 15.5], [-15.0, 8.89]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_mt2", "kind": "cone", "side": "od",
                "capability": "turning_profile", "points_zr": [[-15.0, 8.89], [-79.0, 7.25]]
            })),
        ];
        let zone = back_stepped_od_zone(&flipped_features)
            .expect("should detect back-facing MT2 zone behind Ø31 front pad");
        assert_eq!(opt_str(zone.get("kind")), Some(OUTSIDE));
        assert!((opt_f64(zone.get("fill_radius_mm")).unwrap() - 15.5).abs() < 1e-6);
    }

    #[test]
    fn holding_uses_id_soft_jaws_on_wide_roller_with_concentric_bore() {
        let limits = default_test_limits();
        // PT-008870 cover_roller: Ø60x20 ring with Ø32 concentric bore and tapered/crowned OD (no flat OD cylinder)
        let features = vec![
            feat(serde_json::json!({
                "feature_id": "f_front", "kind": "face", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[0.0, 16.0], [0.0, 26.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_taper1", "kind": "cone", "side": "od",
                "capability": "turning_profile", "points_zr": [[0.0, 26.0], [-10.0, 30.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_taper2", "kind": "cone", "side": "od",
                "capability": "turning_profile", "points_zr": [[-10.0, 30.0], [-20.0, 26.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_back", "kind": "face", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[-20.0, 26.0], [-20.0, 16.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_bore32", "kind": "bore", "side": "id",
                "openings": [-1, 1], "diameter_min_mm": 32.0,
                "points_zr": [[0.0, 16.0], [-20.0, 16.0]]
            })),
        ];

        let (grip_opt, missing, reason, _vals) =
            holding(&limits, &features, &[], None, Some(3500.0), None).expect("holding");
        assert!(missing.is_empty());
        assert!(reason.is_none(), "unexpected reason: {reason:?}");
        let grip = grip_opt.expect("expected ID soft-jaw grip on Ø32 bore");
        assert_eq!(opt_str(grip.get("surface")), Some("finished_bore"));
        assert_eq!(opt_str(grip.get("grip_mode")), Some("id"));
        assert!((opt_f64(grip.get("diameter_mm")).unwrap() - 32.0).abs() < 1e-6);
        assert_eq!(
            grip.get("soft_jaws")
                .and_then(Value::as_object)
                .and_then(|j| j.get("form"))
                .and_then(Value::as_str),
            Some("id_stepped")
        );

        // Verify a tiny Ø10 bore STILL honestly refuses ID soft jaws and reports mandrel missing
        let tiny_bore_features = vec![
            feat(serde_json::json!({
                "feature_id": "f_taper1", "kind": "cone", "side": "od",
                "capability": "turning_profile", "points_zr": [[0.0, 10.0], [-20.0, 14.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_bore10", "kind": "bore", "side": "id",
                "openings": [-1, 1], "diameter_min_mm": 10.0,
                "points_zr": [[0.0, 5.0], [-20.0, 5.0]]
            })),
        ];
        let (tiny_grip, _, tiny_reason, tiny_vals) =
            holding(&limits, &tiny_bore_features, &[], None, Some(3500.0), None).expect("holding");
        assert!(tiny_grip.is_none(), "Ø10 bore is too small for 3-jaw ID soft jaws");
        assert_eq!(tiny_reason.as_deref(), Some("second_setup_no_grip_surface"));
        let tried = tiny_vals
            .get("holding_surfaces")
            .and_then(Value::as_array)
            .unwrap();
        assert!(tried
            .iter()
            .any(|e| opt_str(e.get("reason")) == Some("second_setup_no_mandrel_data")));
    }

    #[test]
    fn outside_zone_allows_relief_groove_inside_back_recess() {
        // Back-end cup/recess (Z=-30..-10) with an inner relief groove at Z=-14..-12
        let features = vec![
            feat(serde_json::json!({
                "feature_id": "f_front", "kind": "face", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[0.0, 0.0], [0.0, 25.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_od", "kind": "cylinder", "side": "od",
                "capability": "turning_profile", "points_zr": [[0.0, 25.0], [-30.0, 25.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_rim", "kind": "face", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[-30.0, 25.0], [-30.0, 18.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_cup_wall", "kind": "cylinder", "side": "id",
                "capability": "turning_profile", "points_zr": [[-30.0, 18.0], [-14.0, 18.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_relief", "kind": "groove", "side": "id",
                "capability": "turning_profile", "z0_mm": -14.0, "z1_mm": -12.0,
                "points_zr": [[-14.0, 18.0], [-14.0, 20.0], [-12.0, 20.0], [-12.0, 18.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_cup_back", "kind": "cylinder", "side": "id",
                "capability": "turning_profile", "points_zr": [[-12.0, 18.0], [-10.0, 18.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_cup_floor", "kind": "face", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[-10.0, 18.0], [-10.0, 8.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_hub", "kind": "cylinder", "side": "od",
                "capability": "turning_profile", "points_zr": [[-10.0, 8.0], [-30.0, 8.0]]
            })),
            feat(serde_json::json!({
                "feature_id": "f_hub_end", "kind": "face", "side": "radial_wall",
                "capability": "turning_profile", "points_zr": [[-30.0, 8.0], [-30.0, 0.0]]
            })),
        ];
        let zone = outside_zone(&features).expect("groove inside back recess should not reject outside_zone");
        assert_eq!(opt_str(zone.get("kind")), Some(OUTSIDE));
    }

    #[test]
    fn end_to_end_second_setup_cover_pad_mt2_and_60mm_pad() {
        crate::init_runtime_hooks();
        // PT-008869 cover_pad: 4140 steel, MT2 taper (Ø14.5 -> Ø17.78, 64 mm) + Ø60x20 mm pad
        let section = vec![
            (0.0, 0.0),
            (0.0, 7.25),
            (-64.0, 8.89),
            (-64.0, 30.0),
            (-84.0, 30.0),
            (-84.0, 0.0),
        ];
        let (_dir, step_path) = write_revolved_step("pt008869_cover_pad", &section);
        let req = lathe_request_for_material("alloy_steel", "4140", "P");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-008869 cover_pad failed: verdict={verdict}, blockers={blockers}"
        );
    }

    #[test]
    fn end_to_end_second_setup_stop_cup_pad_mt2_and_31mm_pad() {
        crate::init_runtime_hooks();
        // PT-008881 stop_cup_pad: 4140 steel, MT2 taper (Ø14.5 -> Ø17.78, 64 mm) + Ø31x18 mm pad with back cup bore Ø20x6
        let section = vec![
            (0.0, 0.0),
            (0.0, 7.25),
            (-64.0, 8.89),
            (-64.0, 15.5),
            (-82.0, 15.5),
            (-82.0, 10.0),
            (-76.0, 10.0),
            (-76.0, 0.0),
        ];
        let (_dir, step_path) = write_revolved_step("pt008881_stop_cup_pad", &section);
        let req = lathe_request_for_material("alloy_steel", "4140", "P");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-008881 stop_cup_pad failed: verdict={verdict}, blockers={blockers}"
        );
    }

    #[test]
    fn end_to_end_second_setup_cover_roller_60x20_id_chucking() {
        crate::init_runtime_hooks();
        // PT-008870 cover_roller: D2 tool steel, Ø60x20 roller with Ø32 concentric bore and tapered nose flanks
        let section = vec![
            (0.0, 16.0),
            (0.0, 26.0),
            (-10.0, 30.0),
            (-20.0, 26.0),
            (-20.0, 16.0),
        ];
        let (_dir, step_path) = write_revolved_step("pt008870_cover_roller", &section);
        let req = lathe_request_for_material("tool_steel", "D2", "P");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-008870 cover_roller failed: verdict={verdict}, blockers={blockers}"
        );
    }

    #[test]
    fn end_to_end_second_setup_relief_inner_knife_stepped_punch() {
        crate::init_runtime_hooks();
        // PT-009005 relief_inner_knife: stepped cylindrical punch (Ø32 flange + Ø22 body + Ø14 nose)
        let section = vec![
            (0.0, 0.0),
            (0.0, 7.0),
            (-14.0, 7.0),
            (-14.0, 11.0),
            (-42.0, 11.0),
            (-42.0, 16.0),
            (-52.0, 16.0),
            (-52.0, 10.0),
            (-64.0, 10.0),
            (-64.0, 0.0),
        ];
        let (_dir, step_path) = write_revolved_step("pt009005_relief_inner_knife", &section);
        let req = lathe_request_for_material("stainless_steel", "440B", "M");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-009005 relief_inner_knife failed: verdict={verdict}, blockers={blockers}"
        );
    }

    #[test]
    fn end_to_end_issue_2320_draw_rod_split_through_bore_and_precision_guard() {
        crate::init_runtime_hooks();
        // #2320 PT-013105 draw_rod: 304 SS, Ø11.7 × 105.4 mm rod with Ø5.0 × 105.4 mm straight through bore
        let section = vec![
            (0.0, 2.5),
            (0.0, 5.85),
            (-105.4, 5.85),
            (-105.4, 2.5),
        ];
        let (_dir, step_path) = write_revolved_step("pt013105_draw_rod", &section);
        let req = lathe_request_for_material("stainless_steel", "304", "M");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-013105 draw_rod (standard) failed: verdict={verdict}, blockers={blockers}"
        );
        let setups = res.get("setups").and_then(Value::as_array).map(|a| a.len()).unwrap_or(0);
        assert_eq!(
            setups, 2,
            "PT-013105 draw_rod must split deep Ø5×105.4 through bore across Op1 + Op2, got {setups} setups"
        );

        // Guard: precision (H7 reamed) through-bore must NOT be silently split across two setups.
        let mut prec_req = lathe_request_for_material("stainless_steel", "304", "M");
        prec_req.insert(
            "tolerance_grade".to_string(),
            Value::String("precision".to_string()),
        );
        let prec_res = run_v1_job(&step_path, &prec_req, None, None, None, None);
        let prec_verdict = prec_res.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_ne!(
            prec_verdict, "verified",
            "H7 precision deep through-bore must NOT silently split into two-sided drilling"
        );

        // Guard: tiny deep bore (Ø1.5 × 80 mm) where no drill reaches half-depth + overlap
        // must NOT split and must stay blocked.
        let tiny_section = vec![
            (0.0, 0.75),
            (0.0, 5.0),
            (-80.0, 5.0),
            (-80.0, 0.75),
        ];
        let (_tiny_dir, tiny_step) = write_revolved_step("tiny_deep_through_bore", &tiny_section);
        let tiny_res = run_v1_job(&tiny_step, &req, None, None, None, None);
        let tiny_verdict = tiny_res.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_ne!(
            tiny_verdict, "verified",
            "Tiny Ø1.5×80 mm through-bore exceeding half-depth reach must NOT split"
        );
    }

    #[test]
    fn end_to_end_issue_2321_thread_guard_internal_bore_to_cone_junction() {
        crate::init_runtime_hooks();
        // #2321 PT-013120 thread_guard: 304 SS, Ø21.9 × 0.8 mm bore -> 0.5 mm 48° internal cone -> Ø21.455 bore
        let section = vec![
            (0.0, 10.95),
            (0.0, 14.0),
            (-16.0, 14.0),
            (-16.0, 10.7275),
            (-1.3, 10.7275),
            (-0.8, 10.95),
        ];
        let (_dir, step_path) = write_revolved_step("pt013120_thread_guard", &section);
        let req = lathe_request_for_material("stainless_steel", "304", "M");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-013120 thread_guard bore-to-48deg-cone failed: verdict={verdict}, blockers={blockers}"
        );

        // Also test stepped bore with Ø14 throat forcing bore_carbide_d10 (R0.4) to cut the exact
        // Ø21.9 × 0.8 mm -> 0.5 mm 48° cone -> Ø21.455 junction without gouge.
        let section_d10 = vec![
            (0.0, 10.95),
            (0.0, 14.0),
            (-20.0, 14.0),
            (-20.0, 7.0),
            (-10.0, 7.0),
            (-10.0, 10.7275),
            (-1.3, 10.7275),
            (-0.8, 10.95),
        ];
        let (_dir2, step_path2) = write_revolved_step("pt013120_thread_guard_d10", &section_d10);
        let res2 = run_v1_job(&step_path2, &req, None, None, None, None);
        let verdict2 = res2.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers2 = res2.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict2, "verified",
            "PT-013120 thread_guard (d10 bar) failed: verdict={verdict2}, blockers={blockers2}"
        );
        let ops2 = res2.get("operations").map(|v| v.to_string()).unwrap_or_default();
        assert!(
            ops2.contains("bore_carbide_d10"),
            "Expected bore_carbide_d10 on Ø14 throat variant, got: {ops2}"
        );
    }

    #[test]
    fn end_to_end_issue_2322_partition_plug_pom_face_oring_groove() {
        crate::init_runtime_hooks();
        // #2322 PT-013166 partition_plug: POM-C, Ø55 flange with Ø31.9×3.3 mm spigot and
        // 2.4257 × 1.2954 mm face O-ring groove on -Z at Ø41.0–45.8514 mm
        let r_in = 20.5;
        let r_out = 20.5 + 2.4257;
        let depth = 1.2954;
        let flange_back = -17.7;
        let spigot_back = -21.0;
        let section = vec![
            (0.0, 0.0),
            (0.0, 13.856),
            (-8.0, 13.856),
            (-8.0, 27.5),
            (flange_back, 27.5),
            (flange_back, r_out),
            (flange_back + depth, r_out),
            (flange_back + depth, r_in),
            (flange_back, r_in),
            (flange_back, 15.95),
            (spigot_back, 15.95),
            (spigot_back, 0.0),
        ];
        let (_dir, step_path) = write_revolved_step("pt013166_partition_plug", &section);
        let mut req = lathe_request_for_material("plastic", "POM-C", "O");
        if let Some(saws) = req
            .get_mut("machines")
            .and_then(Value::as_object_mut)
            .and_then(|m| m.get_mut("saws"))
            .and_then(Value::as_array_mut)
        {
            if let Some(saw0) = saws.first_mut().and_then(Value::as_object_mut) {
                if let Some(mats) = saw0.get_mut("materials").and_then(Value::as_array_mut) {
                    mats.push(Value::String("plastic".to_string()));
                }
            }
        }
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-013166 partition_plug POM-C face O-ring groove failed: verdict={verdict}, blockers={blockers}"
        );
        let ops_str = res.get("operations").map(|v| v.to_string()).unwrap_or_default();
        assert!(
            ops_str.contains("groove_face_w2_d40_60"),
            "Expected 2 mm procurable face groover groove_face_w2_d40_60 in operations, got: {ops_str}"
        );

        // Verify non-ferrous brass (C36000 / ISO N) also matches the 2 mm face groover.
        let brass_row = crate::procurable_tools::catalogue_rows_ref()
            .iter()
            .find(|r| opt_str(r.get("assembly_id")) == Some("groove_face_w2_d40_60"))
            .expect("groove_face_w2_d40_60 must exist in procurable_tools.json");
        let brass_mat = serde_json::json!({"family": "non_ferrous", "grade": "C36000", "iso_group": "N"});
        assert!(
            crate::material_classes::materials_match(brass_row, &brass_mat),
            "groove_face_w2_d40_60 must support non_ferrous brass/bronze"
        );
    }

    #[test]
    fn end_to_end_issue_2325_accepted_r02_concave_fillet_adjacent_back_taper_and_shoulder() {
        crate::init_runtime_hooks();
        // Anonymized synthetic stepped turning shaft with a 45° back-taper -> R0.2 concave fillet
        // -> Ø12 neck -> R0.2 concave shoulder fillet -> Ø30 collar -> front taper (modeled in Op2
        // orientation with R0.2 concave fillets on the flipped side).
        use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
        use sc_occ::BRepBuilderAPI::{
            BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
        };
        use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
        use sc_occ::GC::GC_MakeArcOfCircle;

        let pnt = |z: f64, r: f64| gp_Pnt::new(0.0, r, z);
        let add_line = |wire: &mut BRepBuilderAPI_MakeWire, a: (f64, f64), b: (f64, f64)| {
            let e = BRepBuilderAPI_MakeEdge::from_pnts(&pnt(a.0, a.1), &pnt(b.0, b.1))
                .expect("make line edge")
                .Edge()
                .expect("edge");
            wire.Add(&e).expect("add line edge");
        };
        let add_arc = |wire: &mut BRepBuilderAPI_MakeWire,
                       a: (f64, f64),
                       m: (f64, f64),
                       b: (f64, f64)| {
            let curve = GC_MakeArcOfCircle::from_3pnts(&pnt(a.0, a.1), &pnt(m.0, m.1), &pnt(b.0, b.1))
                .expect("make arc curve")
                .Value()
                .expect("arc value");
            let e = BRepBuilderAPI_MakeEdge::from_curve(&curve)
                .expect("make arc edge")
                .Edge()
                .expect("edge");
            wire.Add(&e).expect("add arc edge");
        };

        let s2 = std::f64::consts::SQRT_2;
        let t2 = 0.2 * (s2 - 1.0); // 0.2 * tan(22.5°) = 0.082843
        // Arc 1 (R0.4 concave fillet at Z=-55 between taper and Ø30 collar)
        let taper_slope: f64 = 1.0 / (2.0 * 19.922);
        let alpha = taper_slope.atan();
        let r_collar_taper = 8.89;
        let r_tip = r_collar_taper - 55.0 * taper_slope;
        let c_taper_z = -54.6;
        let c_taper_r = r_collar_taper + 0.4 * (1.0 - alpha.sin()) / alpha.cos();
        let a1_start = (
            c_taper_z - 0.4 * alpha.sin(),
            c_taper_r - 0.4 * alpha.cos(),
        );
        let a1_end = (-55.0, c_taper_r);
        let mid1_ang = ((-std::f64::consts::FRAC_PI_2 - alpha) + (-std::f64::consts::PI)) / 2.0;
        let a1_mid = (
            c_taper_z + 0.4 * mid1_ang.cos(),
            c_taper_r + 0.4 * mid1_ang.sin(),
        );

        // Arc 2 (R0.2 concave shoulder fillet at Z=-67 between Ø30 collar and Ø12 neck)
        let a2_start = (-67.0, 6.2);
        let a2_end = (-67.2, 6.0);
        let a2_mid = (
            -67.2 + 0.2 * (std::f64::consts::FRAC_PI_4).cos(),
            6.2 - 0.2 * (std::f64::consts::FRAC_PI_4).sin(),
        );

        // Arc 3 (R0.2 concave fillet at Z=-106 between Ø12 neck and 45° back-taper to Ø18 boss)
        let c3 = (-106.0 + t2, 6.2);
        let a3_start = (-106.0 + t2, 6.0);
        let a3_end = (-106.0 - t2 / s2, 6.0 + t2 / s2);
        let mid3_ang = (-std::f64::consts::FRAC_PI_2 - 3.0 * std::f64::consts::FRAC_PI_4) / 2.0;
        let a3_mid = (c3.0 + 0.2 * mid3_ang.cos(), c3.1 + 0.2 * mid3_ang.sin());

        let mut wire = BRepBuilderAPI_MakeWire::new();
        add_line(&mut wire, (0.0, 0.0), (0.0, r_tip));
        add_line(&mut wire, (0.0, r_tip), a1_start);
        add_arc(&mut wire, a1_start, a1_mid, a1_end);
        add_line(&mut wire, a1_end, (-55.0, 15.0));
        add_line(&mut wire, (-55.0, 15.0), (-67.0, 15.0));
        add_line(&mut wire, (-67.0, 15.0), a2_start);
        add_arc(&mut wire, a2_start, a2_mid, a2_end);
        add_line(&mut wire, a2_end, a3_start);
        add_arc(&mut wire, a3_start, a3_mid, a3_end);
        add_line(&mut wire, a3_end, (-109.0, 9.0));
        add_line(&mut wire, (-109.0, 9.0), (-111.5, 9.0));
        add_line(&mut wire, (-111.5, 9.0), (-112.0, 8.5));
        add_line(&mut wire, (-112.0, 8.5), (-112.0, 0.0));
        add_line(&mut wire, (-112.0, 0.0), (0.0, 0.0));

        let face = BRepBuilderAPI_MakeFace::from_wire(&wire.Wire().expect("wire"), true)
            .expect("make face")
            .Face()
            .expect("face");
        let axis = gp_Ax1::new(
            &gp_Pnt::new(0.0, 0.0, 0.0),
            &gp_Dir::new(0.0, 0.0, 1.0).expect("dir"),
        );
        let shape = BRepPrimAPI_MakeRevol::new(&face, &axis, 2.0 * PI, false)
            .expect("revolve synthetic back-taper shaft")
            .Shape()
            .expect("shape");

        let dir = crate::v1_engine::temp_dir_guard("issue_2325_r02_concave_fillet")
            .expect("temp_dir_guard");
        let bytes = _step_bytes(&shape).expect("export STEP");
        let step_path = dir.path().join("synthetic_back_taper_r02_fillet.step");
        std::fs::write(&step_path, bytes).expect("write STEP");
        let step_str = step_path.to_string_lossy().to_string();

        // 1. Default (standard allowance, owned R0.4 VBMT160404 in Tier 1, no owned R0.2):
        //    accepts R0.4 on both R0.2 concave fillets AND stops adjacent back-taper / neck /
        //    shoulder passes cleanly at the shifted R0.4 tangents with zero collisions and zero
        //    uncut volume.
        let mut req = lathe_request_for_material("alloy_steel", "4140", "P");
        req.insert(
            "tooling".to_string(),
            serde_json::json!({
                "stations": [
                    {
                        "role": "od_rough",
                        "tool_key": "od_rough_cnmg_steel",
                        "assembly_id": "od_rough_cnmg_steel",
                        "holder_iso": "MCBNR 2525",
                        "insert_iso": "CNMG120408",
                        "hand": "R",
                        "nose_radius_mm": 0.8,
                        "tip_direction": 3,
                        "station": 1,
                        "offset_number": 1
                    },
                    {
                        "role": "od_finish",
                        "tool_key": "od_finish_vbmt",
                        "assembly_id": "od_finish_vbmt",
                        "holder_iso": "SVUBR 2525-M16",
                        "insert_iso": "VBMT160404",
                        "hand": "R",
                        "nose_radius_mm": 0.4,
                        "tip_direction": 3,
                        "station": 2,
                        "offset_number": 2
                    },
                    {
                        "role": "part_off",
                        "tool_key": "partoff_mgmn",
                        "assembly_id": "partoff_mgmn",
                        "holder_iso": "AFQCR 2525",
                        "insert_iso": "MGMN300",
                        "hand": "R",
                        "width_mm": 3.0,
                        "nose_radius_mm": 0.2,
                        "station": 3,
                        "offset_number": 3
                    }
                ],
                "spares": [
                    {
                        "role": "centre_drill",
                        "tool_key": "centre_drill_a2",
                        "assembly_id": "centre_drill_a2",
                        "holder_iso": "A2X5 CENTRE DRILL",
                        "insert_iso": "HSS-A2x5",
                        "diameter_mm": 2.0,
                        "shank_diameter_mm": 5.0
                    }
                ],
                "not_available": []
            }),
        );
        let opts = req
            .entry("options".to_string())
            .or_insert_with(|| Value::Object(JsonMap::new()))
            .as_object_mut()
            .unwrap();
        opts.insert(
            "tool_fallback".to_string(),
            serde_json::json!({ "catalogue": true }),
        );
        opts.insert("standard_centre_holes".to_string(), Value::Bool(true));
        opts.insert(
            "sockets".to_string(),
            serde_json::json!([
                { "id": "LML-40-08", "taper": null, "bore_mm": 8, "outer_diameter_mm": 40 },
                { "id": "OD40-MT4", "taper": "MT4", "bore_mm": null, "outer_diameter_mm": 40 }
            ]),
        );
        opts.insert(
            "turret".to_string(),
            serde_json::json!({
                "stations": 8,
                "tool_side": "x_positive",
                "insert_change_s": 120.0,
                "external_shank_mm": [25.0, 25.0],
                "max_boring_bar_od_mm": 40.0
            }),
        );
        let res = run_v1_job(&step_str, &req, None, None, None, None);
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "Issue #2325 synthetic R0.2 concave fillet shaft failed: verdict={verdict}, blockers={blockers}"
        );
        assert_eq!(
            res.get("tool_availability")
                .and_then(|v| v.get("tier_used"))
                .and_then(Value::as_i64),
            Some(1),
            "Default mode should verify in Tier 1 with owned R0.4 VBMT160404, tool_availability={:?}",
            res.get("tool_availability")
        );
        let setups = res
            .get("setups")
            .and_then(Value::as_array)
            .map(|a| a.len())
            .unwrap_or(0);
        assert_eq!(setups, 2, "Expected 2 setups (turning + second_setup), got {setups}");
        let devs = res
            .get("deviations")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let icr_devs: Vec<&Value> = devs
            .iter()
            .filter(|d| d.get("kind").and_then(Value::as_str) == Some("internal_corner_radius"))
            .collect();
        assert_eq!(
            icr_devs.len(),
            2,
            "Expected 2 accepted R0.4 internal_corner_radius deviations for the two R0.2 fillets, got: {devs:?}"
        );
        for d in &icr_devs {
            assert_eq!(d.get("radius_mm").and_then(Value::as_f64), Some(0.4));
        }

        // 2. Strict internal corners: refuses R0.4 in Tier 1, escalates cleanly to Tier 3 R0.2
        //    VBMT160402, and verifies with zero internal_corner_radius deviations.
        let mut strict_req = req.clone();
        strict_req
            .entry("options".to_string())
            .or_insert_with(|| Value::Object(JsonMap::new()))
            .as_object_mut()
            .unwrap()
            .insert(
                "sharp_internal_corners_required".to_string(),
                Value::Bool(true),
            );
        let strict_res = run_v1_job(&step_str, &strict_req, None, None, None, None);
        let strict_verdict = strict_res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let strict_blockers = strict_res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            strict_verdict, "verified",
            "Strict mode should verify via Tier 3 R0.2 finisher: verdict={strict_verdict}, blockers={strict_blockers}"
        );
        assert_eq!(
            strict_res
                .get("tool_availability")
                .and_then(|v| v.get("tier_used"))
                .and_then(Value::as_i64),
            Some(3),
            "Strict mode should escalate to Tier 3 catalogue R0.2 finisher"
        );
        let strict_icr = strict_res
            .get("deviations")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter(|d| {
                        d.get("kind").and_then(Value::as_str) == Some("internal_corner_radius")
                    })
                    .count()
            })
            .unwrap_or(0);
        assert_eq!(
            strict_icr, 0,
            "Strict mode with R0.2 finisher must emit zero internal_corner_radius deviations"
        );
    }
}
