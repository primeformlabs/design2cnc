//! Customer Click-on-3D Feature Intent parsing, cache-key normalization, and milling helpers.
//!
//! Translates `NodeConfig.feature_intents` entries persisted by the 3D configurator into:
//! - `as_supplied_face_ids` / `as_supplied_face_names` ("Leave as-supplied" faces left unmachined on raw stock)
//! - `tapped_hole_intents` ("Tapped thread" holes planned with standard tap-drill + tap tooling)

use std::collections::{BTreeMap, BTreeSet};

use serde_json::{json, Map, Value};

use crate::machining_plan::MachiningPlanOperation;
use crate::milling_tapping::standard_pilot;
use crate::shared::prelude::*;

/// Standard ISO metric coarse threads: (designation, major_mm, pitch_mm, tap_drill_mm).
const METRIC_COARSE_THREADS: &[(&str, f64, f64, f64)] = &[
    ("M2", 2.0, 0.4, 1.6),
    ("M2.5", 2.5, 0.45, 2.05),
    ("M3", 3.0, 0.5, 2.5),
    ("M4", 4.0, 0.7, 3.3),
    ("M5", 5.0, 0.8, 4.2),
    ("M6", 6.0, 1.0, 5.0),
    ("M8", 8.0, 1.25, 6.8),
    ("M10", 10.0, 1.5, 8.5),
    ("M12", 12.0, 1.75, 10.2),
    ("M14", 14.0, 2.0, 12.0),
    ("M16", 16.0, 2.0, 14.0),
    ("M20", 20.0, 2.5, 17.5),
    ("M24", 24.0, 3.0, 21.0),
    ("M30", 30.0, 3.5, 26.5),
];

/// Milling operation kinds that must never be dropped by face-only `as_supplied` pruning
/// (holes, tapping, reaming, countersinking).
const PRESERVED_HOLE_OP_TYPES: &[&str] = &[
    "drill",
    "side_drill",
    "spot_drill",
    "bore",
    "side_bore_rough",
    "side_bore_finish",
    "mill_cross_hole",
    "threading",
    "countersink",
    "ream_hole",
    "fine_bore",
];

#[derive(Debug, Clone, PartialEq)]
pub struct TappedHoleIntent {
    pub key: String,
    /// 0-based B-rep face IDs (viewer convention).
    pub face_ids: BTreeSet<i64>,
    /// 1-based part-record face names (`"F1"`, `"F2"`, ...).
    pub face_names: BTreeSet<String>,
    /// Normalized thread designation (e.g., `"M10"`).
    pub designation: String,
    pub major_mm: f64,
    pub pitch_mm: f64,
    pub tap_drill_mm: f64,
    pub through: bool,
    pub depth_mm: Option<f64>,
    pub thread_class: String,
}

impl TappedHoleIntent {
    /// Convert this customer tapped-hole intent into a thread record consumed by `machining_plan`.
    pub fn to_thread_value(&self, linked_hole_id: &str, hole_depth: Option<f64>) -> Value {
        let depth = if self.through {
            Value::Null
        } else {
            self.depth_mm
                .or(hole_depth)
                .filter(|d| d.is_finite() && *d > 0.0)
                .map(num_f)
                .unwrap_or(Value::Null)
        };
        json!({
            "id": format!("intent-thread-{linked_hole_id}"),
            "linked_hole_id": linked_hole_id,
            "thread_size": self.designation,
            "size": self.designation,
            "pitch": num_f(self.pitch_mm),
            "diameter": num_f(self.major_mm),
            "drill_diameter": num_f(self.tap_drill_mm),
            "depth": depth,
            "thread_type": "internal",
            "thread_class": self.thread_class,
            "through": self.through,
            "confirmed": true,
            "source": "feature_intent",
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AsSuppliedTolerance {
    /// Maximum allowed oversize above nominal (mm, >= 0).
    pub plus_mm: f64,
    /// Maximum allowed undersize below nominal (mm, >= 0).
    pub minus_mm: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ParsedFeatureIntents {
    /// 0-based B-rep face IDs marked "Leave as-supplied".
    pub as_supplied_face_ids: BTreeSet<i64>,
    /// 1-based part-record face names (`"F1"`, `"F2"`, ...) marked "Leave as-supplied".
    pub as_supplied_face_names: BTreeSet<String>,
    /// Structured size tolerance (+plus / -minus mm) per 0-based as-supplied face ID when specified.
    pub as_supplied_face_tolerances: BTreeMap<i64, AsSuppliedTolerance>,
    /// Customer-marked tapped holes ("Tapped thread").
    pub tapped_hole_intents: Vec<TappedHoleIntent>,
}

impl ParsedFeatureIntents {
    pub fn is_empty(&self) -> bool {
        self.as_supplied_face_ids.is_empty() && self.tapped_hole_intents.is_empty()
    }

    pub fn has_as_supplied(&self) -> bool {
        !self.as_supplied_face_names.is_empty()
    }

    pub fn sorted_as_supplied_names(&self) -> Vec<String> {
        self.as_supplied_face_names.iter().cloned().collect()
    }

    /// Match a part-record hole against customer `tapped` intents using face IDs.
    pub fn match_tapped_hole(&self, hole: &Value) -> Option<&TappedHoleIntent> {
        if self.tapped_hole_intents.is_empty() {
            return None;
        }
        let names = hole_face_names(hole);
        if names.is_empty() {
            return None;
        }
        self.tapped_hole_intents
            .iter()
            .find(|intent| intent.face_names.iter().any(|name| names.contains(name)))
    }
}

/// Summary of which stock-bounding faces of a part are marked `as_supplied`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AsSuppliedEnvelope {
    /// All top (`+Z` at `z_max`) skin planar faces are marked `as_supplied`.
    pub top_skin: bool,
    /// All bottom (`-Z` at `z_min`) skin planar faces are marked `as_supplied`.
    pub bottom_skin: bool,
    /// All outer `±X` planar faces are marked `as_supplied`.
    pub x_walls: bool,
    /// All outer `±Y` planar faces are marked `as_supplied`.
    pub y_walls: bool,
    /// All vertical outer-perimeter faces are marked `as_supplied`.
    pub outer_walls: bool,
}

impl AsSuppliedEnvelope {
    pub fn both_skins(&self) -> bool {
        self.top_skin && self.bottom_skin
    }
}

/// Convert a 0-based B-rep face index (`0`) to a 1-based part-record face name (`"F1"`).
pub fn face_id_to_name(face_id: i64) -> String {
    format!("F{}", face_id + 1)
}

/// Parse a 1-based part-record face name (`"F1"`) into a 0-based B-rep face index (`0`).
pub fn parse_face_name(name: &str) -> Option<i64> {
    let trimmed = name.trim();
    let digits = trimmed.strip_prefix('F').or_else(|| trimmed.strip_prefix('f'))?;
    if digits.is_empty() || !digits.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let number = digits.parse::<i64>().ok()?;
    (number > 0).then_some(number - 1)
}

/// Parse a face ID from either a 0-based integer (`11`), a `"F12"` string, or a numeric string (`"11"`).
pub fn parse_face_id_value(value: &Value) -> Option<i64> {
    match value {
        Value::Number(n) => {
            if let Some(id) = n.as_i64() {
                (id >= 0).then_some(id)
            } else if let Some(f) = n.as_f64() {
                (f.is_finite() && f >= 0.0 && f.fract() == 0.0).then_some(f as i64)
            } else {
                None
            }
        }
        Value::String(s) => {
            if let Some(id) = parse_face_name(s) {
                Some(id)
            } else {
                s.trim().parse::<i64>().ok().filter(|id| *id >= 0)
            }
        }
        _ => None,
    }
}

fn extract_face_ids(entry: &Map<String, Value>) -> BTreeSet<i64> {
    let mut ids = BTreeSet::new();
    let list = entry
        .get("face_ids")
        .or_else(|| entry.get("faceIds"))
        .and_then(Value::as_array);
    if let Some(items) = list {
        for item in items {
            if let Some(id) = parse_face_id_value(item) {
                ids.insert(id);
            }
        }
    }
    ids
}

fn finite_pos(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    if v.is_boolean() {
        return None;
    }
    let num = match v {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }?;
    (num.is_finite() && num > 0.0).then_some(num)
}

/// Parse a metric thread designation such as `"M10"` or `"M10 × 1.5"` into
/// `(normalized_designation, major_mm, pitch_mm, tap_drill_mm)`.
pub fn parse_metric_thread_spec(
    designation_raw: &str,
    pitch_override: Option<f64>,
) -> Option<(String, f64, f64, f64)> {
    let cleaned = designation_raw
        .trim()
        .to_ascii_uppercase()
        .replace('×', "X")
        .replace(' ', "");
    let rest = cleaned.strip_prefix('M')?;
    let mut parts = rest.split('X');
    let major_str = parts.next()?;
    let major_mm: f64 = major_str.parse().ok()?;
    if !major_mm.is_finite() || major_mm <= 0.0 {
        return None;
    }
    let inline_pitch = parts
        .next()
        .and_then(|s| s.parse::<f64>().ok())
        .filter(|p| p.is_finite() && *p > 0.0);
    let normalized = format!("M{}", fmt_g(major_mm));

    if let Some(&(table_desig, table_major, table_pitch, table_drill)) = METRIC_COARSE_THREADS
        .iter()
        .find(|&&(d, m, _, _)| d == normalized || (m - major_mm).abs() < 1e-6)
    {
        let pitch_mm = pitch_override.or(inline_pitch).unwrap_or(table_pitch);
        let tap_drill_mm = if (pitch_mm - table_pitch).abs() < 1e-6 {
            table_drill
        } else {
            standard_pilot(table_major, pitch_mm, None)
        };
        return Some((table_desig.to_string(), table_major, pitch_mm, tap_drill_mm));
    }

    let pitch_mm = pitch_override.or(inline_pitch)?;
    let tap_drill_mm = standard_pilot(major_mm, pitch_mm, None);
    if tap_drill_mm <= 0.0 {
        return None;
    }
    Some((normalized, major_mm, pitch_mm, tap_drill_mm))
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn finite_nonneg(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    if v.is_boolean() {
        return None;
    }
    let num = match v {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }?;
    (num.is_finite() && num >= 0.0 && num <= 25.0).then_some(num)
}

fn parse_as_supplied_tolerance(entry: &Map<String, Value>) -> Option<AsSuppliedTolerance> {
    let plus = finite_nonneg(
        entry
            .get("tolerance_plus_mm")
            .or_else(|| entry.get("tolerancePlusMm")),
    );
    let minus = finite_nonneg(
        entry
            .get("tolerance_minus_mm")
            .or_else(|| entry.get("toleranceMinusMm")),
    );
    if plus.is_none() && minus.is_none() {
        return None;
    }
    Some(AsSuppliedTolerance {
        plus_mm: round3(plus.unwrap_or(0.0)),
        minus_mm: round3(minus.unwrap_or(0.0)),
    })
}

/// Normalize `config["feature_intents"]` into a deterministic canonical JSON object for cache keys.
///
/// Returns `None` when absent, empty, or containing only default (`standard` / `plain`) entries so
/// parts without custom feature intents keep their exact existing `config_key`.
pub fn normalize_feature_intents_value(raw: &Value) -> Option<Value> {
    let map = raw.as_object()?;
    let mut normalized: BTreeMap<String, Value> = BTreeMap::new();

    for (key, entry_val) in map {
        let Some(entry) = entry_val.as_object() else { continue };
        let kind = entry.get("kind").and_then(Value::as_str).unwrap_or("").trim();
        let choice = entry.get("choice").and_then(Value::as_str).unwrap_or("").trim();
        let face_ids = extract_face_ids(entry);
        if face_ids.is_empty() {
            continue;
        }
        let face_id_vals: Vec<Value> = face_ids.iter().map(|&id| json!(id)).collect();

        match (kind, choice) {
            ("face", "as_supplied") => {
                let mut item = Map::new();
                item.insert("kind".into(), json!("face"));
                item.insert("choice".into(), json!("as_supplied"));
                item.insert("face_ids".into(), Value::Array(face_id_vals));
                if let Some(tol) = parse_as_supplied_tolerance(entry) {
                    item.insert("tolerance_plus_mm".into(), json!(tol.plus_mm));
                    item.insert("tolerance_minus_mm".into(), json!(tol.minus_mm));
                }
                normalized.insert(key.clone(), Value::Object(item));
            }
            ("face", "precision") => {
                let mut item = Map::new();
                item.insert("kind".into(), json!("face"));
                item.insert("choice".into(), json!("precision"));
                item.insert("face_ids".into(), Value::Array(face_id_vals));
                if let Some(pk) = entry
                    .get("precision_kind")
                    .or_else(|| entry.get("precisionKind"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    item.insert("precision_kind".into(), json!(pk));
                }
                if let Some(pv) = entry
                    .get("precision_value")
                    .or_else(|| entry.get("precisionValue"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    item.insert("precision_value".into(), json!(pv));
                }
                normalized.insert(key.clone(), Value::Object(item));
            }
            ("hole", "tapped") => {
                let desig_raw = entry
                    .get("thread_designation")
                    .or_else(|| entry.get("threadDesignation"))
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let pitch_override = finite_pos(
                    entry
                        .get("thread_pitch_mm")
                        .or_else(|| entry.get("threadPitchMm")),
                );
                let Some((designation, _major, pitch_mm, _drill)) =
                    parse_metric_thread_spec(desig_raw, pitch_override)
                else {
                    continue;
                };
                let depth_mode = entry
                    .get("thread_depth_mode")
                    .or_else(|| entry.get("threadDepthMode"))
                    .and_then(Value::as_str)
                    .unwrap_or("blind")
                    .trim();
                let through = depth_mode == "through";
                let depth_mm = if through {
                    None
                } else {
                    finite_pos(
                        entry
                            .get("thread_depth_mm")
                            .or_else(|| entry.get("threadDepthMm")),
                    )
                    .map(round3)
                };
                let thread_class = entry
                    .get("thread_class")
                    .or_else(|| entry.get("threadClass"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .unwrap_or("6H");
                let mut item = Map::new();
                item.insert("kind".into(), json!("hole"));
                item.insert("choice".into(), json!("tapped"));
                item.insert("face_ids".into(), Value::Array(face_id_vals));
                item.insert("thread_designation".into(), json!(designation));
                item.insert("thread_pitch_mm".into(), json!(round3(pitch_mm)));
                item.insert("thread_depth_mode".into(), json!(if through { "through" } else { "blind" }));
                if let Some(d) = depth_mm {
                    item.insert("thread_depth_mm".into(), json!(d));
                }
                item.insert("thread_class".into(), json!(thread_class));
                normalized.insert(key.clone(), Value::Object(item));
            }
            ("hole", "precision_bore") => {
                let mut item = Map::new();
                item.insert("kind".into(), json!("hole"));
                item.insert("choice".into(), json!("precision_bore"));
                item.insert("face_ids".into(), Value::Array(face_id_vals));
                if let Some(fit) = entry
                    .get("bore_fit")
                    .or_else(|| entry.get("boreFit"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    item.insert("bore_fit".into(), json!(fit));
                }
                normalized.insert(key.clone(), Value::Object(item));
            }
            _ => {}
        }
    }

    if normalized.is_empty() {
        return None;
    }
    let mut out = Map::new();
    for (k, v) in normalized {
        out.insert(k, v);
    }
    Some(Value::Object(out))
}

/// Parse `config["feature_intents"]` into structured `as_supplied_face_ids` and `tapped_hole_intents`.
pub fn parse_feature_intents(cfg: &Value) -> ParsedFeatureIntents {
    let mut parsed = ParsedFeatureIntents::default();
    let Some(map) = cfg.get("feature_intents").and_then(Value::as_object) else {
        return parsed;
    };

    // Deterministic iteration order across keys.
    let mut keys: Vec<&String> = map.keys().collect();
    keys.sort();

    for key in keys {
        let Some(entry) = map.get(key).and_then(Value::as_object) else { continue };
        let kind = entry.get("kind").and_then(Value::as_str).unwrap_or("").trim();
        let choice = entry.get("choice").and_then(Value::as_str).unwrap_or("").trim();
        let face_ids = extract_face_ids(entry);
        if face_ids.is_empty() {
            continue;
        }
        let face_names: BTreeSet<String> = face_ids.iter().map(|&id| face_id_to_name(id)).collect();

        if kind == "face" && choice == "as_supplied" {
            if let Some(tol) = parse_as_supplied_tolerance(entry) {
                for &fid in &face_ids {
                    parsed.as_supplied_face_tolerances.insert(fid, tol);
                }
            }
            parsed.as_supplied_face_ids.extend(face_ids);
            parsed.as_supplied_face_names.extend(face_names);
        } else if kind == "hole" && choice == "tapped" {
            let desig_raw = entry
                .get("thread_designation")
                .or_else(|| entry.get("threadDesignation"))
                .and_then(Value::as_str)
                .unwrap_or("");
            let pitch_override = finite_pos(
                entry
                    .get("thread_pitch_mm")
                    .or_else(|| entry.get("threadPitchMm")),
            );
            let Some((designation, major_mm, pitch_mm, tap_drill_mm)) =
                parse_metric_thread_spec(desig_raw, pitch_override)
            else {
                continue;
            };
            let depth_mode = entry
                .get("thread_depth_mode")
                .or_else(|| entry.get("threadDepthMode"))
                .and_then(Value::as_str)
                .unwrap_or("blind")
                .trim();
            let through = depth_mode == "through";
            let depth_mm = if through {
                None
            } else {
                finite_pos(
                    entry
                        .get("thread_depth_mm")
                        .or_else(|| entry.get("threadDepthMm")),
                )
            };
            let thread_class = entry
                .get("thread_class")
                .or_else(|| entry.get("threadClass"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .unwrap_or("6H")
                .to_string();
            parsed.tapped_hole_intents.push(TappedHoleIntent {
                key: key.clone(),
                face_ids,
                face_names,
                designation,
                major_mm,
                pitch_mm,
                tap_drill_mm,
                through,
                depth_mm,
                thread_class,
            });
        }
    }

    parsed
}

/// Collect all 1-based part-record face names (`"F{n}"`) referenced by a hole dict.
pub fn hole_face_names(hole: &Value) -> BTreeSet<String> {
    let mut names = BTreeSet::new();
    let Some(map) = hole.as_object() else { return names };
    for list_key in ["source_face_ids", "face_ids"] {
        if let Some(items) = map.get(list_key).and_then(Value::as_array) {
            for item in items {
                if let Some(id) = parse_face_id_value(item) {
                    names.insert(face_id_to_name(id));
                }
            }
        }
    }
    for single_key in ["face_id", "id"] {
        if let Some(val) = map.get(single_key) {
            if let Some(id) = parse_face_id_value(val) {
                names.insert(face_id_to_name(id));
            }
        }
    }
    names
}

fn face_normal_vec(face: &Value) -> Option<[f64; 3]> {
    for key in ["outward_normal", "normal", "axis"] {
        let val = get(face, key);
        match val {
            Value::Object(map) => {
                let x = finite_num(map.get("x"))?;
                let y = finite_num(map.get("y"))?;
                let z = finite_num(map.get("z"))?;
                let len = (x * x + y * y + z * z).sqrt();
                if len > 1e-9 {
                    return Some([x / len, y / len, z / len]);
                }
            }
            Value::String(s) => match s.trim().to_ascii_lowercase().as_str() {
                "x" | "+x" => return Some([1.0, 0.0, 0.0]),
                "-x" => return Some([-1.0, 0.0, 0.0]),
                "y" | "+y" => return Some([0.0, 1.0, 0.0]),
                "-y" => return Some([0.0, -1.0, 0.0]),
                "z" | "+z" => return Some([0.0, 0.0, 1.0]),
                "-z" => return Some([0.0, 0.0, -1.0]),
                _ => {}
            },
            _ => {}
        }
    }
    None
}

fn finite_num(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    if v.is_boolean() {
        return None;
    }
    let n = match v {
        Value::Number(num) => num.as_f64(),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }?;
    n.is_finite().then_some(n)
}

fn face_coord_along(face: &Value, axis: &str) -> Option<f64> {
    if get_str(face, "axis") == Some(axis) {
        if let Some(c) = finite_num(face.get("coordinate")) {
            return Some(c);
        }
    }
    if let Some(c) = finite_num(get(face, "center").get(axis)) {
        return Some(c);
    }
    let bbox = get(face, "bbox");
    let lo = finite_num(bbox.get(&format!("{axis}_min")));
    let hi = finite_num(bbox.get(&format!("{axis}_max")));
    match (lo, hi) {
        (Some(a), Some(b)) => Some((a + b) * 0.5),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}

/// Inspect the part's B-rep faces against `dims` (`x_min`/`x_max`/`y_min`/`y_max`/`z_min`/`z_max`)
/// to determine whether top/bottom skins and outer perimeter walls are fully marked `as_supplied`.
pub fn as_supplied_envelope(
    intents: &ParsedFeatureIntents,
    part_faces: &[Value],
    dims: &Value,
) -> AsSuppliedEnvelope {
    if !intents.has_as_supplied() || part_faces.is_empty() {
        return AsSuppliedEnvelope::default();
    }

    let x_min = finite_num(dims.get("x_min"));
    let x_max = finite_num(dims.get("x_max"));
    let y_min = finite_num(dims.get("y_min"));
    let y_max = finite_num(dims.get("y_max"));
    let z_min = finite_num(dims.get("z_min"));
    let z_max = finite_num(dims.get("z_max"));

    let tol = 0.15;
    let mut top_faces: Vec<String> = Vec::new();
    let mut bottom_faces: Vec<String> = Vec::new();
    let mut x_wall_faces: Vec<String> = Vec::new();
    let mut y_wall_faces: Vec<String> = Vec::new();
    let mut outer_wall_faces: Vec<String> = Vec::new();

    for face in part_faces {
        if !is_dict(face) {
            continue;
        }
        let Some(fid) = face.get("id").and_then(Value::as_str).filter(|s| !s.is_empty()) else {
            continue;
        };
        let kind = get_str(face, "type")
            .or_else(|| get_str(face, "surface_type"))
            .unwrap_or("");
        let normal = face_normal_vec(face);
        let outward_side = get_str(face, "outward_side").unwrap_or("");

        if kind == "plane" {
            let is_z_plane = normal.map_or(false, |n| n[2].abs() >= 0.99)
                || get_str(face, "axis") == Some("z");
            if is_z_plane {
                if let (Some(z), Some(z_hi), Some(z_lo)) = (face_coord_along(face, "z"), z_max, z_min) {
                    let points_up = outward_side == "+Z" || normal.map_or(true, |n| n[2] >= 0.0);
                    let points_down = outward_side == "-Z" || normal.map_or(true, |n| n[2] <= 0.0);
                    if (z - z_hi).abs() <= tol && points_up {
                        top_faces.push(fid.to_string());
                    } else if (z - z_lo).abs() <= tol && points_down {
                        bottom_faces.push(fid.to_string());
                    }
                }
                continue;
            }

            let is_x_plane = normal.map_or(false, |n| n[0].abs() >= 0.99)
                || get_str(face, "axis") == Some("x");
            if is_x_plane {
                if let (Some(x), Some(x_hi), Some(x_lo)) = (face_coord_along(face, "x"), x_max, x_min) {
                    if (x - x_hi).abs() <= tol || (x - x_lo).abs() <= tol {
                        x_wall_faces.push(fid.to_string());
                        outer_wall_faces.push(fid.to_string());
                    }
                }
                continue;
            }

            let is_y_plane = normal.map_or(false, |n| n[1].abs() >= 0.99)
                || get_str(face, "axis") == Some("y");
            if is_y_plane {
                if let (Some(y), Some(y_hi), Some(y_lo)) = (face_coord_along(face, "y"), y_max, y_min) {
                    if (y - y_hi).abs() <= tol || (y - y_lo).abs() <= tol {
                        y_wall_faces.push(fid.to_string());
                        outer_wall_faces.push(fid.to_string());
                    }
                }
                continue;
            }

            // Angled vertical planar wall (e.g., bevel / hexagonal outer side wall).
            if normal.map_or(false, |n| n[2].abs() <= 0.05) {
                if let (Some(z_lo), Some(z_hi)) = (z_min, z_max) {
                    let bbox = get(face, "bbox");
                    let fz0 = finite_num(bbox.get("z_min"));
                    let fz1 = finite_num(bbox.get("z_max"));
                    if let (Some(fz0), Some(fz1)) = (fz0, fz1) {
                        if (fz0 - z_lo).abs() <= tol && (fz1 - z_hi).abs() <= tol {
                            outer_wall_faces.push(fid.to_string());
                        }
                    }
                }
            }
        }
    }

    let all_marked = |faces: &[String]| {
        !faces.is_empty()
            && faces
                .iter()
                .all(|f| intents.as_supplied_face_names.contains(f))
    };

    AsSuppliedEnvelope {
        top_skin: all_marked(&top_faces),
        bottom_skin: all_marked(&bottom_faces),
        x_walls: all_marked(&x_wall_faces),
        y_walls: all_marked(&y_wall_faces),
        outer_walls: all_marked(&outer_wall_faces),
    }
}

/// Extract all 1-based face names (`"F{n}"`) explicitly targeted by a machining operation.
pub fn operation_target_faces(operation: &MachiningPlanOperation) -> BTreeSet<String> {
    let mut faces = BTreeSet::new();
    let mut collect_name = |val: &Value| {
        if let Some(text) = val.as_str() {
            if let Some(id) = parse_face_name(text) {
                faces.insert(face_id_to_name(id));
                return;
            }
            // Handle suffixed names like "surface-F12" or "edge-F7".
            if let Some(tail) = text.rsplit('-').next() {
                if let Some(id) = parse_face_name(tail) {
                    faces.insert(face_id_to_name(id));
                }
            }
        } else if let Some(id) = parse_face_id_value(val) {
            faces.insert(face_id_to_name(id));
        }
    };

    for key in ["source_face_ids", "face_ids", "wall_face_ids"] {
        for item in items_if_list(get(&operation.params, key)) {
            collect_name(item);
        }
    }
    if let Some(single) = operation.params.get("source_face_id") {
        collect_name(single);
    }
    for lvl in items_if_list(get(&operation.params, "levels")) {
        if let Some(id) = lvl.get("id") {
            collect_name(id);
        }
    }
    for fid in &operation.feature_ids {
        collect_name(&Value::String(fid.clone()));
    }
    faces
}

/// True when `operation` should be skipped because all of its target faces are marked `as_supplied`.
pub fn is_operation_all_as_supplied(
    operation: &MachiningPlanOperation,
    intents: &ParsedFeatureIntents,
    envelope: &AsSuppliedEnvelope,
) -> bool {
    if !intents.has_as_supplied() {
        return false;
    }
    let kind = operation.operation_type.as_str();
    if PRESERVED_HOLE_OP_TYPES.contains(&kind) {
        return false;
    }
    if kind == "face_mill" {
        let selector = get_str(&operation.params, "face_selector").unwrap_or("");
        if selector == ">Z" && envelope.top_skin && !truthy(get(&operation.params, "prepares_surface_datum")) {
            return true;
        }
        if selector == "<Z" && envelope.bottom_skin && !truthy(get(&operation.params, "prepares_surface_datum")) {
            return true;
        }
    }
    if kind == "finish_envelope" && envelope.outer_walls {
        return true;
    }
    let target_faces = operation_target_faces(operation);
    !target_faces.is_empty()
        && target_faces
            .iter()
            .all(|face| intents.as_supplied_face_names.contains(face))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machining_plan::MachiningPlanOperation;
    use crate::milling_hole_methods::OwnedCutters;
    use crate::hooks::review_config_key;

    fn sample_plate_body(feature_intents: Value) -> Value {
        // 100 x 80 x 40 mm plate with top skin F1 (+Z), bottom skin F2 (-Z),
        // 4 outer side walls F3..F6, and a blind side hole F7 (Ø8.03 x 29.5 mm) with flat floor F8.
        let mut node_cfg = json!({
            "process": "cnc_milling",
            "material_family": "Steel",
            "material_grade": "EN8",
            "form_factor": "plate",
        });
        if !feature_intents.is_null() {
            node_cfg["feature_intents"] = feature_intents;
        }
        let bbox = json!({
            "x_min": 0.0, "x_max": 100.0,
            "y_min": 0.0, "y_max": 80.0,
            "z_min": 0.0, "z_max": 40.0
        });
        let analysis = json!({
            "bounding_box": bbox,
            "faces": [
                {
                    "id": "F1", "type": "plane", "axis": "z", "coordinate": 40.0,
                    "outward_side": "+Z", "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "center": {"x": 50.0, "y": 40.0, "z": 40.0},
                    "area": 8000.0,
                    "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": 0.0, "y_max": 80.0, "z_min": 40.0, "z_max": 40.0}
                },
                {
                    "id": "F2", "type": "plane", "axis": "z", "coordinate": 0.0,
                    "outward_side": "-Z", "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0},
                    "normal": {"x": 0.0, "y": 0.0, "z": -1.0},
                    "center": {"x": 50.0, "y": 40.0, "z": 0.0},
                    "area": 8000.0,
                    "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": 0.0, "y_max": 80.0, "z_min": 0.0, "z_max": 0.0}
                },
                {
                    "id": "F3", "type": "plane", "axis": "x", "coordinate": 100.0,
                    "outward_side": "+X", "outward_normal": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "normal": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "center": {"x": 100.0, "y": 40.0, "z": 20.0},
                    "area": 3200.0,
                    "bbox": {"x_min": 100.0, "x_max": 100.0, "y_min": 0.0, "y_max": 80.0, "z_min": 0.0, "z_max": 40.0}
                },
                {
                    "id": "F4", "type": "plane", "axis": "x", "coordinate": 0.0,
                    "outward_side": "-X", "outward_normal": {"x": -1.0, "y": 0.0, "z": 0.0},
                    "normal": {"x": -1.0, "y": 0.0, "z": 0.0},
                    "center": {"x": 0.0, "y": 40.0, "z": 20.0},
                    "area": 3200.0,
                    "bbox": {"x_min": 0.0, "x_max": 0.0, "y_min": 0.0, "y_max": 80.0, "z_min": 0.0, "z_max": 40.0}
                },
                {
                    "id": "F5", "type": "plane", "axis": "y", "coordinate": 80.0,
                    "outward_side": "+Y", "outward_normal": {"x": 0.0, "y": 1.0, "z": 0.0},
                    "normal": {"x": 0.0, "y": 1.0, "z": 0.0},
                    "center": {"x": 50.0, "y": 80.0, "z": 20.0},
                    "area": 4000.0,
                    "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": 80.0, "y_max": 80.0, "z_min": 0.0, "z_max": 40.0}
                },
                {
                    "id": "F6", "type": "plane", "axis": "y", "coordinate": 0.0,
                    "outward_side": "-Y", "outward_normal": {"x": 0.0, "y": -1.0, "z": 0.0},
                    "normal": {"x": 0.0, "y": -1.0, "z": 0.0},
                    "center": {"x": 50.0, "y": 0.0, "z": 20.0},
                    "area": 4000.0,
                    "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": 0.0, "y_max": 0.0, "z_min": 0.0, "z_max": 40.0}
                },
                {
                    "id": "F7", "type": "cylinder", "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "diameter": 8.03,
                    "center": {"x": 85.25, "y": 40.0, "z": 20.0},
                    "area": 744.0,
                    "bbox": {"x_min": 70.5, "x_max": 100.0, "y_min": 35.985, "y_max": 44.015, "z_min": 15.985, "z_max": 24.015}
                },
                {
                    "id": "F8", "type": "plane", "axis": "x", "coordinate": 70.5,
                    "outward_side": "+X", "outward_normal": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "normal": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "center": {"x": 70.5, "y": 40.0, "z": 20.0},
                    "area": 50.64,
                    "bbox": {"x_min": 70.5, "x_max": 70.5, "y_min": 35.985, "y_max": 44.015, "z_min": 15.985, "z_max": 24.015}
                }
            ],
            "holes": [
                {
                    "id": "F7",
                    "face_id": "F7",
                    "source_face_ids": ["F7"],
                    "diameter": 8.03,
                    "depth": 29.5,
                    "through": false,
                    "center": {"x": 85.25, "y": 40.0, "z": 20.0},
                    "axis": {"x": 1.0, "y": 0.0, "z": 0.0}
                }
            ]
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        json!({
            "id": "body-intent-test",
            "process_type": "cnc_milling",
            "material": "Steel",
            "bounding_box": bbox,
            "geometry_data": {
                "step_sha256": "abc123",
                "node_configs": {
                    "__body__": node_cfg
                },
                "bounding_box": bbox,
                "machining_part_analysis": {
                    "__body__": {
                        "node_id": "__body__",
                        "source_sha256": "abc123",
                        "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                        "analysis_sha256": analysis_sha256,
                        "analysis": analysis
                    }
                }
            }
        })
    }

    fn shop_cutters() -> OwnedCutters {
        OwnedCutters::__init__(
            vec![
                json!({
                    "id": "em-6", "name": "6 mm End Mill", "category": "end_mill",
                    "diameter_mm": 6.0, "flute_mm": 16.0, "reach_mm": 20.0,
                    "materials": ["steel_en8"]
                }),
                json!({
                    "id": "em-12", "name": "12 mm End Mill", "category": "end_mill",
                    "diameter_mm": 12.0, "flute_mm": 30.0, "reach_mm": 45.0,
                    "materials": ["steel_en8"]
                }),
                json!({
                    "id": "drill-8.5", "name": "8.5 mm HSS-E Drill", "category": "drill_bit",
                    "diameter_mm": 8.5, "flute_mm": 55.0, "reach_mm": 75.0,
                    "materials": ["steel_en8"]
                }),
                json!({
                    "id": "tap-m10", "name": "M10 x 1.5 Spiral Flute Tap", "category": "tap",
                    "tap_type": "spiral_flute", "thread_size": "M10", "diameter_mm": 10.0,
                    "pitch_mm": 1.5, "tap_drill_mm": 8.5, "flute_mm": 22.0, "reach_mm": 45.0,
                    "materials": ["steel_en8"]
                }),
            ],
            None,
            None,
        )
    }

    #[test]
    fn config_key_changes_when_feature_intents_toggle_and_is_stable_when_empty() {
        let base = sample_plate_body(Value::Null);
        let empty_intents = sample_plate_body(json!({}));
        let default_only = sample_plate_body(json!({
            "face:0": {"kind": "face", "choice": "standard", "face_ids": [0]},
            "face:6": {"kind": "hole", "choice": "plain", "face_ids": [6]}
        }));
        let with_as_supplied = sample_plate_body(json!({
            "face:0": {"kind": "face", "choice": "as_supplied", "face_ids": [0]}
        }));
        let with_tapped = sample_plate_body(json!({
            "face:6": {
                "kind": "hole",
                "choice": "tapped",
                "face_ids": [6],
                "thread_designation": "M10",
                "thread_pitch_mm": 1.5,
                "thread_depth_mode": "blind",
                "thread_depth_mm": 20.0
            }
        }));

        let k_base = review_config_key(&base, None, &json!(1), &json!("cut-1"), &Value::Null, None).unwrap();
        let k_empty = review_config_key(&empty_intents, None, &json!(1), &json!("cut-1"), &Value::Null, None).unwrap();
        let k_default = review_config_key(&default_only, None, &json!(1), &json!("cut-1"), &Value::Null, None).unwrap();
        let k_as_supplied = review_config_key(&with_as_supplied, None, &json!(1), &json!("cut-1"), &Value::Null, None).unwrap();
        let k_tapped = review_config_key(&with_tapped, None, &json!(1), &json!("cut-1"), &Value::Null, None).unwrap();

        assert_eq!(k_base, k_empty, "empty feature_intents must hash identically to absent");
        assert_eq!(k_base, k_default, "default-only feature_intents must hash identically to absent");
        assert_ne!(k_base, k_as_supplied, "marking a face as_supplied must invalidate config_key");
        assert_ne!(k_base, k_tapped, "marking a hole tapped must invalidate config_key");
        assert_ne!(k_as_supplied, k_tapped);
    }

    fn with_stub_stock_engine<T>(run: impl FnOnce() -> T) -> T {
        crate::cnc_stock::with_planning_engine(std::sync::Arc::new(|_, _, _| Ok(None)), run)
    }

    #[test]
    fn as_supplied_skins_and_walls_eliminate_facing_and_profile_setups() {
        with_stub_stock_engine(|| {
        let cutters = shop_cutters();
        // Baseline: without as_supplied, top/bottom facing + outside profile are planned.
        let baseline_body = sample_plate_body(Value::Null);
        let baseline_plan = crate::machining_route_plan::build_machining_route_plan(
            &baseline_body,
            None,
            Some(&cutters),
            None,
        )
        .unwrap();
        let baseline_ops = as_list(get(&baseline_plan, "operations"));
        assert!(
            baseline_ops.iter().any(|op| get_str(op, "operation_type") == Some("face_mill")),
            "baseline plate should include face_mill"
        );
        assert!(
            baseline_ops.iter().any(|op| get_str(op, "operation_type") == Some("finish_envelope")),
            "baseline plate should include finish_envelope"
        );

        // Mark both skins (F1=0, F2=1) and all 4 outer walls (F3..F6 = 2..5) as_supplied,
        // and mark side hole F7 (6) as tapped M10 x 1.5.
        let intent_body = sample_plate_body(json!({
            "face:0": {"kind": "face", "choice": "as_supplied", "face_ids": [0]},
            "face:1": {"kind": "face", "choice": "as_supplied", "face_ids": [1]},
            "face:2": {"kind": "face", "choice": "as_supplied", "face_ids": [2]},
            "face:3": {"kind": "face", "choice": "as_supplied", "face_ids": [3]},
            "face:4": {"kind": "face", "choice": "as_supplied", "face_ids": [4]},
            "face:5": {"kind": "face", "choice": "as_supplied", "face_ids": [5]},
            "face:6": {
                "kind": "hole",
                "choice": "tapped",
                "face_ids": [6],
                "thread_designation": "M10",
                "thread_pitch_mm": 1.5,
                "thread_depth_mode": "blind",
                "thread_depth_mm": 20.0
            }
        }));
        let plan = crate::machining_route_plan::build_machining_route_plan(
            &intent_body,
            None,
            Some(&cutters),
            None,
        )
        .unwrap();

        // Exact nominal plate thickness (40.0 mm), zero facing & zero outside-profile operations.
        assert_eq!(plan["stock"]["height"].as_f64(), Some(40.0));
        let ops = as_list(get(&plan, "operations"));
        assert!(
            !ops.iter().any(|op| get_str(op, "operation_type") == Some("face_mill")),
            "face_mill ops must be eliminated when top & bottom skins are as_supplied"
        );
        assert!(
            !ops.iter().any(|op| get_str(op, "operation_type") == Some("finish_envelope")),
            "finish_envelope must be eliminated when outer walls are as_supplied"
        );
        // Only the +X side setup remains (for the side tapped hole).
        let setup_faces: Vec<&str> = as_list(get(get(get(&plan, "coverage"), "setup_plan"), "setups"))
            .iter()
            .filter_map(|s| get_str(s, "face"))
            .collect();
        assert_eq!(setup_faces, vec![">X"]);

        // Face check marks F1..F6 as by="as_supplied", status="made".
        let part = crate::machining_source_analysis::machining_geometry_for_node(
            get(&intent_body, "geometry_data"),
            None,
            Some(true),
        )
        .unwrap();
        let fc = crate::face_check::face_check(&part, &plan, Some(&cutters), None).unwrap();
        let rows = as_list(get(&fc, "rows"));
        for fid in ["F1", "F2", "F3", "F4", "F5", "F6"] {
            let row = rows.iter().find(|r| get_str(r, "id") == Some(fid)).unwrap();
            assert_eq!(get_str(row, "by"), Some("as_supplied"), "{fid} should be by=as_supplied");
            assert_eq!(get_str(row, "status"), Some("made"), "{fid} should be status=made");
        }
        assert_eq!(get_str(&fc, "status"), Some("made"), "every face should be satisfied");
        assert_eq!(fc["made"], fc["faces"]);
        });
    }

    #[test]
    fn tapped_hole_intent_plans_pt004342_8_03x29_5_as_m10_drill_and_tap() {
        with_stub_stock_engine(|| {
        let cutters = shop_cutters();

        // Without tapped intent: Ø8.03 x 29.5 blind flat-floor hole has no Ø8.03 drill and Ø6 end mill cannot reach 29.5 mm.
        let plain_body = sample_plate_body(json!({
            "face:0": {"kind": "face", "choice": "as_supplied", "face_ids": [0]},
            "face:1": {"kind": "face", "choice": "as_supplied", "face_ids": [1]},
            "face:2": {"kind": "face", "choice": "as_supplied", "face_ids": [2]},
            "face:3": {"kind": "face", "choice": "as_supplied", "face_ids": [3]},
            "face:4": {"kind": "face", "choice": "as_supplied", "face_ids": [4]},
            "face:5": {"kind": "face", "choice": "as_supplied", "face_ids": [5]}
        }));
        let plain_plan = crate::machining_route_plan::build_machining_route_plan(
            &plain_body,
            None,
            Some(&cutters),
            None,
        )
        .unwrap();
        let plain_part = crate::machining_source_analysis::machining_geometry_for_node(
            get(&plain_body, "geometry_data"),
            None,
            Some(true),
        )
        .unwrap();
        let plain_fc = crate::face_check::face_check(
            &plain_part,
            &plain_plan,
            Some(&cutters),
            None,
        )
        .unwrap();
        assert_eq!(
            get_str(&plain_fc, "status"),
            Some("not_made"),
            "without tapped intent, Ø8.03 x 29.5 mm flat-bottom hole should be unmakeable"
        );

        // With tapped intent (M10 x 1.5 on face 6 = F7): uses Ø8.5 mm standard drill (cone bottom) + M10 tap.
        let tapped_body = sample_plate_body(json!({
            "face:0": {"kind": "face", "choice": "as_supplied", "face_ids": [0]},
            "face:1": {"kind": "face", "choice": "as_supplied", "face_ids": [1]},
            "face:2": {"kind": "face", "choice": "as_supplied", "face_ids": [2]},
            "face:3": {"kind": "face", "choice": "as_supplied", "face_ids": [3]},
            "face:4": {"kind": "face", "choice": "as_supplied", "face_ids": [4]},
            "face:5": {"kind": "face", "choice": "as_supplied", "face_ids": [5]},
            "face:6": {
                "kind": "hole",
                "choice": "tapped",
                "face_ids": [6],
                "thread_designation": "M10",
                "thread_pitch_mm": 1.5,
                "thread_depth_mode": "blind",
                "thread_depth_mm": 20.0,
                "thread_class": "6H"
            }
        }));
        let tapped_plan = crate::machining_route_plan::build_machining_route_plan(
            &tapped_body,
            None,
            Some(&cutters),
            None,
        )
        .unwrap();
        let ops = as_list(get(&tapped_plan, "operations"));

        // Verify Ø8.5 mm tap-drill operation is planned with standard drill bit (no flat-bottom floor_tool).
        let drill_op = ops
            .iter()
            .find(|op| matches!(get_str(op, "operation_type"), Some("drill") | Some("side_drill")))
            .expect("tapped hole should emit a drill/side_drill op");
        let drill_hole = &as_list(get(get(drill_op, "params"), "holes"))[0];
        assert_eq!(drill_hole["diameter"].as_f64(), Some(8.5));
        assert_eq!(get_str(drill_hole, "method"), Some("drill"));
        assert_eq!(drill_hole["tool"]["diameter_mm"].as_f64(), Some(8.5));
        assert!(drill_hole["floor_tool"].is_null(), "tapped blind hole should use standard drill cone, not flat end mill");
        assert_eq!(drill_hole["tapped_hole"], json!(true));

        // Verify M10 x 1.5 threading op is planned with M10 tap tool.
        let tap_op = ops
            .iter()
            .find(|op| get_str(op, "operation_type") == Some("threading"))
            .expect("tapped hole should emit a threading op");
        assert_eq!(tap_op["params"]["tool"]["name"].as_str(), Some("M10 x 1.5 Spiral Flute Tap"));
        let tap_thread = &as_list(get(get(tap_op, "params"), "threads"))[0];
        assert_eq!(get_str(tap_thread, "size"), Some("M10"));
        assert_eq!(tap_thread["drill_mm"].as_f64(), Some(8.5));

        // Verify face_check passes BOTH the hole cylinder F7 and its CAD flat floor F8!
        let tapped_part = crate::machining_source_analysis::machining_geometry_for_node(
            get(&tapped_body, "geometry_data"),
            None,
            Some(true),
        )
        .unwrap();
        let tapped_fc = crate::face_check::face_check(
            &tapped_part,
            &tapped_plan,
            Some(&cutters),
            None,
        )
        .unwrap();
        assert_eq!(get_str(&tapped_fc, "status"), Some("made"), "tapped hole cylinder and floor must both be made");
        assert_eq!(tapped_fc["made"], tapped_fc["faces"]);
        let rows = as_list(get(&tapped_fc, "rows"));
        for fid in ["F7", "F8"] {
            let row = rows.iter().find(|r| get_str(r, "id") == Some(fid)).unwrap();
            assert_eq!(get_str(row, "status"), Some("made"), "{fid} should be made");
            assert_eq!(get_str(row, "by"), Some("hole"), "{fid} should be made by hole");
        }
        });
    }

    #[test]
    fn operation_whose_faces_are_all_as_supplied_is_skipped() {
        let intents = parse_feature_intents(&json!({
            "feature_intents": {
                "f10": {"kind": "face", "choice": "as_supplied", "face_ids": [9, 10]}
            }
        }));
        let env = AsSuppliedEnvelope::default();
        let mut op = MachiningPlanOperation::new(
            "op16_profile",
            17,
            "profile_pocket",
            "Cleanup profile",
            "desc",
            json!({"source_face_ids": ["F10", "F11"]}),
        );
        op.feature_ids = vec!["F10".into(), "F11".into()];
        assert!(is_operation_all_as_supplied(&op, &intents, &env));

        // Partially marked operation must NOT be skipped.
        let mut partial = op.clone();
        partial.params = json!({"source_face_ids": ["F10", "F12"]});
        partial.feature_ids = vec!["F10".into(), "F12".into()];
        assert!(!is_operation_all_as_supplied(&partial, &intents, &env));
    }
}
