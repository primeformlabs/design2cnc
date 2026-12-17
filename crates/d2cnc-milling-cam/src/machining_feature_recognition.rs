//! 1:1 Rust port of `backend/app/services/machining_feature_recognition.py` (646 lines, 23 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Differences from Python:
//! * `recognize_from_geometry` keeps the stub signature (no `ScResult`): `int()` of an infinite or NaN
//!   `countersink_count` (Python `OverflowError` / `ValueError`) is a panic here.
//! * A NaN or infinite number (Python keeps it in the dict) is JSON null here.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::brep_feature_extractor::{brep_extraction_capability, BrepFeatureExtractor, OccShape};
use crate::part_holes::model_threads;
use crate::shared::prelude::*;

#[cfg(feature = "solidcore")]
use d2cnc_cad::sc_occ as occ;

pub const FEATURE_RECOGNITION_VERSION: &str = "cnc-machining-features-v1";
pub const SMALL_FEATURE_MM: f64 = 0.5;
pub const FEATURE_LEDGER_BUCKETS: [&str; 14] = [
    "holes",
    "countersinks",
    "counterbores",
    "threads",
    "side_bores",
    "pockets",
    "slots",
    "profiles",
    "raised_profiles",
    "planar_steps",
    "cylindrical_grooves",
    "milling_surfaces",
    "milling_contours",
    "milling_slots",
];

fn fv(value: f64) -> Value {
    num_f(value)
}

/// `x or {}` / `x or []`.
fn or_empty(v: &Value) -> &Value {
    if truthy(v) { v } else { &NONE }
}

/// `_number(v) or default`: a zero number is the default too.
fn number_or(v: &Value, default: f64) -> f64 {
    _number(v).filter(|value| *value != 0.0).unwrap_or(default)
}

/// `list(v or [])`.
fn list_of(v: &Value) -> Vec<Value> {
    as_list(or_empty(v)).to_vec()
}

/// `d[key]` of a dict.
fn key_of<'a>(v: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(v).and_then(|map| map.get(key)).ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

/// `float(d[key])`.
fn float_key(v: &Value, key: &str) -> ScResult<f64> {
    py_float(key_of(v, key)?)
}

// py: backend/app/services/machining_feature_recognition.py::_number @ 0e517b90004b
pub fn _number(value: &Value) -> Option<f64> {
    // py-suspect-ok
    if value.is_null() { None } else { py_float(value).ok() }
}

// py: backend/app/services/machining_feature_recognition.py::_axis_name @ 49a562c8b7c8
/// ``tolerance``: Python default 0.75.
pub fn _axis_name(axis: &Value, tolerance: Option<f64>) -> Option<String> {
    let tolerance = tolerance.unwrap_or(0.75);
    if !is_dict(axis) {
        return None;
    }
    let mut best: Option<(&str, f64)> = None;
    for key in ["x", "y", "z"] {
        let value = number_or(get(axis, key), 0.0).abs();
        if best.map_or(true, |(_, score)| value > score) {
            best = Some((key, value));
        }
    }
    let (name, score) = best?;
    if score >= tolerance { Some(name.to_string()) } else { None }
}

// py: backend/app/services/machining_feature_recognition.py::_axis_sign @ 5088d196a67b
pub fn _axis_sign(axis: &Value, name: Option<&str>) -> i64 {
    let Some(name) = name.filter(|name| !name.is_empty()) else { return 1 };
    if !is_dict(axis) {
        return 1;
    }
    if number_or(get(axis, name), 0.0) >= 0.0 { 1 } else { -1 }
}

// py: backend/app/services/machining_feature_recognition.py::_axis_parallel @ 3d3baaf3161a
/// ``tolerance``: Python default 0.92.
pub fn _axis_parallel(first: &Value, second: &Value, tolerance: Option<f64>) -> bool {
    let tolerance = tolerance.unwrap_or(0.92);
    if !is_dict(first) || !is_dict(second) {
        return false;
    }
    let dot = (number_or(get(first, "x"), 0.0) * number_or(get(second, "x"), 0.0)
        + number_or(get(first, "y"), 0.0) * number_or(get(second, "y"), 0.0)
        + number_or(get(first, "z"), 0.0) * number_or(get(second, "z"), 0.0))
    .abs();
    dot >= tolerance
}

// py: backend/app/services/machining_feature_recognition.py::_center_distance @ ca0e1a803006
pub fn _center_distance(first: &Value, second: &Value) -> Option<f64> {
    if !is_dict(first) || !is_dict(second) {
        return None;
    }
    let fx = _number(get(first, "x"))?;
    let fy = _number(get(first, "y"))?;
    let fz = _number(get(first, "z"))?;
    let sx = _number(get(second, "x"))?;
    let sy = _number(get(second, "y"))?;
    let sz = _number(get(second, "z"))?;
    Some(((fx - sx).powf(2.0) + (fy - sy).powf(2.0) + (fz - sz).powf(2.0)).sqrt())
}

// py: backend/app/services/machining_feature_recognition.py::_dedupe_features @ 96d1e12763a1
pub fn _dedupe_features(features: &[Value], keys: &[&str]) -> Vec<Value> {
    let mut seen: Vec<Vec<Value>> = Vec::new();
    let mut deduped: Vec<Value> = Vec::new();
    for feature in features {
        let key: Vec<Value> = keys.iter().map(|item| get(feature, item).clone()).collect();
        if seen.iter().any(|known| known.iter().zip(key.iter()).all(|(a, b)| py_eq(a, b))) {
            continue;
        }
        seen.push(key);
        deduped.push(feature.clone());
    }
    deduped
}

// py: backend/app/services/machining_feature_recognition.py::_feature_id @ 1f614acd1380
pub fn _feature_id(feature: &Value, bucket: &str, index: i64) -> String {
    for key in ["id", "feature_id", "thread_id", "face_id", "source_face_id", "source_region_id", "linked_hole_id"] {
        let value = get(feature, key);
        if truthy(value) {
            return py_str(value);
        }
    }
    format!("{bucket}-{index}")
}

// py: backend/app/services/machining_feature_recognition.py::_feature_access_side @ 530265dee24a
pub fn _feature_access_side(feature: &Value) -> Option<String> {
    let side = or(get(feature, "side"), get(feature, "face_selector"));
    if truthy(side) {
        return Some(py_str(side));
    }
    let axis = get(feature, "axis");
    let name = _axis_name(axis, None)?;
    Some(format!("{}{}", if _axis_sign(axis, Some(&name)) >= 0 { "+" } else { "-" }, name.to_uppercase()))
}

// py: backend/app/services/machining_feature_recognition.py::_feature_dimensions @ 459686896a5a
pub fn _feature_dimensions(feature: &Value) -> Value {
    let keys = [
        "diameter",
        "major_diameter",
        "countersink_diameter",
        "radius",
        "length",
        "width",
        "height",
        "depth",
        "area",
        "angular_span_deg",
        "upper_length",
        "upper_width",
        "base_height",
    ];
    let mut dimensions = JsonMap::new();
    for key in keys {
        if let Some(value) = _number(get(feature, key)) {
            dimensions.insert(key.to_string(), fv(py_round(value, 4)));
        }
    }
    let bbox = get(feature, "bbox");
    if is_dict(bbox) {
        for key in ["length", "width", "height"] {
            if let Some(value) = _number(get(bbox, key)) {
                if !dimensions.contains_key(key) {
                    dimensions.insert(key.to_string(), fv(py_round(value, 4)));
                }
            }
        }
    }
    Value::Object(dimensions)
}

// py: backend/app/services/machining_feature_recognition.py::_feature_center @ 86ca8a89f67f
pub fn _feature_center(feature: &Value) -> Option<Value> {
    let center = get(feature, "center");
    if !is_dict(center) {
        return None;
    }
    let cx = _number(get(center, "x"))?;
    let cy = _number(get(center, "y"))?;
    let cz = _number(get(center, "z"))?;
    Some(json!({"x": fv(py_round(cx, 4)), "y": fv(py_round(cy, 4)), "z": fv(py_round(cz, 4))}))
}

// py: backend/app/services/machining_feature_recognition.py::_feature_ledger @ b14ae9c10570
pub fn _feature_ledger(features: &Value) -> Vec<Value> {
    let mut ledger: Vec<Value> = Vec::new();
    let mut seen: IndexSet<(String, String)> = IndexSet::new();
    for bucket in FEATURE_LEDGER_BUCKETS {
        for (index, feature) in items_if_list(or_empty(get(features, bucket))).iter().enumerate() {
            if !is_dict(feature) {
                continue;
            }
            let feature_id = _feature_id(feature, bucket, index as i64 + 1);
            let key = (bucket.to_string(), feature_id.clone());
            if seen.contains(&key) {
                continue;
            }
            seen.insert(key);
            let source = or(get(feature, "source"), or(get(features, "source"), &json!("geometry_data"))).clone();
            ledger.push(json!({
                "id": feature_id,
                "source_bucket": bucket,
                "type": py_str(or(get(feature, "type"), &json!(bucket.trim_end_matches('s')))),
                "access_side": _feature_access_side(feature),
                "confidence": py_str(or(get(feature, "confidence"), &json!("inferred"))),
                "dimensions": _feature_dimensions(feature),
                "center": _feature_center(feature),
                "source": py_str(&source),
                "preview_status": "unplanned",
                "preview_operation_ids": [],
                "coverage_note": get(feature, "coverage_note").clone(),
            }));
        }
    }
    ledger
}

/// Build a structured, machine-planning feature layer from STEP geometry.
///
/// This is intentionally conservative. It records exact analytic features when
/// topology proves them, then adds clearly marked inferred features only where
/// D2O already had equivalent route intent.
pub struct MachiningFeatureRecognizer;

impl MachiningFeatureRecognizer {
    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer.recognize_from_shape @ 3e606e19f47e
    /// ``threads``: Python default None.
    pub fn recognize_from_shape(&self, shape: &OccShape, bbox: &Value, holes: &[Value], threads: Option<&[Value]>) -> ScResult<Value> {
        let mut brep_features = BrepFeatureExtractor.extract(shape, bbox)?;
        let hole_classification = crate::sheet_feature_classification::classify_cylindrical_hole_candidates(
            holes,
            as_list(or_empty(get(&brep_features, "faces"))),
        )?;
        let mut holes: Vec<Value> = as_list(key_of(&hole_classification, "holes")?).to_vec();
        #[cfg(feature = "solidcore")]
        let (through_csk_holes, through_csk_items, through_csk_faces) =
            self._through_countersinks(shape, bbox, as_list(or_empty(get(&brep_features, "faces"))), &holes)?;
        #[cfg(not(feature = "solidcore"))]
        let (through_csk_holes, through_csk_items, through_csk_faces): (Vec<Value>, Vec<Value>, IndexSet<String>) =
            (Vec::new(), Vec::new(), IndexSet::new());
        holes.extend(through_csk_holes);
        // An opening through the part with a wall of a hole (a hole with a flat) is that hole, not a pocket (#1493).
        let mut hole_faces: IndexSet<String> = IndexSet::new();
        for hole in &holes {
            let listed = get(hole, "source_face_ids");
            let faces: Vec<Value> = if truthy(listed) { as_list(listed).to_vec() } else { vec![get(hole, "face_id").clone()] };
            for face in faces {
                if truthy(&face) {
                    hole_faces.insert(py_str(&face));
                }
            }
        }
        for key in ["pockets", "slots"] {
            let kept: Vec<Value> = as_list(or_empty(get(&brep_features, key)))
                .iter()
                .filter(|feature| {
                    !truthy(get(feature, "through"))
                        || !as_list(or_empty(get(or_empty(get(feature, "boundary_check")), "wall_face_ids")))
                            .iter()
                            .any(|wall| wall.as_str().is_some_and(|name| hole_faces.contains(name)))
                })
                .cloned()
                .collect();
            brep_features[key] = Value::Array(kept);
        }
        let threads_value = Value::Array(threads.map(|list| list.to_vec()).unwrap_or_default());
        let mut planar_regions: Vec<Value> = Vec::new();
        let mut countersinks: Vec<Value> = through_csk_items;
        let counterbores: Vec<Value> = Vec::new();

        #[cfg(not(feature = "solidcore"))]
        {
            // The OCC import fails: the geometry only.
            return Ok(self.recognize_from_geometry(
                &json!({"bounding_box": bbox, "holes": holes, "threads": threads_value}),
                None,
            ));
        }

        #[cfg(feature = "solidcore")]
        {
            use occ::GeomAbs::GeomAbs_SurfaceType;
            use occ::TopAbs::TopAbs_ShapeEnum;
            let occ_error = |error: occ::OccError| ScError::RuntimeError(format!("{error:?}"));
            let mut face_index: i64 = 0;
            let mut exp = occ::TopExp::TopExp_Explorer::new(shape, TopAbs_ShapeEnum::TopAbs_FACE).map_err(occ_error)?;
            while exp.More() {
                face_index += 1;
                let mut one = || -> ScResult<()> {
                    let face = occ::TopoDS::topods::Face(&exp.Current().map_err(occ_error)?).map_err(occ_error)?;
                    let adaptor = occ::BRepAdaptor::BRepAdaptor_Surface::new(&face).map_err(occ_error)?;
                    let surface_type = adaptor.GetType();
                    let face_bbox = self._face_bbox(&face)?;
                    if surface_type == GeomAbs_SurfaceType::GeomAbs_Plane {
                        let direction = adaptor.Plane().map_err(occ_error)?.Axis().Direction();
                        let normal = json!({"x": fv(direction.X()), "y": fv(direction.Y()), "z": fv(direction.Z())});
                        if _axis_name(&normal, None).is_some() {
                            let mut props = occ::GProp::GProp_GProps::new();
                            occ::BRepGProp::brepgprop::SurfaceProperties(&face, &mut props).map_err(occ_error)?;
                            planar_regions.push(self._planar_region_payload(face_index, &normal, &face_bbox, props.Mass())?);
                        }
                    } else if surface_type == GeomAbs_SurfaceType::GeomAbs_Cone {
                        let fid = format!("F{face_index}");
                        if through_csk_faces.contains(&fid) {
                            return Ok(());
                        }
                        let brep_face = as_list(or_empty(get(&brep_features, "faces")))
                            .iter()
                            .find(|f| is_dict(f) && get(f, "id").as_str() == Some(fid.as_str()));
                        // External cones (outer OD chamfers, protruding revolved cavity slopes) are never hole countersinks.
                        if brep_face.and_then(|f| get(f, "material_side").as_str()) == Some("external") {
                            return Ok(());
                        }
                        let cone_analytic = brep_face.map(|f| get(f, "analytic_geometry")).unwrap_or(&NONE);
                        let inc_angle = _number(get(cone_analytic, "included_angle_deg"));
                        if let Some(ang) = inc_angle {
                            if !(45.0..=150.0).contains(&ang) {
                                return Ok(());
                            }
                        }
                        let minor_d = _number(get(cone_analytic, "minor_diameter_mm"))
                            .or_else(|| _number(get(cone_analytic, "minor_radius_mm")).map(|r| r * 2.0));
                        let cone = adaptor.Cone().map_err(occ_error)?;
                        let direction = cone.Axis().Direction();
                        let axis = json!({"x": fv(direction.X()), "y": fv(direction.Y()), "z": fv(direction.Z())});
                        let location = cone.Location();
                        let center = json!({"x": fv(location.X()), "y": fv(location.Y()), "z": fv(location.Z())});
                        let linked = self._nearest_aligned_hole(&center, &axis, &holes, 3.0).filter(|h| {
                            let Some(hd) = _number(get(h, "diameter")).filter(|d| *d > 0.0) else {
                                return true;
                            };
                            minor_d.map_or(true, |md| md <= hd + 1.0 && md >= hd - 1.0)
                        });
                        // Only emit cones linked to a matching hole (full-depth through-countersinks without
                        // a cylindrical barrel were already captured by `_through_countersinks` above).
                        if linked.is_some() {
                            if let Some(mut cone_feature) =
                                self._conical_feature_payload(face_index, &center, &axis, &face_bbox, linked.as_ref())?
                            {
                                if let Some(ang) = inc_angle {
                                    cone_feature["angle"] = fv(py_round(ang, 2));
                                }
                                if let Some(open_s) = brep_face.and_then(|f| get(f, "open_side").as_str()) {
                                    cone_feature["open_side"] = json!(open_s);
                                }
                                countersinks.push(cone_feature);
                            }
                        }
                    }
                    Ok(())
                };
                // Python `except Exception: pass`.
                let _ = one();
                exp.Next();
            }

            if truthy(get(&brep_features, "planar_regions")) {
                planar_regions = as_list(&brep_features["planar_regions"]).to_vec();
            }

            let from_brep = |key: &str| or(get(&brep_features, key), &json!([])).clone();
            let mut features = self.recognize_from_geometry(
                &json!({
                    "bounding_box": bbox,
                    "holes": holes,
                    "threads": threads_value,
                    "countersinks": countersinks,
                    "counterbores": counterbores,
                    "planar_regions": planar_regions,
                    "planar_levels": from_brep("planar_levels"),
                    "planar_steps": from_brep("planar_steps"),
                    "raised_profiles": from_brep("raised_profiles"),
                    "pockets": from_brep("pockets"),
                    "slots": from_brep("slots"),
                    "profiles": from_brep("profiles"),
                    "cylindrical_grooves": from_brep("cylindrical_grooves"),
                    "faces": from_brep("faces"),
                    "sheet_topology": or(get(&brep_features, "sheet_topology"), &json!({})).clone(),
                }),
                None,
            );
            features["source"] = json!("pythonocc_topology");
            features["brep_extractor"] = json!({
                "version": get(&brep_features, "version").clone(),
                "coverage": or(get(&brep_features, "coverage"), &json!({})).clone(),
            });
            features["faces"] = from_brep("faces");
            features["sheet_topology"] = or(get(&brep_features, "sheet_topology"), &json!({})).clone();
            features["planar_regions"] = Value::Array(planar_regions);
            features["planar_levels"] = from_brep("planar_levels");
            features["planar_steps"] = from_brep("planar_steps");
            features["countersinks"] =
                Value::Array(_dedupe_features(&countersinks, &["linked_hole_id", "major_diameter", "side", "center"]));
            features["counterbores"] = Value::Array(counterbores);
            if truthy(get(&brep_features, "raised_profiles")) {
                features["raised_profiles"] = from_brep("raised_profiles");
            } else {
                features["raised_profiles"] = Value::Array(self._infer_raised_profiles(&features, bbox));
            }
            for key in ["pockets", "slots", "profiles", "cylindrical_grooves"] {
                let value = or(get(&brep_features, key), or(get(&features, key), &json!([]))).clone();
                features[key] = value;
            }
            features["excluded_hole_candidates"] = key_of(&hole_classification, "excluded")?.clone();
            let mut classification = JsonMap::new();
            if let Some(map) = as_dict(&hole_classification) {
                for (key, value) in map {
                    if !["holes", "excluded", "unverified"].contains(&key.as_str()) {
                        classification.insert(key.clone(), value.clone());
                    }
                }
            }
            let unverified: Vec<Value> = as_list(key_of(&hole_classification, "unverified")?)
                .iter()
                .filter(|item| truthy(get(item, "feature_id")))
                .map(|item| json!(py_str(get(item, "feature_id"))))
                .collect();
            classification.insert("unverified_feature_ids".into(), Value::Array(unverified));
            features["hole_classification"] = Value::Object(classification);
            features["feature_ledger"] = Value::Array(_feature_ledger(&features));
            features["coverage"] = self._coverage(&features);
            Ok(features)
        }
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer.recognize_from_geometry @ 6dfea5ffb03a
    pub fn recognize_from_geometry(&self, geometry: &Value, cfg: Option<&Value>) -> Value {
        let empty = json!({});
        let cfg = cfg.filter(|value| truthy(value)).unwrap_or(&empty);
        let holes: Vec<Value> = items_if_list(or_empty(get(geometry, "holes")))
            .iter()
            .filter(|hole| is_dict(hole) && number_or(get(hole, "diameter"), 0.0) >= SMALL_FEATURE_MM && is_dict(get(hole, "center")))
            .cloned()
            .collect();
        let top_holes: Vec<Value> = holes.iter().filter(|hole| self._is_top_access(hole)).cloned().collect();
        let side_holes: Vec<Value> = holes.iter().filter(|hole| !self._is_top_access(hole)).cloned().collect();
        let side_bores = self._side_bores(&side_holes, or_empty(get(geometry, "bounding_box")));
        let thread_source = or(get(cfg, "thread_list"), get(geometry, "threads"));
        let threads = self._thread_features(&Value::Array(model_threads(thread_source)), &holes);
        let mut countersinks: Vec<Value> = list_of(get(geometry, "countersinks"));

        let inferred_countersinks = self._configured_countersinks(cfg, geometry, &top_holes, &threads);
        if !inferred_countersinks.is_empty() && countersinks.is_empty() {
            countersinks = inferred_countersinks;
        }

        let milling_slots = get(geometry, "milling_slots");
        let milling_slots = if is_list(milling_slots) {
            milling_slots.clone()
        } else if !milling_slots.is_null() {
            json!([{}])
        } else {
            json!([])
        };
        let mut features = json!({
            "version": FEATURE_RECOGNITION_VERSION,
            "source": or(get(geometry, "parse_source"), &json!("geometry_data")).clone(),
            "holes": holes,
            "top_holes": top_holes,
            "side_holes": side_holes,
            "side_bores": side_bores,
            "threads": threads,
            "countersinks": countersinks,
            "counterbores": list_of(get(geometry, "counterbores")),
            "planar_regions": list_of(get(geometry, "planar_regions")),
            "planar_levels": list_of(get(geometry, "planar_levels")),
            "planar_steps": list_of(get(geometry, "planar_steps")),
            "raised_profiles": list_of(get(geometry, "raised_profiles")),
            "pockets": list_of(get(geometry, "pockets")),
            "slots": list_of(get(geometry, "slots")),
            "profiles": list_of(get(geometry, "profiles")),
            "cylindrical_grooves": list_of(get(geometry, "cylindrical_grooves")),
            "milling_surfaces": list_of(get(geometry, "milling_surfaces")),
            "milling_contours": list_of(get(geometry, "milling_contours")),
            "milling_slots": milling_slots,
        });
        features["feature_ledger"] = Value::Array(_feature_ledger(&features));
        features["coverage"] = self._coverage(&features);
        features
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._face_bbox @ a6f4e30a74ae
    pub fn _face_bbox(&self, face: &OccShape) -> ScResult<Value> {
        #[cfg(not(feature = "solidcore"))]
        {
            Err(ScError::RuntimeError("needs the occt feature".into()))
        }
        #[cfg(feature = "solidcore")]
        {
            let occ_error = |error: occ::OccError| ScError::RuntimeError(format!("{error:?}"));
            let mut bbox = occ::Bnd::Bnd_Box::new();
            occ::BRepBndLib::brepbndlib::Add(face, &mut bbox).map_err(occ_error)?;
            let (x_min, y_min, z_min, x_max, y_max, z_max) = bbox.Get().map_err(occ_error)?;
            Ok(json!({
                "x_min": fv(x_min),
                "x_max": fv(x_max),
                "y_min": fv(y_min),
                "y_max": fv(y_max),
                "z_min": fv(z_min),
                "z_max": fv(z_max),
                "length": fv(py_max2(x_max - x_min, 0.0)),
                "width": fv(py_max2(y_max - y_min, 0.0)),
                "height": fv(py_max2(z_max - z_min, 0.0)),
                "x_center": fv((x_min + x_max) / 2.0),
                "y_center": fv((y_min + y_max) / 2.0),
                "z_center": fv((z_min + z_max) / 2.0),
            }))
        }
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._planar_region_payload @ c22a5165a63f
    pub fn _planar_region_payload(&self, face_index: i64, normal: &Value, bbox: &Value, area: f64) -> ScResult<Value> {
        let axis = _axis_name(normal, None).unwrap_or_else(|| "z".to_string());
        let sign = _axis_sign(normal, Some(&axis));
        let side = format!("{}{}", if sign >= 0 { "+" } else { "-" }, axis.to_uppercase());
        let (length, width) = match axis.as_str() {
            "x" => (float_key(bbox, "width")?, float_key(bbox, "height")?),
            "y" => (float_key(bbox, "length")?, float_key(bbox, "height")?),
            _ => (float_key(bbox, "length")?, float_key(bbox, "width")?),
        };
        Ok(json!({
            "id": format!("planar-face-{face_index}"),
            "type": "planar_region",
            "side": side,
            "axis": normal,
            "center": {"x": key_of(bbox, "x_center")?.clone(), "y": key_of(bbox, "y_center")?.clone(), "z": key_of(bbox, "z_center")?.clone()},
            "bbox": bbox,
            "length": fv(py_round(length, 3)),
            "width": fv(py_round(width, 3)),
            "area": fv(py_round(area, 3)),
            "confidence": "exact",
        }))
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._conical_feature_payload @ fb94af0e17c9
    /// Recognize full-depth through-countersinks in thin plates where the cone spans the full plate thickness
    /// and leaves no cylindrical barrel wall beneath it. Returns `(synthetic_holes, linked_countersinks, consumed_face_ids)`.
    #[cfg(feature = "solidcore")]
    pub fn _through_countersinks(
        &self,
        shape: &OccShape,
        part_bbox: &Value,
        faces: &[Value],
        existing_holes: &[Value],
    ) -> ScResult<(Vec<Value>, Vec<Value>, IndexSet<String>)> {
        use occ::BRepClass3d::BRepClass3d_SolidClassifier;
        use occ::gp::gp_Pnt;
        use occ::TopAbs::TopAbs_State;

        struct ConeInfo {
            face_id: String,
            axis_name: String,
            axis_idx: usize,
            open_side: String,
            open_sign: f64,
            transverse: [f64; 2],
            z_lo: f64,
            z_hi: f64,
            minor_d: f64,
            major_d: f64,
            angle_deg: f64,
            span_deg: f64,
        }

        let mut candidates: Vec<ConeInfo> = Vec::new();
        for face in faces {
            if !is_dict(face) || get(face, "type").as_str() != Some("cone") {
                continue;
            }
            if get(face, "material_side").as_str() != Some("internal") {
                continue;
            }
            let Some(axis_name) = get(face, "axis_name").as_str().map(str::to_string) else { continue };
            let Some(axis_idx) = ["x", "y", "z"].iter().position(|k| *k == axis_name.as_str()) else { continue };
            let Some(open_side) = get(face, "open_side").as_str().map(str::to_string) else { continue };
            let open_sign = if open_side.starts_with('+') { 1.0 } else if open_side.starts_with('-') { -1.0 } else { continue };
            let analytic = get(face, "analytic_geometry");
            let Some(minor_d) = _number(get(analytic, "minor_diameter_mm")) else { continue };
            let Some(major_d) = _number(get(analytic, "major_diameter_mm")) else { continue };
            let Some(angle_deg) = _number(get(analytic, "included_angle_deg")) else { continue };
            let Some(span_deg) = _number(get(face, "angular_span_deg")) else { continue };
            let axial = as_list(get(analytic, "axial_range_mm"));
            if axial.len() != 2 {
                continue;
            }
            let (Some(a0), Some(a1)) = (_number(&axial[0]), _number(&axial[1])) else { continue };
            let (z_lo, z_hi) = if a0 <= a1 { (a0, a1) } else { (a1, a0) };
            let depth = z_hi - z_lo;
            // Strict geometric filters: real through-hole minor bore, clear taper, standard countersink angle band
            // (60°, 82°, 90°, 100°, 120° within ±3° — rejects revolved 3D cavity frustums like 73.74°).
            let standard_csk_angle = [60.0_f64, 82.0, 90.0, 100.0, 120.0]
                .iter()
                .any(|&std_a| (angle_deg - std_a).abs() <= 3.0);
            if minor_d < 0.5 || major_d <= minor_d + 0.2 || depth < 0.1 || !standard_csk_angle {
                continue;
            }
            let origin = as_list(get(analytic, "axis_origin_mm"));
            let c = if origin.len() == 3 {
                match (_number(&origin[0]), _number(&origin[1]), _number(&origin[2])) {
                    (Some(x), Some(y), Some(z)) => [x, y, z],
                    _ => continue,
                }
            } else {
                let ctr = get(face, "center");
                match (_number(get(ctr, "x")), _number(get(ctr, "y")), _number(get(ctr, "z"))) {
                    (Some(x), Some(y), Some(z)) => [x, y, z],
                    _ => continue,
                }
            };
            let other: Vec<usize> = (0..3).filter(|&i| i != axis_idx).collect();
            let transverse = [c[other[0]], c[other[1]]];
            // Skip cones already coaxial with and axially adjacent to an existing cylindrical hole
            // (check perpendicular radial distance + axial range rather than 3D origin distance,
            // because a cylinder's CAD axis_origin_mm may sit outside its trimmed axial range, d2o#2338).
            let axis_vec = match axis_idx {
                0 => json!({"x": 1.0, "y": 0.0, "z": 0.0}),
                1 => json!({"x": 0.0, "y": 1.0, "z": 0.0}),
                _ => json!({"x": 0.0, "y": 0.0, "z": 1.0}),
            };
            let axis_keys = ["x", "y", "z"];
            let has_coaxial_barrel = existing_holes.iter().any(|hole| {
                if !is_dict(hole) || !_axis_parallel(&axis_vec, get(hole, "axis"), None) {
                    return false;
                }
                let hc = get(hole, "center");
                let (Some(hx), Some(hy), Some(hz)) =
                    (_number(get(hc, "x")), _number(get(hc, "y")), _number(get(hc, "z")))
                else {
                    return false;
                };
                let h_arr = [hx, hy, hz];
                let radial = ((h_arr[other[0]] - transverse[0]).powi(2) + (h_arr[other[1]] - transverse[1]).powi(2)).sqrt();
                if radial > 0.3 {
                    return false;
                }
                // Check axial adjacency/overlap against the hole's B-Rep face range when available.
                let hole_fid = or(get(hole, "face_id"), get(hole, "feature_id"));
                let hole_range = if truthy(hole_fid) {
                    let fid_str = py_str(hole_fid);
                    faces.iter().find(|f| is_dict(f) && py_str(get(f, "id")) == fid_str).and_then(|f| {
                        let ar = as_list(get(get(f, "analytic_geometry"), "axial_range_mm"));
                        if ar.len() == 2 {
                            if let (Some(a), Some(b)) = (_number(&ar[0]), _number(&ar[1])) {
                                return Some((a.min(b), a.max(b)));
                            }
                        }
                        let fb = get(f, "bbox");
                        let lo = _number(get(fb, &format!("{}_min", axis_keys[axis_idx])))?;
                        let hi = _number(get(fb, &format!("{}_max", axis_keys[axis_idx])))?;
                        Some((lo.min(hi), lo.max(hi)))
                    })
                } else {
                    None
                };
                match hole_range {
                    Some((h_lo, h_hi)) => z_lo <= h_hi + 1.0 && z_hi >= h_lo - 1.0,
                    None => {
                        let h_depth = number_or(get(hole, "depth"), 0.0).abs();
                        let h_mid = h_arr[axis_idx];
                        z_lo <= h_mid + h_depth + 1.0 && z_hi >= h_mid - h_depth - 1.0
                    }
                }
            });
            if has_coaxial_barrel {
                continue;
            }
            candidates.push(ConeInfo {
                face_id: py_str(get(face, "id")),
                axis_name,
                axis_idx,
                open_side,
                open_sign,
                transverse,
                z_lo,
                z_hi,
                minor_d,
                major_d,
                angle_deg,
                span_deg,
            });
        }

        if candidates.is_empty() {
            return Ok((Vec::new(), Vec::new(), IndexSet::new()));
        }

        // Group coaxial cone faces (e.g. split 180° half-cones) belonging to the same physical through-countersink.
        let mut groups: Vec<Vec<&ConeInfo>> = Vec::new();
        for cand in &candidates {
            let mut placed = false;
            for group in &mut groups {
                let rep = group[0];
                if rep.axis_idx == cand.axis_idx
                    && rep.open_side == cand.open_side
                    && (rep.transverse[0] - cand.transverse[0]).abs() <= 0.15
                    && (rep.transverse[1] - cand.transverse[1]).abs() <= 0.15
                    && (rep.z_lo - cand.z_lo).abs() <= 0.15
                    && (rep.z_hi - cand.z_hi).abs() <= 0.15
                    && (rep.minor_d - cand.minor_d).abs() <= 0.15
                    && (rep.major_d - cand.major_d).abs() <= 0.15
                    && (rep.angle_deg - cand.angle_deg).abs() <= 1.0
                {
                    group.push(cand);
                    placed = true;
                    break;
                }
            }
            if !placed {
                groups.push(vec![cand]);
            }
        }

        let mut clf = BRepClass3d_SolidClassifier::new(shape)
            .map_err(|e| ScError::RuntimeError(format!("{e:?}")))?;
        let mut classify_pt = |pt: [f64; 3]| -> Option<TopAbs_State> {
            clf.Perform(&gp_Pnt::new(pt[0], pt[1], pt[2]), 1e-4)
                .ok()
                .map(|()| clf.State())
        };

        let mut synthetic_holes: Vec<Value> = Vec::new();
        let mut synthetic_countersinks: Vec<Value> = Vec::new();
        let mut consumed: IndexSet<String> = IndexSet::new();

        for group in groups {
            let total_span: f64 = group.iter().map(|c| c.span_deg).sum();
            if total_span < 350.0 {
                continue;
            }
            let rep = group[0];
            let z_lo = group.iter().map(|c| c.z_lo).fold(f64::INFINITY, f64::min);
            let z_hi = group.iter().map(|c| c.z_hi).fold(f64::NEG_INFINITY, f64::max);
            let depth = z_hi - z_lo;
            let minor_d = group.iter().map(|c| c.minor_d).fold(f64::INFINITY, f64::min);
            let major_d = group.iter().map(|c| c.major_d).fold(f64::NEG_INFINITY, f64::max);
            let angle_deg = group.iter().map(|c| c.angle_deg).sum::<f64>() / group.len() as f64;
            let other: Vec<usize> = (0..3).filter(|&i| i != rep.axis_idx).collect();
            let make_pt = |axial: f64| -> [f64; 3] {
                let mut p = [0.0; 3];
                p[other[0]] = rep.transverse[0];
                p[other[1]] = rep.transverse[1];
                p[rep.axis_idx] = axial;
                p
            };
            // Verify the cone is genuinely open to air at the midpoint AND just beyond both ends,
            // AND that its narrow minor-bore exit is genuinely open through to the outside of the
            // solid (not a blind revolved cavity frustum sitting in front of a solid plate wall, d2o#2327).
            let eps = py_min2(0.15, depth * 0.25).max(0.02);
            let p_mid = make_pt(0.5 * (z_lo + z_hi));
            let p_lo = make_pt(z_lo - eps);
            let p_hi = make_pt(z_hi + eps);
            if !(classify_pt(p_mid) == Some(TopAbs_State::TopAbs_OUT)
                && classify_pt(p_lo) == Some(TopAbs_State::TopAbs_OUT)
                && classify_pt(p_hi) == Some(TopAbs_State::TopAbs_OUT))
            {
                continue;
            }
            let z_narrow = if rep.open_sign > 0.0 { z_lo } else { z_hi };
            let exit_sign = -rep.open_sign;
            let axis_key = ["x", "y", "z"][rep.axis_idx];
            let part_exit = if exit_sign > 0.0 {
                _number(get(part_bbox, &format!("{axis_key}_max"))).unwrap_or(z_narrow + 1.0)
            } else {
                _number(get(part_bbox, &format!("{axis_key}_min"))).unwrap_or(z_narrow - 1.0)
            };
            let exit_span = (part_exit - z_narrow) * exit_sign;
            if exit_span > eps {
                let probe_r = 0.55 * (minor_d * 0.5);
                let mut blocked_by_solid = false;
                for step in 1..=5 {
                    let frac = step as f64 / 5.0;
                    let z_probe = z_narrow + exit_sign * (eps + (exit_span - eps) * frac);
                    for &(dx, dy) in &[(0.0, 0.0), (probe_r, 0.0), (-probe_r, 0.0), (0.0, probe_r), (0.0, -probe_r)] {
                        let mut pt = make_pt(z_probe);
                        pt[other[0]] += dx;
                        pt[other[1]] += dy;
                        if classify_pt(pt) == Some(TopAbs_State::TopAbs_IN) {
                            blocked_by_solid = true;
                            break;
                        }
                    }
                    if blocked_by_solid {
                        break;
                    }
                }
                if blocked_by_solid {
                    continue;
                }
            }

            let mut face_ids: Vec<String> = group.iter().map(|c| c.face_id.clone()).collect();
            face_ids.sort_by_key(|id| id.trim_start_matches('F').parse::<u64>().unwrap_or(u64::MAX));
            face_ids.dedup();
            let primary_id = face_ids[0].clone();
            let primary_num = primary_id.trim_start_matches('F');

            let mut open_axis = [0.0; 3];
            open_axis[rep.axis_idx] = rep.open_sign;
            let hole_center = make_pt(0.5 * (z_lo + z_hi));
            let wide_axial = if rep.open_sign > 0.0 { z_hi } else { z_lo };
            let csk_center = make_pt(wide_axial);

            synthetic_holes.push(json!({
                "feature_id": primary_id,
                "face_id": primary_id,
                "source_face_ids": face_ids,
                "diameter": fv(py_round(minor_d, 3)),
                "depth": fv(py_round(depth, 3)),
                "axis": {"x": fv(open_axis[0]), "y": fv(open_axis[1]), "z": fv(open_axis[2])},
                "center": {"x": fv(py_round(hole_center[0], 6)), "y": fv(py_round(hole_center[1], 6)), "z": fv(py_round(hole_center[2], 6))},
                "angular_span_deg": 360.0,
                "partial_cylinder": false,
                "material_side": "internal",
                "classification": "closed_cylindrical_hole",
                "classification_reason": "through_countersink_cone_faces",
                "source": "through_countersink",
            }));
            synthetic_countersinks.push(json!({
                "id": format!("countersink-face-{primary_num}"),
                "type": "countersink",
                "linked_hole_id": primary_id,
                "face_ids": face_ids,
                "center": {"x": fv(py_round(csk_center[0], 6)), "y": fv(py_round(csk_center[1], 6)), "z": fv(py_round(csk_center[2], 6))},
                "axis": {"x": fv(open_axis[0]), "y": fv(open_axis[1]), "z": fv(open_axis[2])},
                "side": rep.open_side,
                "open_side": rep.open_side,
                "diameter": fv(py_round(minor_d, 3)),
                "major_diameter": fv(py_round(major_d, 3)),
                "depth": fv(py_round(depth, 3)),
                "angle": fv(py_round(angle_deg, 2)),
                "confidence": "exact",
                "source": "conical_surface",
            }));
            for fid in face_ids {
                consumed.insert(fid);
            }
        }
        Ok((synthetic_holes, synthetic_countersinks, consumed))
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._conical_feature_payload @ fb94af0e17c9
    pub fn _conical_feature_payload(&self, face_index: i64, center: &Value, axis: &Value, bbox: &Value, linked: Option<&Value>)
                                    -> ScResult<Option<Value>> {
        let axis_name = _axis_name(axis, None);
        let (major, depth) = match axis_name.as_deref() {
            Some("x") => (py_max2(float_key(bbox, "width")?, float_key(bbox, "height")?), float_key(bbox, "length")?),
            Some("y") => (py_max2(float_key(bbox, "length")?, float_key(bbox, "height")?), float_key(bbox, "width")?),
            _ => (py_max2(float_key(bbox, "length")?, float_key(bbox, "width")?), float_key(bbox, "height")?),
        };
        let linked = linked.filter(|hole| truthy(hole));
        let hole_diameter = linked.and_then(|hole| _number(get(hole, "diameter")));
        let hole_diameter = hole_diameter.filter(|value| *value != 0.0);
        if let Some(diameter) = hole_diameter {
            if major <= diameter + 0.05 {
                return Ok(None);
            }
        }
        let side = format!(
            "{}{}",
            if _axis_sign(axis, axis_name.as_deref()) >= 0 { "+" } else { "-" },
            axis_name.clone().unwrap_or_else(|| "z".to_string()).to_uppercase()
        );
        Ok(Some(json!({
            "id": format!("countersink-face-{face_index}"),
            "type": "countersink",
            "linked_hole_id": match linked { Some(hole) => or(get(hole, "id"), get(hole, "face_id")).clone(), None => Value::Null },
            "center": center,
            "axis": axis,
            "side": side,
            "diameter": match hole_diameter { Some(diameter) => fv(py_round(diameter, 3)), None => Value::Null },
            "major_diameter": fv(py_round(major, 3)),
            "depth": fv(py_round(py_max2(depth, 0.1), 3)),
            "angle": null,
            "confidence": if linked.is_some() { "exact" } else { "inferred" },
            "source": "conical_surface",
        })))
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._nearest_aligned_hole @ 5a58e8918f12
    pub fn _nearest_aligned_hole(&self, center: &Value, axis: &Value, holes: &[Value], max_distance: f64) -> Option<Value> {
        let mut best: Option<(f64, &Value)> = None;
        for hole in holes {
            if !_axis_parallel(axis, get(hole, "axis"), None) {
                continue;
            }
            let Some(distance) = _center_distance(center, get(hole, "center")) else { continue };
            let threshold = py_max2(max_distance, number_or(get(hole, "diameter"), 0.0) * 0.35);
            if distance <= threshold && best.map_or(true, |(found, _)| distance < found) {
                best = Some((distance, hole));
            }
        }
        best.map(|(_, hole)| hole.clone())
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._is_top_access @ bd49959b7b34
    pub fn _is_top_access(&self, hole: &Value) -> bool {
        let axis = if is_dict(hole) { get(hole, "axis") } else { &NONE };
        matches!(_axis_name(axis, None).as_deref(), None | Some("z"))
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._side_bores @ aed942ad40b4
    pub fn _side_bores(&self, side_holes: &[Value], bbox: &Value) -> Vec<Value> {
        let dims: Vec<f64> = ["width", "height", "depth"]
            .iter()
            .filter_map(|key| _number(get(bbox, key)))
            .filter(|value| *value != 0.0)
            .collect();
        let min_dim = if dims.is_empty() { 0.0 } else { dims[1..].iter().fold(dims[0], |a, b| py_min2(a, *b)) };
        let threshold = py_max2(8.0, min_dim * 0.35);
        let mut bores: Vec<Value> = Vec::new();
        for (index, hole) in side_holes.iter().enumerate() {
            let diameter = number_or(get(hole, "diameter"), 0.0);
            if diameter < threshold {
                continue;
            }
            let empty = json!({});
            let axis = if is_dict(get(hole, "axis")) { get(hole, "axis") } else { &empty };
            let side_axis = _axis_name(axis, None).unwrap_or_else(|| "x".to_string());
            let id = or(get(hole, "id"), get(hole, "face_id"));
            let id = if truthy(id) { py_str(id) } else { format!("side-bore-{}", index + 1) };
            let mut bore = hole.clone();
            bore["id"] = json!(id);
            bore["type"] = json!("side_bore");
            bore["side"] = json!(format!(
                "{}{}",
                if _axis_sign(axis, Some(&side_axis)) >= 0 { "+" } else { "-" },
                side_axis.to_uppercase()
            ));
            bore["confidence"] = or(get(hole, "confidence"), &json!("exact")).clone();
            bores.push(bore);
        }
        bores
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._thread_features @ c6f05db42b3b
    pub fn _thread_features(&self, threads: &Value, holes: &[Value]) -> Vec<Value> {
        if !is_list(threads) {
            return Vec::new();
        }
        let mut mapped: Vec<Value> = Vec::new();
        let mut holes_by_id: IndexMap<String, &Value> = IndexMap::new();
        for hole in holes {
            for key in [get(hole, "id"), get(hole, "face_id")] {
                if truthy(key) {
                    holes_by_id.insert(py_str(key), hole);
                }
            }
        }
        for (index, thread) in items_if_list(threads).iter().enumerate() {
            if !is_dict(thread) {
                continue;
            }
            let linked_id = get(thread, "linked_hole_id");
            let linked = if truthy(linked_id) { holes_by_id.get(&py_str(linked_id)).copied() } else { None };
            let id = or(get(thread, "id"), get(thread, "thread_id"));
            let id = if truthy(id) { py_str(id) } else { format!("thread-{}", index + 1) };
            let mut entry = thread.clone();
            entry["id"] = json!(id);
            entry["type"] = json!("thread");
            entry["linked_hole_id"] = match linked {
                Some(hole) if truthy(hole) => or(get(hole, "id"), get(hole, "face_id")).clone(),
                _ => linked_id.clone(),
            };
            entry["confidence"] = json!(if linked.is_some_and(truthy) { "exact" } else { "inferred" });
            mapped.push(entry);
        }
        mapped
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._configured_countersinks @ f86d66f179b4
    pub fn _configured_countersinks(&self, cfg: &Value, geometry: &Value, top_holes: &[Value], threads: &[Value]) -> Vec<Value> {
        let configured = get(cfg, "countersink_list");
        if is_list(configured) && truthy(configured) {
            return as_list(configured).to_vec();
        }
        // The customer's count only: a cone face is not always a countersink (#462).
        let count = py_int(number_or(get(cfg, "countersink_count"), 0.0))
            .unwrap_or_else(|error| panic!("_configured_countersinks: {error:?}"));
        if count <= 0 {
            return Vec::new();
        }
        let threaded_hole_ids: IndexSet<String> = threads
            .iter()
            .filter(|thread| truthy(get(thread, "linked_hole_id")))
            .map(|thread| py_str(get(thread, "linked_hole_id")))
            .collect();
        let mut candidates: Vec<&Value> = top_holes
            .iter()
            .filter(|hole| !threaded_hole_ids.contains(&py_str(or(get(hole, "id"), get(hole, "face_id")))))
            .collect();
        if candidates.is_empty() {
            candidates = top_holes.iter().collect();
        }
        let candidates: Vec<&Value> =
            py_sorted_by_key(candidates, |item| PyFloat(number_or(get(item, "diameter"), 0.0)), true).into_iter().take(count as usize).collect();
        let angle = number_or(get(cfg, "countersink_angle"), 90.0);
        let mut features: Vec<Value> = Vec::new();
        for (index, hole) in candidates.iter().enumerate() {
            let diameter = number_or(get(hole, "diameter"), 0.0);
            if diameter <= 0.0 {
                continue;
            }
            let major_source = or(get(cfg, "countersink_major_diameter"), get(cfg, "countersink_diameter"));
            let major = _number(major_source).filter(|value| *value != 0.0).unwrap_or_else(|| py_max2(diameter * 2.0, diameter + 4.0));
            let hole_id = or(get(hole, "id"), get(hole, "face_id"));
            let id_text = if truthy(hole_id) { py_str(hole_id) } else { (index + 1).to_string() };
            features.push(json!({
                "id": format!("inferred-countersink-{id_text}"),
                "type": "countersink",
                "linked_hole_id": hole_id.clone(),
                "center": get(hole, "center").clone(),
                "axis": get(hole, "axis").clone(),
                "side": "+Z",
                "diameter": fv(py_round(diameter, 3)),
                "major_diameter": fv(py_round(major, 3)),
                "depth": fv(py_round(py_max2((major - diameter) / 2.0, 0.2), 3)),
                "angle": fv(angle),
                "confidence": "inferred",
                "source": "configured_count",
            }));
        }
        features
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._infer_raised_profiles @ d0e11df69ee6
    pub fn _infer_raised_profiles(&self, features: &Value, bbox: &Value) -> Vec<Value> {
        let side_bores = as_list(or_empty(get(features, "side_bores")));
        let planar_regions: Vec<&Value> = items_if_list(or_empty(get(features, "planar_regions")))
            .iter()
            .filter(|region| is_dict(region) && py_eq(get(region, "side"), &json!("+Z")))
            .collect();
        if side_bores.is_empty() || planar_regions.is_empty() {
            return Vec::new();
        }

        let z_min = number_or(get(bbox, "z_min"), 0.0);
        let z_max = number_or(get(bbox, "z_max"), 0.0);
        let height = py_max2(z_max - z_min, 0.1);
        let centre_z = |region: &Value| number_or(get(or_empty(get(region, "center")), "z"), z_min);
        let area = |region: &Value| number_or(get(region, "area"), 0.0);
        let upper_candidates: Vec<&Value> = planar_regions
            .iter()
            .copied()
            .filter(|region| centre_z(region) >= z_min + height * 0.55 && area(region) > 1.0)
            .collect();
        if upper_candidates.is_empty() {
            return Vec::new();
        }
        let first_max = |items: &[&Value]| -> Option<Value> {
            let mut best: Option<&Value> = None;
            for item in items {
                if best.map_or(true, |found| area(item) > area(found)) {
                    best = Some(item);
                }
            }
            best.cloned()
        };
        let upper = first_max(&upper_candidates).unwrap_or(Value::Null);
        let base_candidates: Vec<&Value> = planar_regions
            .iter()
            .copied()
            .filter(|region| z_min + height * 0.08 < centre_z(region) && centre_z(region) < z_min + height * 0.55)
            .collect();
        let base_top = first_max(&base_candidates).filter(|region| truthy(region));
        let upper_bbox = or_empty(get(&upper, "bbox"));
        let mut base_z = base_top.as_ref().and_then(|region| _number(get(or_empty(get(region, "center")), "z")));
        if base_z.is_none() {
            let bore = &side_bores[0];
            let center_z = _number(get(or_empty(get(bore, "center")), "z"));
            let diameter = number_or(get(bore, "diameter"), 0.0);
            base_z = Some(match center_z {
                Some(center_z) => center_z - diameter / 2.0,
                None => z_min + height * 0.22,
            });
        }
        let base_z = base_z.unwrap_or(z_min);
        let first_of = |a: &Value, b: &Value| -> f64 {
            _number(a).filter(|v| *v != 0.0).or_else(|| _number(b).filter(|v| *v != 0.0)).unwrap_or(0.0)
        };
        let upper_length = first_of(get(upper_bbox, "length"), get(&upper, "length"));
        let upper_width = first_of(get(upper_bbox, "width"), get(&upper, "width"));
        let part_length = py_max2(number_or(get(bbox, "x_max"), 0.0) - number_or(get(bbox, "x_min"), 0.0), 0.0);
        let part_width = py_max2(number_or(get(bbox, "y_max"), 0.0) - number_or(get(bbox, "y_min"), 0.0), 0.0);
        // Full-envelope top face (e.g. flat disc or uniform block) is not a raised housing profile.
        if part_length > 0.0
            && part_width > 0.0
            && upper_length >= part_length - 1.0
            && upper_width >= part_width - 1.0
        {
            return Vec::new();
        }
        vec![json!({
            "id": "raised-profile-1",
            "type": "raised_profile",
            "upper_length": fv(py_round(upper_length, 3)),
            "upper_width": fv(py_round(upper_width, 3)),
            "base_height": fv(py_round(py_max2(base_z - z_min, 0.1), 3)),
            "source_region_id": get(&upper, "id").clone(),
            "side_bore_id": get(&side_bores[0], "id").clone(),
            "confidence": if base_top.is_some() { "exact" } else { "inferred" },
        })]
    }

    // py: backend/app/services/machining_feature_recognition.py::MachiningFeatureRecognizer._coverage @ 8dd34e467874
    pub fn _coverage(&self, features: &Value) -> Value {
        let mut exact: i64 = 0;
        let mut inferred: i64 = 0;
        for key in FEATURE_LEDGER_BUCKETS {
            for item in items_if_list(or_empty(get(features, key))) {
                if !is_dict(item) {
                    continue;
                }
                if py_eq(get(item, "confidence"), &json!("exact")) {
                    exact += 1;
                } else {
                    inferred += 1;
                }
            }
        }
        let ledger = get(features, "feature_ledger");
        let ledger: Vec<Value> = if is_list(ledger) { as_list(ledger).to_vec() } else { _feature_ledger(features) };
        let capability = brep_extraction_capability();
        let mut counts = JsonMap::new();
        for bucket in FEATURE_LEDGER_BUCKETS {
            let count = items_if_list(or_empty(get(features, bucket))).iter().filter(|item| is_dict(item)).count() as i64;
            counts.insert(bucket.to_string(), json!(count));
        }
        let structured = ["pockets", "slots", "profiles", "raised_profiles", "cylindrical_grooves"]
            .iter()
            .any(|key| truthy(get(features, key)));
        let linked = items_if_list(or_empty(get(features, "countersinks")))
            .iter()
            .filter(|item| is_dict(item))
            .any(|item| truthy(get(item, "linked_hole_id")));
        json!({
            "exact_feature_count": exact,
            "inferred_feature_count": inferred,
            "ledger_feature_count": ledger.iter().filter(|item| is_dict(item)).count() as i64,
            "feature_type_counts": Value::Object(counts),
            "brep_extraction": capability,
            "has_structured_profile_features": structured,
            "has_linked_countersinks": linked,
        })
    }
}
