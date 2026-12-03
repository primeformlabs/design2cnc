//! Source-bound regular hex stock for the existing 3D turning replay.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use d2cnc_classifier::bar_turning::stock_bar_evidence;
use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{gp_Pnt, gp_Vec};
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakePrism;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{JsonMap, ScError, ScResult, Value};

pub const CAPABILITY: &str = "hex_stock_v1";

fn strict_finite_f64(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    if v.is_boolean() {
        return None;
    }
    let n = v
        .as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))?;
    if n.is_finite() {
        Some(n)
    } else {
        None
    }
}

fn vec3_from_val(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((
        strict_finite_f64(arr.first())?,
        strict_finite_f64(arr.get(1))?,
        strict_finite_f64(arr.get(2))?,
    ))
}

fn pt2_from_val(v: &Value) -> Option<(f64, f64)> {
    let arr = v.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    Some((
        strict_finite_f64(arr.first())?,
        strict_finite_f64(arr.get(1))?,
    ))
}

// py: lathe_cam/hex_stock.py::stock_assumption @ 589698b9e839
pub fn stock_assumption(classification: &JsonMap<String, Value>) -> Option<JsonMap<String, Value>> {
    let bar = classification
        .get("spin_test")
        .and_then(Value::as_object)
        .and_then(|st| st.get("bar_turning_evidence"))
        .and_then(Value::as_object)?;
    let apothem = strict_finite_f64(bar.get("stock_apothem_mm"))?;
    if bar.get("stock_form_hint").and_then(Value::as_str) != Some("hex_bar")
        || bar.get("inherited_flats_exact").and_then(Value::as_bool) != Some(true)
        || apothem <= 0.0
    {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("form".to_string(), Value::String("hex_bar".to_string()));
    out.insert(
        "across_flats_mm".to_string(),
        serde_json::json!(2.0 * apothem),
    );
    out.insert("cam_coverage_verified".to_string(), Value::Bool(false));
    Some(out)
}

// py: lathe_cam/hex_stock.py::source_hex_stock @ 5b5637d020fd
pub fn source_hex_stock(geometry: &StepGeometry) -> ScResult<JsonMap<String, Value>> {
    let evidence = stock_bar_evidence(geometry, None);
    let Some(evidence) = evidence else {
        return Err(ScError::custom(
            "HexStockNotInherited",
            "Hex stock requires six regular outside flats and a coaxial bore or modeled thread."
                .to_string(),
        ));
    };
    if evidence.get("stock_form_hint").and_then(Value::as_str) != Some("hex_bar") {
        return Err(ScError::custom(
            "HexStockNotInherited",
            "Hex stock requires six regular outside flats and a coaxial bore or modeled thread."
                .to_string(),
        ));
    }
    if evidence
        .get("inherited_flats_exact")
        .and_then(Value::as_bool)
        != Some(true)
    {
        return Err(ScError::custom(
            "HexStockNotInherited",
            "Hex stock cannot inherit flats that differ from its regular section.".to_string(),
        ));
    }
    let normals: Vec<(f64, f64, f64)> = evidence
        .get("stock_section_normals")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| vec3_from_val(Some(v))).collect())
        .unwrap_or_default();
    let apothem = strict_finite_f64(evidence.get("stock_apothem_mm"))
        .ok_or_else(|| ScError::KeyError("stock_apothem_mm".to_string()))?;
    let tolerance = 1e-6_f64.max(apothem * 1e-7);
    let axis_obj = evidence
        .get("axis")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
    let origin = vec3_from_val(axis_obj.get("origin"))
        .ok_or_else(|| ScError::KeyError("origin".to_string()))?;
    let axis = vec3_from_val(axis_obj.get("direction"))
        .ok_or_else(|| ScError::KeyError("direction".to_string()))?;
    if axis.2.abs() < 1.0 - 1e-8 || sc_py::py_hypot(origin.0, origin.1) > tolerance {
        return Err(ScError::custom(
            "HexStockNotInherited",
            "Hex stock requires the canonical spindle axis.".to_string(),
        ));
    }
    let first = *normals
        .first()
        .ok_or_else(|| ScError::IndexError("stock_section_normals is empty".to_string()))?;
    let flat_face_ids = evidence
        .get("flat_face_ids")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let mut out = JsonMap::new();
    out.insert(
        "across_flats_mm".to_string(),
        serde_json::json!(2.0 * apothem),
    );
    out.insert(
        "radius_mm".to_string(),
        serde_json::json!(2.0 * apothem / 3.0_f64.sqrt()),
    );
    out.insert(
        "normal_angle_rad".to_string(),
        serde_json::json!(first.1.atan2(first.0)),
    );
    out.insert("flat_face_ids".to_string(), Value::Array(flat_face_ids));
    Ok(out)
}

// py: lathe_cam/hex_stock.py::select_across_flats @ 7e723a92a738
pub fn select_across_flats(
    spec: &JsonMap<String, Value>,
    source: &JsonMap<String, Value>,
) -> ScResult<f64> {
    let required = strict_finite_f64(source.get("across_flats_mm"))
        .ok_or_else(|| ScError::KeyError("across_flats_mm".to_string()))?;
    let raw_available: Vec<&Value> = match spec.get("fixed_across_flats_mm") {
        Some(v) if !v.is_null() => vec![v],
        _ => match spec.get("available_across_flats_mm") {
            None => Vec::new(),
            Some(Value::Array(arr)) => arr.iter().collect(),
            Some(_) => {
                return Err(ScError::ValueError(
                    "Hex stock sizes must be a list.".to_string(),
                ));
            }
        },
    };
    let mut available: Vec<f64> = Vec::with_capacity(raw_available.len());
    for v in raw_available {
        let Some(num) = strict_finite_f64(Some(v)) else {
            return Err(ScError::ValueError(
                "Hex stock sizes must be finite positive numbers.".to_string(),
            ));
        };
        if num <= 0.0 {
            return Err(ScError::ValueError(
                "Hex stock sizes must be finite positive numbers.".to_string(),
            ));
        }
        available.push(num);
    }
    let tolerance = 1e-6_f64.max(required * 1e-7);
    available.sort_by(f64::total_cmp);
    let matching = available
        .into_iter()
        .find(|&value| (value - required).abs() <= tolerance);
    let Some(matching) = matching else {
        return Err(ScError::custom(
            "HexStockNotInherited",
            "No declared hex stock matches the source flats; machining the flats requires milling."
                .to_string(),
        ));
    };
    // Keep the declared section. Never silently turn a nominal stock size into a CAD size.
    Ok(matching)
}

// py: lathe_cam/hex_stock.py::inherited_profile_ids @ f0cd1bfba5d6
pub fn inherited_profile_ids(
    features: &[JsonMap<String, Value>],
    source: Option<&JsonMap<String, Value>>,
) -> BTreeSet<String> {
    let Some(source) = source else {
        return BTreeSet::new();
    };
    let Some(radius) = strict_finite_f64(source.get("radius_mm")) else {
        return BTreeSet::new();
    };
    let Some(across_flats) = strict_finite_f64(source.get("across_flats_mm")) else {
        return BTreeSet::new();
    };
    let tolerance = 1e-6_f64.max(radius * 1e-7);
    // The section of the part can pass through a corner (the across-corners radius) or through the middle of
    // a flat (half the across-flats size): both are the bar's own surface (d2o#151, a 16 mm hex nut).
    let radii = [radius, across_flats / 2.0];
    let mut out = BTreeSet::new();
    for feature in features {
        if feature.get("side").and_then(Value::as_str) != Some("od")
            || feature.get("kind").and_then(Value::as_str) != Some("cylinder")
        {
            continue;
        }
        let Some(points_arr) = feature.get("points_zr").and_then(Value::as_array) else {
            continue;
        };
        if points_arr.is_empty() {
            continue;
        }
        let points: Vec<(f64, f64)> = points_arr.iter().filter_map(pt2_from_val).collect();
        if points.len() != points_arr.len() {
            continue;
        }
        if radii
            .iter()
            .any(|&r| points.iter().all(|p| (p.1 - r).abs() <= tolerance))
        {
            if let Some(fid) = feature.get("feature_id").and_then(Value::as_str) {
                out.insert(fid.to_string());
            }
        }
    }
    out
}

// py: lathe_cam/hex_stock.py::make_hex_stock @ 716e6ad44eda
pub fn make_hex_stock(spec: &JsonMap<String, Value>) -> ScResult<TopoDS_Shape> {
    let keys = [
        "across_flats_mm",
        "z_min_mm",
        "z_max_mm",
        "normal_angle_rad",
    ];
    let mut values = [0.0_f64; 4];
    for (idx, key) in keys.iter().enumerate() {
        let Some(v) = strict_finite_f64(spec.get(*key)) else {
            return Err(ScError::ValueError(
                "Hex stock dimensions and orientation must be finite.".to_string(),
            ));
        };
        values[idx] = v;
    }
    let [across, low, high, angle] = values;
    if across <= 0.0 || low >= high {
        return Err(ScError::ValueError(
            "Hex stock requires positive section and length.".to_string(),
        ));
    }
    let radius = across / 3.0_f64.sqrt();
    let mut wire = BRepBuilderAPI_MakePolygon::new();
    for index in 0..6 {
        let theta = angle + PI / 6.0 + (index as f64) * PI / 3.0;
        let pnt = gp_Pnt::new(radius * theta.cos(), radius * theta.sin(), low);
        wire.Add(&pnt)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    }
    wire.Close()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let w = wire
        .Wire()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let mut make_face = BRepBuilderAPI_MakeFace::from_wire(&w, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let face = make_face
        .Face()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let vec = gp_Vec::new(0.0, 0.0, high - low);
    let mut prism = BRepPrimAPI_MakePrism::new(&face, &vec, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    prism
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))
}

// py: lathe_cam/hex_stock.py::round_bar_stock @ 0abd4cc35d46
pub fn round_bar_stock(spec: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let keep = [
        "available_diameters_mm",
        "fixed_diameter_mm",
        "radial_allowance_mm",
        "face_allowance_mm",
        "parting_scrap_mm",
    ];
    let mut out = JsonMap::new();
    out.insert("form".to_string(), Value::String("round_bar".to_string()));
    for key in keep {
        if let Some(val) = spec.get(key) {
            out.insert(key.to_string(), val.clone());
        }
    }
    out
}
