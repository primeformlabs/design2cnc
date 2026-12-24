//! Feature register: every feature that can carry a tolerance (step-classifier#49).

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
use sc_occ::BRepGProp::brepgprop;
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::GeomAbs_Line;
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Face};
use sc_py::{py_round, py_sum_f64, JsonMap, PyFloat, Value};

use crate::geometry_loader::principal_frame;
use crate::manufacturing::detect_manufacturing_features;
use crate::milled_shapes::{milled_shapes, MilledShapeKind};
use crate::models::{EdgeFeature, ProcessFamily, StepGeometry};
use crate::{lathe_cam_bridge, TurnedSectionModel};

pub const FEATURE_REGISTER_VERSION: &str = "feature-register/v7";

// ISO 261 coarse threads and their ISO 2306 tap drills: (designation, pitch mm, tap drill mm).
pub const METRIC_TAP_DRILLS: [(&str, f64, f64); 15] = [
    ("M1.6", 0.35, 1.25),
    ("M2", 0.4, 1.6),
    ("M2.5", 0.45, 2.05),
    ("M3", 0.5, 2.5),
    ("M4", 0.7, 3.3),
    ("M5", 0.8, 4.2),
    ("M6", 1.0, 5.0),
    ("M8", 1.25, 6.8),
    ("M10", 1.5, 8.5),
    ("M12", 1.75, 10.2),
    ("M14", 2.0, 12.0),
    ("M16", 2.0, 14.0),
    ("M20", 2.5, 17.5),
    ("M24", 3.0, 21.0),
    ("M30", 3.5, 26.5),
];

// A hole within this distance of a tap drill size can be a tapped hole. It is a candidate:
// the model has no thread, so the customer says if the hole is tapped.
pub const TAP_DRILL_TOLERANCE_MM: f64 = 0.1;
// Included angles of countersinks and hole-edge chamfers (90 deg is usual; 60, 82, 100 and
// 120 deg also exist).
pub const COUNTERSINK_ANGLE_RANGE_DEG: (f64, f64) = (55.0, 135.0);
// Radius and axis match of a cone and its hole (CAD models give the exact values).
pub const _COAXIAL_TOLERANCE_MM: f64 = 0.01;
pub const _MOMENT_SEPARATION: f64 = 1e-6;
// A normalized face third moment below this leaves the axis sign undefined.
pub const _SKEW_THRESHOLD: f64 = 1e-7;
// Planar faces are on one plane when their outward normals agree (1 - cos of the angle) and
// their plane offsets agree (mm). CAD models give exact values for coplanar faces.
pub const PLANE_NORMAL_TOLERANCE: f64 = 1e-6;
pub const PLANE_OFFSET_TOLERANCE_MM: f64 = 1e-3;
// Sample points on a curved boundary edge of a planar face (for the outline rectangle).
pub const _PLANE_EDGE_SAMPLES: usize = 32;

fn surface_kind(surface_type: &str) -> &'static str {
    match surface_type {
        "plane" => "planar_face",
        "cylinder" => "cylindrical_face",
        "cone" => "conical_face",
        "sphere" => "spherical_face",
        "torus" => "toroidal_face",
        "bspline" | "other" => "freeform_face",
        _ => "freeform_face",
    }
}

fn turned_profile_kind(kind: Option<&str>) -> &'static str {
    match kind {
        Some("cylinder") => "turned_diameter",
        Some("shoulder") => "turned_shoulder",
        Some("chamfer") => "chamfer",
        Some("taper") => "taper",
        Some("fillet") => "fillet",
        _ => "turned_profile",
    }
}

fn dist3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    // Python math.dist (CPython vector_norm), not sqrt(dx*dx + dy*dy + dz*dz).
    sc_py::py_dist(&[a.0, a.1, a.2], &[b.0, b.1, b.2])
}

fn vec3_from_val(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let a = v?.as_array()?;
    if a.len() != 3 {
        return None;
    }
    Some((a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?))
}

fn opt_f64_to_val(v: Option<f64>) -> Value {
    v.map(Value::from).unwrap_or(Value::Null)
}

fn i64_slice_to_val(slice: &[i64]) -> Value {
    Value::Array(slice.iter().map(|&v| Value::from(v)).collect())
}

// py: classifier/feature_register.py::register_version_number @ 75f6113732c9
pub fn register_version_number(version: Option<&str>) -> i64 {
    let text = version.unwrap_or("");
    let prefix = "feature-register/v";
    if let Some(rest) = text.strip_prefix(prefix) {
        if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
            return rest.parse::<i64>().unwrap_or(0);
        }
    }
    0
}

// py: classifier/feature_register.py::build_feature_register @ 7e8d204a79c7
pub fn build_feature_register(
    geometry: &StepGeometry,
    family: Option<ProcessFamily>,
    spin_test: Option<&JsonMap<String, Value>>,
    unfold_test: Option<&JsonMap<String, Value>>,
    sheet_metal_analysis: Option<&JsonMap<String, Value>>,
    manufacturing_features: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let frame = _part_frame(geometry);
    let context = _Context::__init__(geometry, frame);
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut features: Vec<JsonMap<String, Value>> = Vec::new();

    fn run_section<F>(
        features: &mut Vec<JsonMap<String, Value>>,
        issues: &mut Vec<JsonMap<String, Value>>,
        name: &str,
        builder: F,
    ) where
        F: FnOnce() -> Result<Vec<JsonMap<String, Value>>, String>,
    {
        match builder() {
            Ok(rows) => features.extend(rows),
            Err(detail) => {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String(format!("{name}_unavailable")),
                );
                issue.insert("detail".to_string(), Value::String(detail));
                issues.push(issue);
            }
        }
    }

    run_section(&mut features, &mut issues, "faces", || {
        Ok(_face_features(&context))
    });
    run_section(&mut features, &mut issues, "edges", || {
        Ok(_edge_features(&context))
    });

    let owned_mfg: JsonMap<String, Value>;
    let mfg: &JsonMap<String, Value> = match manufacturing_features {
        Some(m) => m,
        None => {
            let exclude_convex = matches!(
                family,
                Some(ProcessFamily::TURNING) | Some(ProcessFamily::TURN_MILL)
            );
            owned_mfg = detect_manufacturing_features(geometry, exclude_convex);
            &owned_mfg
        }
    };

    let holes: Vec<JsonMap<String, Value>> = mfg
        .get("holes")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let pockets: Vec<JsonMap<String, Value>> = mfg
        .get("pockets")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let cutouts: Vec<JsonMap<String, Value>> = mfg
        .get("through_cutouts")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    run_section(&mut features, &mut issues, "holes", || {
        Ok(_hole_features(&context, &holes))
    });
    run_section(&mut features, &mut issues, "pockets", || {
        Ok(_pocket_features(&context, &pockets))
    });
    run_section(&mut features, &mut issues, "cutouts", || {
        Ok(_cutout_features(&context, &cutouts))
    });

    let empty_map = JsonMap::new();
    let spin = spin_test.unwrap_or(&empty_map);
    let threads: Vec<JsonMap<String, Value>> = spin
        .get("threaded_turning_evidence")
        .and_then(Value::as_object)
        .and_then(|t| t.get("threads"))
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let helical_operation = spin
        .get("shaft_routing_evidence")
        .and_then(Value::as_object)
        .and_then(|e| e.get("secondary_operations"))
        .and_then(Value::as_array)
        .map(|ops| {
            ops.iter().any(|o| {
                o.get("kind").and_then(Value::as_str) == Some("helical_secondary_operation")
            })
        })
        .unwrap_or(false);
    run_section(&mut features, &mut issues, "threads", || {
        Ok(_thread_features(&context, &threads, helical_operation))
    });
    run_section(&mut features, &mut issues, "shaft_operations", || {
        Ok(_shaft_features(&context, spin))
    });
    let patterns: Vec<JsonMap<String, Value>> = spin
        .get("manufacturing_features")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    run_section(&mut features, &mut issues, "patterns", || {
        Ok(_pattern_features(&context, &patterns))
    });

    let mut turning_frame: Option<JsonMap<String, Value>> = None;
    if matches!(
        family,
        Some(ProcessFamily::TURNING) | Some(ProcessFamily::TURN_MILL)
    ) && geometry.shape.is_some()
    {
        let (rows, tf, turned_issues) = _turned_features(&context, spin_test);
        turning_frame = tf;
        issues.extend(turned_issues);
        features.extend(rows);
    }

    // A cone that a turned feature owns (a bore chamfer or a taper) is lathe work, not a countersink.
    let mut turned_face_ids: BTreeSet<i64> = BTreeSet::new();
    for feature in &features {
        if feature
            .get("id")
            .and_then(Value::as_str)
            .map(|id| id.starts_with("turned:"))
            .unwrap_or(false)
        {
            if let Some(arr) = feature.get("face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(id) = v.as_i64() {
                        turned_face_ids.insert(id);
                    }
                }
            }
        }
    }
    run_section(&mut features, &mut issues, "countersinks", || {
        Ok(_countersink_features(&context, &holes, &turned_face_ids))
    });

    if family == Some(ProcessFamily::SHEET_METAL) {
        if let Some(analysis) = sheet_metal_analysis {
            if !analysis.is_empty() {
                let unfold = unfold_test.unwrap_or(&empty_map);
                run_section(&mut features, &mut issues, "sheet_metal", || {
                    Ok(_sheet_features(&context, analysis, unfold))
                });
            }
        }
    }

    if family == Some(ProcessFamily::MILLING) {
        run_section(&mut features, &mut issues, "milled_shapes", || {
            Ok(_milled_shape_features(&context, &pockets))
        });
    }

    // Last, so that the rows above keep their register order (primeformlabs/d2o#803).
    run_section(&mut features, &mut issues, "planes", || {
        Ok(_plane_features(&context, turning_frame.as_ref()))
    });

    let mut counts: BTreeMap<String, i64> = BTreeMap::new();
    for feature in &features {
        if let Some(kind) = feature.get("kind").and_then(Value::as_str) {
            *counts.entry(kind.to_string()).or_insert(0) += 1;
        }
    }
    let mut counts_map = JsonMap::new();
    for (k, v) in counts {
        counts_map.insert(k, Value::from(v));
    }

    let mut backend = JsonMap::new();
    backend.insert(
        "name".to_string(),
        geometry
            .backend_name
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    backend.insert(
        "version".to_string(),
        geometry
            .backend_version
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );

    let mut units = JsonMap::new();
    units.insert("length".to_string(), Value::String("mm".to_string()));
    units.insert("angle".to_string(), Value::String("deg".to_string()));

    let mut out = JsonMap::new();
    out.insert(
        "version".to_string(),
        Value::String(FEATURE_REGISTER_VERSION.to_string()),
    );
    out.insert(
        "source_sha256".to_string(),
        geometry
            .source_sha256
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    out.insert("backend".to_string(), Value::Object(backend));
    out.insert("units".to_string(), Value::Object(units));
    out.insert(
        "part_frame".to_string(),
        Value::Object(context.frame.to_dict()),
    );
    out.insert(
        "turning_frame".to_string(),
        turning_frame.map(Value::Object).unwrap_or(Value::Null),
    );
    out.insert(
        "feature_count".to_string(),
        Value::from(features.len() as i64),
    );
    out.insert("counts".to_string(), Value::Object(counts_map));
    out.insert(
        "features".to_string(),
        Value::Array(features.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out
}

// ---------------------------------------------------------------------------
// Part frame and signatures

#[derive(Debug, Clone)]
pub struct _PartFrame {
    pub origin: Option<(f64, f64, f64)>,
    pub axes: Option<Vec<(f64, f64, f64)>>,
    pub status: String,
    pub moments: Option<Vec<f64>>,
}

impl _PartFrame {
    // py: classifier/feature_register.py::_PartFrame.__init__ @ 59952228347b
    pub fn __init__(
        origin: Option<(f64, f64, f64)>,
        axes: Option<Vec<(f64, f64, f64)>>,
        status: &str,
        moments: Option<Vec<f64>>,
    ) -> Self {
        Self {
            origin,
            axes,
            status: status.to_string(),
            moments,
        }
    }

    // py: classifier/feature_register.py::_PartFrame.unique @ 5171c3c37993
    pub fn unique(&self) -> bool {
        self.status == "unique"
    }

    // py: classifier/feature_register.py::_PartFrame.placed @ 24a8231ba25c
    pub fn placed(&self) -> bool {
        matches!(self.status.as_str(), "unique" | "axisymmetric")
    }

    // py: classifier/feature_register.py::_PartFrame.point @ b96fc87ef4db
    pub fn point(&self, value: (f64, f64, f64)) -> Value {
        let origin = self.origin.unwrap_or((0.0, 0.0, 0.0));
        let axes = self.axes.as_deref().unwrap_or(&[]);
        let delta = _sub(value, origin);
        if self.unique() {
            let coords = (
                _dot(delta, axes[0]),
                _dot(delta, axes[1]),
                _dot(delta, axes[2]),
            );
            return Value::Array(_rp(coords));
        }
        let axial = _dot(delta, axes[0]);
        let radial = (_dot(delta, delta) - axial * axial).max(0.0).sqrt();
        let mut out = JsonMap::new();
        out.insert("axial".to_string(), opt_f64_to_val(_round(Some(axial), 6)));
        out.insert(
            "radial".to_string(),
            opt_f64_to_val(_round(Some(radial), 6)),
        );
        Value::Object(out)
    }

    // py: classifier/feature_register.py::_PartFrame.direction @ 2718edc83bbc
    pub fn direction(&self, value: (f64, f64, f64), canonical: bool) -> Value {
        let axes = self.axes.as_deref().unwrap_or(&[]);
        if self.unique() {
            let vector = (
                _dot(value, axes[0]),
                _dot(value, axes[1]),
                _dot(value, axes[2]),
            );
            let out_vec = if canonical {
                _canonical(vector)
            } else {
                vector
            };
            return Value::Array(_rd(out_vec));
        }
        let axial = _dot(value, axes[0]);
        let val = if canonical { axial.abs() } else { axial };
        let mut out = JsonMap::new();
        out.insert("axial".to_string(), opt_f64_to_val(_round(Some(val), 9)));
        Value::Object(out)
    }

    // py: classifier/feature_register.py::_PartFrame.to_dict @ 4e21b9f32fa3
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String(self.status.clone()));
        out.insert(
            "origin".to_string(),
            self.origin
                .map(|o| Value::Array(_rp(o)))
                .unwrap_or(Value::Null),
        );
        out.insert(
            "axes".to_string(),
            if self.placed() {
                Value::Array(
                    self.axes
                        .as_deref()
                        .unwrap_or(&[])
                        .iter()
                        .map(|&axis| Value::Array(_rd(axis)))
                        .collect(),
                )
            } else {
                Value::Null
            },
        );
        out.insert(
            "principal_moments".to_string(),
            match self.moments.as_ref() {
                Some(ms) if !ms.is_empty() => Value::Array(
                    ms.iter()
                        .map(|&v| opt_f64_to_val(_round(Some(v), 6)))
                        .collect(),
                ),
                _ => Value::Null,
            },
        );
        out.insert(
            "method".to_string(),
            Value::String(
                "volume_centre_of_mass_principal_axes_face_third_moment_signs".to_string(),
            ),
        );
        out
    }
}

// py: classifier/feature_register.py::_part_frame @ 5fb5340a6de4
pub fn _part_frame(geometry: &StepGeometry) -> _PartFrame {
    let Some(origin) = geometry.center_of_mass else {
        return _PartFrame::__init__(None, None, "unavailable", None);
    };
    let (mut moments, mut axes) = (geometry.principal_moments, geometry.principal_axes.clone());
    if moments.is_none() || axes.as_ref().map(|a| a.is_empty()).unwrap_or(true) {
        let (m, a) = _principal_from_shape(geometry);
        moments = m;
        axes = a;
    }
    let (Some(moments_tuple), Some(axes_vec)) = (moments, axes) else {
        return _PartFrame::__init__(Some(origin), None, "unavailable", None);
    };
    if axes_vec.len() < 3 {
        return _PartFrame::__init__(Some(origin), None, "unavailable", None);
    }
    let moments_arr = [moments_tuple.0, moments_tuple.1, moments_tuple.2];
    let mut order = [0usize, 1, 2];
    order.sort_by(|&a, &b| moments_arr[a].total_cmp(&moments_arr[b]));
    let values: Vec<f64> = order.iter().map(|&idx| moments_arr[idx]).collect();
    let mut vectors: Vec<(f64, f64, f64)> = order.iter().map(|&idx| _unit(axes_vec[idx])).collect();
    let raw_scale = values.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
    let scale = if raw_scale == 0.0 { 1.0 } else { raw_scale };
    let faces = &geometry.face_features;
    let diagonal = _diagonal(geometry).filter(|&d| d != 0.0).unwrap_or(1.0);
    let raw_total = py_sum_f64(faces.iter().map(|f| f.area), 0.0);
    let total = if raw_total == 0.0 { 1.0 } else { raw_total };

    let skew = |axis: (f64, f64, f64)| -> f64 {
        let num = py_sum_f64(
            faces.iter().map(|face| {
                let d = _dot(_sub(face.center, origin), axis);
                face.area * d * d * d
            }),
            0.0,
        );
        num / (total * diagonal.powi(3))
    };

    let low_pair = values[1] - values[0] <= _MOMENT_SEPARATION * scale;
    let high_pair = values[2] - values[1] <= _MOMENT_SEPARATION * scale;
    if low_pair || high_pair {
        if low_pair && high_pair {
            return _PartFrame::__init__(Some(origin), None, "degenerate", Some(values));
        }
        // Two equal moments: the third axis is a symmetry axis (a turned part).
        let axis = if low_pair { vectors[2] } else { vectors[0] };
        let value = skew(axis);
        if value.abs() <= _SKEW_THRESHOLD {
            return _PartFrame::__init__(Some(origin), None, "degenerate", Some(values));
        }
        let signed_axis = if value > 0.0 {
            axis
        } else {
            _scale(axis, -1.0)
        };
        return _PartFrame::__init__(
            Some(origin),
            Some(vec![signed_axis]),
            "axisymmetric",
            Some(values),
        );
    }
    let skews: Vec<f64> = vectors.iter().map(|&axis| skew(axis)).collect();
    let known: Vec<bool> = skews.iter().map(|&v| v.abs() > _SKEW_THRESHOLD).collect();
    vectors = vectors
        .into_iter()
        .enumerate()
        .map(|(index, axis)| {
            if known[index] && skews[index] < 0.0 {
                _scale(axis, -1.0)
            } else {
                axis
            }
        })
        .collect();
    let unknown_count = known.iter().filter(|&&k| !k).count();
    if unknown_count == 1 {
        // Rotations keep handedness: the two signed axes fix the third.
        let missing = known.iter().position(|&k| !k).unwrap();
        let first = vectors[(missing + 1) % 3];
        let second = vectors[(missing + 2) % 3];
        vectors[missing] = _cross(first, second);
    } else if unknown_count > 1 {
        return _PartFrame::__init__(Some(origin), None, "sign_ambiguous", Some(values));
    }
    _PartFrame::__init__(Some(origin), Some(vectors), "unique", Some(values))
}

// py: classifier/feature_register.py::_principal_from_shape @ ac9709833fa2
pub fn _principal_from_shape(
    geometry: &StepGeometry,
) -> (Option<(f64, f64, f64)>, Option<Vec<(f64, f64, f64)>>) {
    let Some(shape) = geometry.shape_ref() else {
        return (None, None);
    };
    let mut props = GProp_GProps::new();
    if brepgprop::VolumeProperties(shape, &mut props).is_err() {
        return (None, None);
    }
    principal_frame(&props)
}

// py: classifier/feature_register.py::_signature @ 255cd40ac478
pub fn _signature(
    context: &_Context<'_>,
    kind: &str,
    centroid: Option<(f64, f64, f64)>,
    axis_direction: Option<(f64, f64, f64)>,
    axis_point: Option<(f64, f64, f64)>,
    normal: Option<(f64, f64, f64)>,
    sizes: JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let frame = &context.frame;
    let mut signature = JsonMap::new();
    signature.insert("type".to_string(), Value::String(kind.to_string()));
    for (key, value) in sizes {
        if value.is_null() {
            continue;
        }
        if let Some(f) = value.as_f64() {
            // Preserve integer values (e.g. face_count, count) vs float values.
            if value.is_f64() {
                signature.insert(key, opt_f64_to_val(_round(Some(f), 6)));
            } else {
                signature.insert(key, value);
            }
        } else {
            signature.insert(key, value);
        }
    }
    let mut placed = JsonMap::new();
    if let Some(c) = centroid {
        signature.insert("centroid".to_string(), Value::Array(_rp(c)));
        if let Some(origin) = frame.origin {
            signature.insert(
                "com_distance".to_string(),
                opt_f64_to_val(_round(Some(dist3(c, origin)), 6)),
            );
        }
        if frame.placed() {
            placed.insert("centroid".to_string(), frame.point(c));
        }
    }
    if let Some(ad) = axis_direction {
        let direction = _unit(ad);
        signature.insert(
            "axis_direction".to_string(),
            Value::Array(_rd(_canonical(direction))),
        );
        if frame.placed() {
            placed.insert(
                "axis_direction".to_string(),
                frame.direction(direction, true),
            );
        }
    }
    if let Some(ap) = axis_point {
        signature.insert("axis_point".to_string(), Value::Array(_rp(ap)));
        if let (Some(ad), Some(origin)) = (axis_direction, frame.origin) {
            if let Some(foot) = _project_on_line(Some(origin), Some(ap), Some(_unit(ad))) {
                signature.insert(
                    "axis_com_distance".to_string(),
                    opt_f64_to_val(_round(Some(dist3(foot, origin)), 6)),
                );
            }
        }
        if frame.placed() {
            placed.insert("axis_point".to_string(), frame.point(ap));
        }
    }
    if let Some(n) = normal {
        let un = _unit(n);
        signature.insert("normal".to_string(), Value::Array(_rd(un)));
        if frame.placed() {
            placed.insert("normal".to_string(), frame.direction(un, false));
        }
    }
    if !placed.is_empty() {
        signature.insert("part_frame".to_string(), Value::Object(placed));
    }
    signature
}

pub struct _Context<'a> {
    pub geometry: &'a StepGeometry,
    pub frame: _PartFrame,
    _face_shapes: RefCell<Option<Vec<TopoDS_Face>>>,
}

impl<'a> _Context<'a> {
    // py: classifier/feature_register.py::_Context.__init__ @ 29d7984dda30
    pub fn __init__(geometry: &'a StepGeometry, frame: _PartFrame) -> Self {
        Self {
            geometry,
            frame,
            _face_shapes: RefCell::new(None),
        }
    }

    // py: classifier/feature_register.py::_Context.face_edges @ 532f3d8b9491
    pub fn face_edges(&self, face_ids: &[i64]) -> Vec<i64> {
        let mut edges: BTreeSet<i64> = BTreeSet::new();
        for face_id in face_ids {
            if let Some(eids) = self.geometry.face_edges.get(face_id) {
                for &edge in eids {
                    edges.insert(edge);
                }
            }
        }
        edges.into_iter().collect()
    }

    // py: classifier/feature_register.py::_Context.face_shapes @ 57746547b45f
    pub fn face_shapes(&self) -> std::cell::Ref<'_, Vec<TopoDS_Face>> {
        if self._face_shapes.borrow().is_none() {
            let mut shapes: Vec<TopoDS_Face> = Vec::new();
            if let Some(shape) = self.geometry.shape_ref() {
                if let Ok(mut explorer) = TopExp_Explorer::new(shape, TopAbs_FACE) {
                    while explorer.More() {
                        if let Ok(cur) = explorer.Current() {
                            if let Ok(face) = topods::Face(&cur) {
                                shapes.push(face);
                            }
                        }
                        explorer.Next();
                    }
                }
            }
            *self._face_shapes.borrow_mut() = Some(shapes);
        }
        std::cell::Ref::map(self._face_shapes.borrow(), |opt| opt.as_ref().unwrap())
    }

    // py: classifier/feature_register.py::_Context.axial_extent @ 60f999d05355
    pub fn axial_extent(
        &self,
        face_ids: &[i64],
        origin: (f64, f64, f64),
        direction: (f64, f64, f64),
    ) -> Option<(f64, f64)> {
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        let mut found = false;
        for edge in self.face_edges(face_ids) {
            if let Some(ef) = self.geometry.edge_features.get(edge as usize) {
                for vertex in &ef.vertex_ids {
                    if let Some(&pt) = self.geometry.vertex_points.get(vertex) {
                        let v = _dot(_sub(pt, origin), direction);
                        min_v = min_v.min(v);
                        max_v = max_v.max(v);
                        found = true;
                    }
                }
            }
        }
        if found {
            Some((min_v, max_v))
        } else {
            None
        }
    }

    // py: classifier/feature_register.py::_Context.area_centroid @ ac9b9f5b0a8f
    pub fn area_centroid(&self, face_ids: &[i64]) -> Option<(f64, f64, f64)> {
        let faces: Vec<_> = face_ids
            .iter()
            .filter_map(|&fid| self.geometry.face_features.get(fid as usize))
            .collect();
        if faces.is_empty() {
            return None;
        }
        let total = py_sum_f64(faces.iter().map(|f| f.area), 0.0);
        if total <= 0.0 {
            return Some(faces[0].center);
        }
        let cx = py_sum_f64(faces.iter().map(|f| f.area * f.center.0), 0.0) / total;
        let cy = py_sum_f64(faces.iter().map(|f| f.area * f.center.1), 0.0) / total;
        let cz = py_sum_f64(faces.iter().map(|f| f.area * f.center.2), 0.0) / total;
        Some((cx, cy, cz))
    }
}

// ---------------------------------------------------------------------------
// B-rep faces and edges

// py: classifier/feature_register.py::_face_features @ a843a3a3a7e3
pub fn _face_features(context: &_Context<'_>) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let extra = _surface_extras(context);
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for face in &geometry.face_features {
        let kind = surface_kind(&face.surface_type);
        let mut nominal = JsonMap::new();
        nominal.insert(
            "area_mm2".to_string(),
            opt_f64_to_val(_round(Some(face.area), 6)),
        );
        let mut sizes = JsonMap::new();
        sizes.insert("area".to_string(), Value::from(face.area));
        // A sphere's own axis is arbitrary; only its centre is a property of the face.
        let axis = if matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            face.axis_direction
        } else {
            None
        };
        let axis_point = if let (Some(ax), Some(orig)) = (axis, face.axis_origin) {
            _project_on_line(Some(face.center), Some(orig), Some(_unit(ax)))
        } else if face.surface_type == "sphere" {
            face.axis_origin
        } else {
            None
        };
        let normal = if face.surface_type == "plane" {
            face.oriented_normal.or(face.normal)
        } else {
            None
        };
        if matches!(face.surface_type.as_str(), "cylinder" | "cone") {
            if let (Some(radius), Some(ax), Some(orig)) =
                (face.radius.filter(|&r| r != 0.0), axis, face.axis_origin)
            {
                let extent = context.axial_extent(&[face.index], orig, _unit(ax));
                let length = extent.map(|(lo, hi)| hi - lo);
                nominal.insert("length_mm".to_string(), opt_f64_to_val(_round(length, 6)));
                nominal.insert(
                    "angular_span_deg".to_string(),
                    opt_f64_to_val(_round(
                        Some(face.angular_span.unwrap_or(0.0).to_degrees()),
                        6,
                    )),
                );
                if let Some(len) = length {
                    sizes.insert("length".to_string(), Value::from(len));
                }
                if face.surface_type == "cylinder" {
                    nominal.insert(
                        "diameter_mm".to_string(),
                        opt_f64_to_val(_round(Some(2.0 * radius), 6)),
                    );
                    sizes.insert("radius".to_string(), Value::from(radius));
                } else {
                    nominal.insert(
                        "reference_diameter_mm".to_string(),
                        opt_f64_to_val(_round(Some(2.0 * radius), 6)),
                    );
                    let semi = extra
                        .get(&face.index)
                        .and_then(|m| m.get("semi_angle_deg"))
                        .copied();
                    nominal.insert("semi_angle_deg".to_string(), opt_f64_to_val(semi));
                    if let Some(s) = semi {
                        sizes.insert("semi_angle_deg".to_string(), Value::from(s));
                    }
                }
            }
        } else if face.surface_type == "sphere" {
            let radius = extra
                .get(&face.index)
                .and_then(|m| m.get("radius"))
                .copied();
            nominal.insert(
                "diameter_mm".to_string(),
                match radius.filter(|&r| r != 0.0) {
                    Some(r) => opt_f64_to_val(_round(Some(2.0 * r), 6)),
                    None => Value::Null,
                },
            );
            if let Some(r) = radius {
                sizes.insert("radius".to_string(), Value::from(r));
            }
        } else if face.surface_type == "torus" {
            // The loader stores the minor radius in radius and the major radius in angular_span.
            nominal.insert(
                "minor_radius_mm".to_string(),
                match face.radius.filter(|&r| r != 0.0) {
                    Some(r) => opt_f64_to_val(_round(Some(r), 6)),
                    None => Value::Null,
                },
            );
            nominal.insert(
                "major_radius_mm".to_string(),
                match face.angular_span.filter(|&r| r != 0.0) {
                    Some(r) => opt_f64_to_val(_round(Some(r), 6)),
                    None => Value::Null,
                },
            );
            if let Some(r) = face.radius {
                sizes.insert("radius".to_string(), Value::from(r));
            }
            if let Some(mr) = face.angular_span {
                sizes.insert("major_radius".to_string(), Value::from(mr));
            }
        }
        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            Value::String(format!("face:{}", face.index)),
        );
        row.insert("kind".to_string(), Value::String(kind.to_string()));
        row.insert(
            "face_ids".to_string(),
            Value::Array(vec![Value::from(face.index)]),
        );
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&[face.index])),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                &face.surface_type,
                Some(face.center),
                axis,
                axis_point,
                normal,
                sizes,
            )),
        );
        row.insert("source".to_string(), Value::String("brep_face".to_string()));
        rows.push(row);
    }
    rows
}

// py: classifier/feature_register.py::_surface_extras @ 9515a8b52d9d
pub fn _surface_extras(context: &_Context<'_>) -> BTreeMap<i64, BTreeMap<String, f64>> {
    let geometry = context.geometry;
    let wanted: BTreeSet<i64> = geometry
        .face_features
        .iter()
        .filter(|face| matches!(face.surface_type.as_str(), "cone" | "sphere"))
        .map(|face| face.index)
        .collect();
    if wanted.is_empty() || geometry.shape.is_none() {
        return BTreeMap::new();
    }
    let mut extras: BTreeMap<i64, BTreeMap<String, f64>> = BTreeMap::new();
    let shapes = context.face_shapes();
    for index in wanted {
        if (index as usize) >= shapes.len() {
            continue;
        }
        let Ok(surface) = BRepAdaptor_Surface::new(&shapes[index as usize]) else {
            continue;
        };
        let mut m = BTreeMap::new();
        if geometry.face_features[index as usize].surface_type == "cone" {
            if let Ok(cone) = surface.Cone() {
                let semi = cone.SemiAngle().to_degrees().abs();
                if let Some(r) = _round(Some(semi), 6) {
                    m.insert("semi_angle_deg".to_string(), r);
                }
            }
        } else if let Ok(sphere) = surface.Sphere() {
            m.insert("radius".to_string(), sphere.Radius());
        }
        extras.insert(index, m);
    }
    extras
}

// py: classifier/feature_register.py::_edge_features @ 3bf2e4480126
pub fn _edge_features(context: &_Context<'_>) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for edge in &geometry.edge_features {
        let mut nominal = JsonMap::new();
        nominal.insert(
            "length_mm".to_string(),
            opt_f64_to_val(_round(Some(edge.length), 6)),
        );
        let mut sizes = JsonMap::new();
        sizes.insert("length".to_string(), Value::from(edge.length));
        let mut axis: Option<(f64, f64, f64)> = None;
        let mut axis_point: Option<(f64, f64, f64)> = None;
        if edge.curve_type == "circle" {
            if let Some(radius) = edge.radius.filter(|&r| r != 0.0) {
                nominal.insert(
                    "diameter_mm".to_string(),
                    opt_f64_to_val(_round(Some(2.0 * radius), 6)),
                );
                sizes.insert("radius".to_string(), Value::from(radius));
                if let (Some(cx), Some(cy)) = (edge.curve_x_direction, edge.curve_y_direction) {
                    axis = Some(_cross(cx, cy));
                    axis_point = edge.curve_origin;
                }
            }
        } else if edge.curve_type == "ellipse" {
            if let Some(radius) = edge.radius.filter(|&r| r != 0.0) {
                sizes.insert("radius".to_string(), Value::from(radius));
                if let Some(mr) = edge.minor_radius {
                    sizes.insert("minor_radius".to_string(), Value::from(mr));
                }
            }
        } else if edge.curve_type == "line" && edge.vertex_ids.len() == 2 {
            let start = geometry.vertex_points.get(&edge.vertex_ids[0]).copied();
            let end = geometry.vertex_points.get(&edge.vertex_ids[1]).copied();
            if let (Some(s), Some(e)) = (start, end) {
                if dist3(s, e) > 1e-12 {
                    axis = Some(_sub(e, s));
                    axis_point = Some(edge.center);
                }
            }
        }
        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            Value::String(format!("edge:{}", edge.index)),
        );
        row.insert("kind".to_string(), Value::String("edge".to_string()));
        row.insert("face_ids".to_string(), i64_slice_to_val(&edge.face_ids));
        row.insert(
            "edge_ids".to_string(),
            Value::Array(vec![Value::from(edge.index)]),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                &edge.curve_type,
                Some(edge.center),
                axis,
                axis_point,
                None,
                sizes,
            )),
        );
        row.insert("source".to_string(), Value::String("brep_edge".to_string()));
        rows.push(row);
    }
    rows
}

// ---------------------------------------------------------------------------
// Holes, pockets, cutouts, threads, patterns

// py: classifier/feature_register.py::_hole_features @ 8475774690aa
pub fn _hole_features(
    context: &_Context<'_>,
    holes: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for hole in holes {
        let mut face_ids: Vec<i64> = hole
            .get("cylindrical_face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        if face_ids.is_empty() {
            if let Some(cid) = hole.get("cylindrical_face_id").and_then(Value::as_i64) {
                face_ids.push(cid);
            }
        }
        let Some(axis_dir_raw) = vec3_from_val(hole.get("axis_direction")) else {
            continue;
        };
        let Some(axis_origin) = vec3_from_val(hole.get("axis_origin")) else {
            continue;
        };
        let direction = _unit(axis_dir_raw);
        let extent = context.axial_extent(&face_ids, axis_origin, direction);
        let depth = extent.map(|(lo, hi)| hi - lo);
        let centroid = context.area_centroid(&face_ids);
        let axis_point = if let Some((lo, hi)) = extent {
            Some(_add(axis_origin, _scale(direction, (lo + hi) / 2.0)))
        } else {
            _project_on_line(centroid, Some(axis_origin), Some(direction))
        };
        let through = hole.get("kind").and_then(Value::as_str) == Some("through_hole");
        let radius = hole.get("radius").and_then(Value::as_f64).unwrap_or(0.0);

        let mut nominal = JsonMap::new();
        nominal.insert(
            "diameter_mm".to_string(),
            opt_f64_to_val(_round(Some(2.0 * radius), 6)),
        );
        nominal.insert("depth_mm".to_string(), opt_f64_to_val(_round(depth, 6)));

        let mut sizes = JsonMap::new();
        sizes.insert("radius".to_string(), Value::from(radius));
        if let Some(d) = depth {
            sizes.insert("depth".to_string(), Value::from(d));
        }

        let related: Vec<Value> = hole
            .get("adjacent_face_ids")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();

        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            hole.get("id").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "kind".to_string(),
            Value::String(
                if through {
                    "hole_through"
                } else {
                    "hole_blind"
                }
                .to_string(),
            ),
        );
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                "hole",
                centroid,
                Some(direction),
                axis_point,
                None,
                sizes,
            )),
        );
        row.insert("related_face_ids".to_string(), Value::Array(related));
        row.insert(
            "tap_drill_match".to_string(),
            tap_drill_match(2.0 * radius)
                .map(Value::Object)
                .unwrap_or(Value::Null),
        );
        row.insert(
            "source".to_string(),
            Value::String("classifier.manufacturing.holes".to_string()),
        );
        rows.push(row);
    }
    rows
}

// py: classifier/feature_register.py::tap_drill_match @ 93e9d20523ed
pub fn tap_drill_match(diameter_mm: f64) -> Option<JsonMap<String, Value>> {
    let best = METRIC_TAP_DRILLS.iter().min_by(|a, b| {
        (a.2 - diameter_mm)
            .abs()
            .total_cmp(&(b.2 - diameter_mm).abs())
    })?;
    if (best.2 - diameter_mm).abs() > TAP_DRILL_TOLERANCE_MM {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("designation".to_string(), Value::String(best.0.to_string()));
    out.insert("pitch_mm".to_string(), Value::from(best.1));
    out.insert("tap_drill_mm".to_string(), Value::from(best.2));
    Some(out)
}

// py: classifier/feature_register.py::_countersink_features @ f70b1cbab712
pub fn _countersink_features(
    context: &_Context<'_>,
    holes: &[JsonMap<String, Value>],
    excluded_face_ids: &BTreeSet<i64>,
) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen: BTreeSet<i64> = BTreeSet::new();
    let (low, high) = COUNTERSINK_ANGLE_RANGE_DEG;

    for hole in holes {
        let Some(dir_raw) = vec3_from_val(hole.get("axis_direction")) else {
            continue;
        };
        let Some(origin) = vec3_from_val(hole.get("axis_origin")) else {
            continue;
        };
        let direction = _unit(dir_raw);
        let radius = hole.get("radius").and_then(Value::as_f64).unwrap_or(0.0);
        let adj_ids: Vec<i64> = hole
            .get("adjacent_face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();

        for face_id in adj_ids {
            if seen.contains(&face_id)
                || excluded_face_ids.contains(&face_id)
                || (face_id as usize) >= geometry.face_features.len()
            {
                continue;
            }
            let face = &geometry.face_features[face_id as usize];
            let (Some(f_dir), Some(f_orig)) = (face.axis_direction, face.axis_origin) else {
                continue;
            };
            if face.surface_type != "cone" {
                continue;
            }
            if _dot(_unit(f_dir), direction).abs() < 1.0 - 1e-6 {
                continue;
            }
            if _line_distance(f_orig, origin, direction) > _COAXIAL_TOLERANCE_MM {
                continue;
            }
            let circles: Vec<&EdgeFeature> = geometry
                .face_edges
                .get(&face_id)
                .map(|eids| {
                    eids.iter()
                        .filter_map(|&eid| geometry.edge_features.get(eid as usize))
                        .filter(|e| e.curve_type == "circle" && e.radius.unwrap_or(0.0) != 0.0)
                        .collect()
                })
                .unwrap_or_default();
            if circles.len() < 2 {
                continue;
            }
            let minor = *circles
                .iter()
                .min_by(|a, b| a.radius.unwrap().total_cmp(&b.radius.unwrap()))
                .unwrap();
            let major =
                *sc_py::py_max_by_key(circles.iter(), |c| PyFloat(c.radius.unwrap())).unwrap();
            let minor_r = minor.radius.unwrap();
            let major_r = major.radius.unwrap();
            if (minor_r - radius).abs() > _COAXIAL_TOLERANCE_MM
                || major_r <= minor_r + _COAXIAL_TOLERANCE_MM
            {
                continue;
            }
            let minor_center = _circle_center(minor);
            let major_center = _circle_center(major);
            let rise = _dot(_sub(major_center, minor_center), direction);
            let depth = rise.abs();
            if depth <= _COAXIAL_TOLERANCE_MM {
                continue;
            }
            let angle = 2.0 * ((major_r - minor_r) / depth).atan().to_degrees();
            if !(low <= angle && angle <= high) {
                continue;
            }
            if _ends_in_coaxial_bore(geometry, face_id, major, origin, direction) {
                continue;
            }
            let outward = if rise > 0.0 {
                direction
            } else {
                _scale(direction, -1.0)
            };
            seen.insert(face_id);

            let mut nominal = JsonMap::new();
            nominal.insert(
                "major_diameter_mm".to_string(),
                opt_f64_to_val(_round(Some(2.0 * major_r), 6)),
            );
            nominal.insert(
                "hole_diameter_mm".to_string(),
                opt_f64_to_val(_round(Some(2.0 * radius), 6)),
            );
            nominal.insert(
                "angle_deg".to_string(),
                opt_f64_to_val(_round(Some(angle), 3)),
            );
            nominal.insert(
                "depth_mm".to_string(),
                opt_f64_to_val(_round(Some(depth), 6)),
            );

            let mut placement = JsonMap::new();
            placement.insert("center".to_string(), Value::Array(_rp(major_center)));
            placement.insert("axis_direction".to_string(), Value::Array(_rd(outward)));

            let mut sizes = JsonMap::new();
            sizes.insert("radius".to_string(), Value::from(major_r));
            sizes.insert("angle".to_string(), Value::from(angle));
            sizes.insert("depth".to_string(), Value::from(depth));

            let mut row = JsonMap::new();
            row.insert(
                "id".to_string(),
                Value::String(format!("countersink:{face_id}")),
            );
            row.insert("kind".to_string(), Value::String("countersink".to_string()));
            row.insert(
                "hole_id".to_string(),
                hole.get("id").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "face_ids".to_string(),
                Value::Array(vec![Value::from(face_id)]),
            );
            row.insert(
                "edge_ids".to_string(),
                i64_slice_to_val(&context.face_edges(&[face_id])),
            );
            row.insert("nominal".to_string(), Value::Object(nominal));
            // STEP coordinates: the centre of the countersink at the part surface and the
            // direction out of the hole (the tool comes in against it).
            row.insert("placement".to_string(), Value::Object(placement));
            row.insert(
                "signature".to_string(),
                Value::Object(_signature(
                    context,
                    "countersink",
                    Some(major_center),
                    Some(outward),
                    Some(major_center),
                    None,
                    sizes,
                )),
            );
            row.insert(
                "source".to_string(),
                Value::String("classifier.manufacturing.holes".to_string()),
            );
            rows.push(row);
        }
    }
    rows
}

// py: classifier/feature_register.py::_circle_center @ 2f7a3f743cda
pub fn _circle_center(edge: &EdgeFeature) -> (f64, f64, f64) {
    edge.curve_origin.unwrap_or(edge.center)
}

// py: classifier/feature_register.py::_line_distance @ 7096b300eb2c
pub fn _line_distance(
    point: (f64, f64, f64),
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> f64 {
    let foot = _project_on_line(Some(point), Some(origin), Some(direction)).unwrap_or(origin);
    dist3(point, foot)
}

// py: classifier/feature_register.py::_ends_in_coaxial_bore @ 3ac1c98ee357
pub fn _ends_in_coaxial_bore(
    geometry: &StepGeometry,
    cone_face_id: i64,
    major: &EdgeFeature,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> bool {
    let major_r = major.radius.unwrap_or(0.0);
    for &face_id in &major.face_ids {
        if face_id == cone_face_id || (face_id as usize) >= geometry.face_features.len() {
            continue;
        }
        let face = &geometry.face_features[face_id as usize];
        if face.surface_type == "cylinder" {
            if let (Some(r), Some(f_dir), Some(f_orig)) = (
                face.radius.filter(|&v| v != 0.0),
                face.axis_direction,
                face.axis_origin,
            ) {
                if (r - major_r).abs() <= _COAXIAL_TOLERANCE_MM
                    && _dot(_unit(f_dir), direction).abs() >= 1.0 - 1e-6
                    && _line_distance(f_orig, origin, direction) <= _COAXIAL_TOLERANCE_MM
                {
                    return true;
                }
            }
        }
    }
    false
}

// py: classifier/feature_register.py::_pocket_features @ 7037e2b3c2ee
pub fn _pocket_features(
    context: &_Context<'_>,
    pockets: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for pocket in pockets {
        let floor_id = pocket
            .get("floor_face_id")
            .and_then(Value::as_i64)
            .unwrap_or(0);
        let floor = &geometry.face_features[floor_id as usize];
        let mut face_ids: Vec<i64> = vec![floor.index];
        if let Some(arr) = pocket.get("wall_face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(id) = v.as_i64() {
                    face_ids.push(id);
                }
            }
        }
        let depth = pocket.get("depth").and_then(Value::as_f64).unwrap_or(0.0);
        let mut nominal = JsonMap::new();
        nominal.insert(
            "depth_mm".to_string(),
            opt_f64_to_val(_round(Some(depth), 6)),
        );
        nominal.insert(
            "floor_area_mm2".to_string(),
            opt_f64_to_val(_round(Some(floor.area), 6)),
        );
        let mut sizes = JsonMap::new();
        sizes.insert("depth".to_string(), Value::from(depth));
        sizes.insert("area".to_string(), Value::from(floor.area));

        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            pocket.get("id").cloned().unwrap_or(Value::Null),
        );
        row.insert("kind".to_string(), Value::String("pocket".to_string()));
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                "pocket",
                Some(floor.center),
                None,
                None,
                floor.oriented_normal.or(floor.normal),
                sizes,
            )),
        );
        row.insert(
            "related_face_ids".to_string(),
            Value::Array(vec![pocket
                .get("reference_face_id")
                .cloned()
                .unwrap_or(Value::Null)]),
        );
        row.insert(
            "source".to_string(),
            Value::String("classifier.manufacturing.pockets".to_string()),
        );
        rows.push(row);
    }
    rows
}

// py: classifier/feature_register.py::_cutout_features @ eb581033a0d3
pub fn _cutout_features(
    context: &_Context<'_>,
    cutouts: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for cutout in cutouts {
        let face_ids: Vec<i64> = cutout
            .get("wall_face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        let opening_ids: Vec<i64> = cutout
            .get("opening_face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        let openings: Vec<_> = opening_ids
            .iter()
            .filter_map(|&fid| geometry.face_features.get(fid as usize))
            .collect();
        let normal = openings.first().and_then(|f| f.normal);
        let area = py_sum_f64(
            face_ids
                .iter()
                .filter_map(|&fid| geometry.face_features.get(fid as usize).map(|f| f.area)),
            0.0,
        );
        let mut nominal = JsonMap::new();
        nominal.insert(
            "wall_area_mm2".to_string(),
            opt_f64_to_val(_round(Some(area), 6)),
        );
        nominal.insert(
            "wall_face_count".to_string(),
            Value::from(face_ids.len() as i64),
        );
        let mut sizes = JsonMap::new();
        sizes.insert("area".to_string(), Value::from(area));

        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            cutout.get("id").cloned().unwrap_or(Value::Null),
        );
        row.insert("kind".to_string(), Value::String("cutout".to_string()));
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                "cutout",
                context.area_centroid(&face_ids),
                normal,
                None,
                None,
                sizes,
            )),
        );
        row.insert(
            "related_face_ids".to_string(),
            Value::Array(openings.iter().map(|f| Value::from(f.index)).collect()),
        );
        row.insert(
            "source".to_string(),
            Value::String("classifier.manufacturing.through_cutouts".to_string()),
        );
        rows.push(row);
    }
    rows
}

/// Slots, steps and flat chamfers of a milled part (no Python counterpart). They are extra names:
/// the faces of a slot or a step are also in a `cutout` row.
pub fn _milled_shape_features(
    context: &_Context<'_>,
    pockets: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for shape in milled_shapes(geometry, pockets) {
        let kind = match shape.kind {
            MilledShapeKind::Slot => "slot",
            MilledShapeKind::Step => "step",
            MilledShapeKind::Chamfer => "chamfer",
        };
        let face = &geometry.face_features[shape.face_id as usize];
        // The walls of a chamfer are the faces next to it, not a part of it.
        let chamfer = shape.kind == MilledShapeKind::Chamfer;
        let mut face_ids: Vec<i64> = vec![shape.face_id];
        if !chamfer {
            face_ids.extend(&shape.wall_face_ids);
        }
        let mut nominal = JsonMap::new();
        let mut sizes = JsonMap::new();
        if let Some(width) = shape.width {
            nominal.insert("width_mm".to_string(), opt_f64_to_val(_round(Some(width), 6)));
            sizes.insert("width".to_string(), Value::from(width));
        }
        if let Some(depth) = shape.depth {
            nominal.insert("depth_mm".to_string(), opt_f64_to_val(_round(Some(depth), 6)));
            sizes.insert("depth".to_string(), Value::from(depth));
        }
        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            Value::String(format!("{kind}:{}", shape.face_id)),
        );
        row.insert("kind".to_string(), Value::String(kind.to_string()));
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                kind,
                Some(face.center),
                None,
                None,
                face.oriented_normal.or(face.normal),
                sizes,
            )),
        );
        row.insert(
            "related_face_ids".to_string(),
            i64_slice_to_val(if chamfer { &shape.wall_face_ids } else { &[] }),
        );
        row.insert(
            "source".to_string(),
            Value::String("classifier.milled_shapes".to_string()),
        );
        rows.push(row);
    }
    rows
}

// py: classifier/feature_register.py::_thread_features @ b9ce367e8cf2
pub fn _thread_features(
    context: &_Context<'_>,
    threads: &[JsonMap<String, Value>],
    helical_operation: bool,
) -> Vec<JsonMap<String, Value>> {
    if threads.is_empty() {
        return Vec::new();
    }
    let bridge = lathe_cam_bridge();
    let configuration = bridge.extract_thread_configuration(context.geometry, threads);
    let regions = configuration
        .get("regions")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();

    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for group in bridge.thread_extraction_groups(threads) {
        if group.is_empty() {
            continue;
        }
        let first = &group[0];
        let mut edge_ids: Vec<i64> = group
            .iter()
            .filter_map(|edge| edge.get("edge_id").and_then(Value::as_i64))
            .collect();
        edge_ids.sort();
        let mut face_set: BTreeSet<i64> = BTreeSet::new();
        for edge in &group {
            if let Some(arr) = edge.get("face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(id) = v.as_i64() {
                        face_set.insert(id);
                    }
                }
            }
        }
        let face_ids: Vec<i64> = face_set.iter().copied().collect();
        let mut all_face_set =
            crate::threaded_turning::modeled_thread_group_all_faces(context.geometry, &group);
        for fid in bridge.thread_termination_faces(context.geometry, &group) {
            all_face_set.insert(fid);
        }
        let all_face_ids: Vec<i64> = all_face_set.into_iter().collect();
        let side = match first.get("side").and_then(Value::as_str) {
            Some("internal") => "internal",
            Some("external") => "external",
            _ => "unresolved",
        };
        let z_min = group
            .iter()
            .filter_map(|e| e.get("z_min_mm").and_then(Value::as_f64))
            .fold(f64::INFINITY, f64::min);
        let z_max = group
            .iter()
            .filter_map(|e| e.get("z_max_mm").and_then(Value::as_f64))
            .fold(f64::NEG_INFINITY, f64::max);
        let radii_set: BTreeSet<PyFloat> = group
            .iter()
            .filter_map(|e| e.get("radius_mm").and_then(Value::as_f64))
            .map(|r| PyFloat(py_round(r, 4)))
            .collect();
        let radii: Vec<f64> = radii_set.into_iter().map(|r| r.0).collect();
        let mut leads: Vec<f64> = group
            .iter()
            .filter_map(|e| e.get("measured_lead_mm").and_then(Value::as_f64))
            .collect();
        leads.sort_by(|a, b| a.total_cmp(b));
        let lead = leads[leads.len() / 2];
        let direction =
            _unit(vec3_from_val(first.get("axis_direction")).unwrap_or((0.0, 0.0, 1.0)));
        let origin = vec3_from_val(first.get("axis_origin")).unwrap_or((0.0, 0.0, 0.0));
        let axis_point = _add(origin, _scale(direction, (z_min + z_max) / 2.0));

        let mut nominal = JsonMap::new();
        nominal.insert("lead_mm".to_string(), opt_f64_to_val(_round(Some(lead), 6)));
        nominal.insert(
            "handedness".to_string(),
            first.get("handedness").cloned().unwrap_or(Value::Null),
        );
        nominal.insert(
            "length_mm".to_string(),
            opt_f64_to_val(_round(Some(z_max - z_min), 6)),
        );
        nominal.insert(
            "helix_diameters_mm".to_string(),
            Value::Array(
                radii
                    .iter()
                    .map(|&r| opt_f64_to_val(_round(Some(2.0 * r), 6)))
                    .collect(),
            ),
        );
        nominal.insert(
            "major_diameter_mm".to_string(),
            if radii.len() > 1 {
                opt_f64_to_val(_round(Some(2.0 * radii[radii.len() - 1]), 6))
            } else {
                Value::Null
            },
        );
        nominal.insert(
            "minor_diameter_mm".to_string(),
            if radii.len() > 1 {
                opt_f64_to_val(_round(Some(2.0 * radii[0]), 6))
            } else {
                Value::Null
            },
        );
        nominal.insert("pitch_mm".to_string(), Value::Null);
        nominal.insert(
            "pitch_note".to_string(),
            Value::String(
                "Pitch needs the start count; the helix fit gives the lead only.".to_string(),
            ),
        );

        let mut measured = JsonMap::new();
        if let Some(region_props) = regions.iter().find_map(|r| {
            let rfids: BTreeSet<i64> = r
                .get("face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            if rfids == face_set {
                r.get("properties").and_then(Value::as_object)
            } else {
                None
            }
        }) {
            for (k, v) in region_props {
                if !matches!(k.as_str(), "flank_profile" | "modeled_runout") {
                    measured.insert(k.clone(), v.clone());
                }
            }
        }

        // Keep the existing edge-based nominal diameter for tolerance questions.
        // Sampled extrema and their uncertainty remain separate measurements.
        for key in ["starts", "pitch_mm", "flank_angle_deg"] {
            let val = measured
                .get(key)
                .and_then(Value::as_object)
                .and_then(|o| o.get("value"))
                .cloned()
                .unwrap_or(Value::Null);
            nominal.insert(key.to_string(), val);
        }
        nominal.insert("designation".to_string(), Value::Null);
        nominal.insert(
            "diameter_basis".to_string(),
            Value::String(
                "Helical edge radii. Independent section estimates remain in measurements."
                    .to_string(),
            ),
        );
        let pitch_resolved = !nominal.get("pitch_mm").map(Value::is_null).unwrap_or(true);
        nominal.insert(
            "pitch_note".to_string(),
            Value::String(
                if pitch_resolved {
                    "Pitch follows the measured start count."
                } else {
                    "The start count remains unresolved; the helix fit gives the lead only."
                }
                .to_string(),
            ),
        );

        let mut sizes = JsonMap::new();
        sizes.insert("lead".to_string(), Value::from(lead));
        sizes.insert("length".to_string(), Value::from(z_max - z_min));
        sizes.insert("radius".to_string(), Value::from(radii[radii.len() - 1]));
        sizes.insert("side".to_string(), Value::String(side.to_string()));

        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            Value::String(format!("thread:edge:{}", edge_ids[0])),
        );
        row.insert(
            "kind".to_string(),
            Value::String(if helical_operation {
                format!("modeled_helix_{side}")
            } else {
                format!("thread_{side}")
            }),
        );
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert("all_face_ids".to_string(), i64_slice_to_val(&all_face_ids));
        row.insert("edge_ids".to_string(), i64_slice_to_val(&edge_ids));
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert("measurements".to_string(), Value::Object(measured));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                "thread",
                Some(axis_point),
                Some(direction),
                Some(axis_point),
                None,
                sizes,
            )),
        );
        row.insert(
            "source".to_string(),
            Value::String("lathe_cam.thread_geometry.detect_modeled_threads".to_string()),
        );
        rows.push(row);
    }
    rows
}

// py: classifier/feature_register.py::_shaft_features @ adc7db85e29f
pub fn _shaft_features(
    context: &_Context<'_>,
    spin_test: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let Some(evidence) = spin_test
        .get("shaft_routing_evidence")
        .and_then(Value::as_object)
    else {
        return rows;
    };
    let Some(ops) = evidence
        .get("secondary_operations")
        .and_then(Value::as_array)
    else {
        return rows;
    };
    for op_val in ops {
        let Some(operation) = op_val.as_object() else {
            continue;
        };
        let face_ids: Vec<i64> = operation
            .get("face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        let Some(&min_fid) = face_ids.iter().min() else {
            continue;
        };
        let kind = operation.get("kind").and_then(Value::as_str).unwrap_or("");
        let mut nominal = JsonMap::new();
        for k in [
            "offset_mm",
            "phase_deg",
            "diameter_mm",
            "length_mm",
            "width_mm",
            "depth_mm",
            "lead_mm",
            "lead_status",
            "handedness",
            "form",
            "standard",
            "bore_diameter_mm",
            "flat_distance_mm",
            "across_flat_mm",
        ] {
            if let Some(v) = operation.get(k) {
                nominal.insert(k.to_string(), v.clone());
            }
        }
        let axis_dir = operation
            .get("axis")
            .and_then(Value::as_object)
            .or_else(|| evidence.get("axis").and_then(Value::as_object))
            .and_then(|a| vec3_from_val(a.get("direction")));

        let mut row = JsonMap::new();
        row.insert("id".to_string(), Value::String(format!("{kind}:{min_fid}")));
        row.insert("kind".to_string(), Value::String(kind.to_string()));
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal.clone()));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                kind,
                context.area_centroid(&face_ids),
                axis_dir,
                None,
                None,
                nominal,
            )),
        );
        row.insert(
            "capability_status".to_string(),
            operation
                .get("capability_status")
                .cloned()
                .unwrap_or(Value::Null),
        );
        row.insert(
            "source".to_string(),
            Value::String("classifier.shaft_routing".to_string()),
        );
        rows.push(row);
    }
    rows
}

// py: classifier/feature_register.py::_pattern_features @ 2a8687993ba1
pub fn _pattern_features(
    context: &_Context<'_>,
    patterns: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for pattern in patterns {
        let Some(id) = pattern
            .get("id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        let mut face_ids: Vec<i64> = pattern
            .get("face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        if face_ids.is_empty() {
            continue;
        }
        face_ids.sort();
        let direction = vec3_from_val(pattern.get("axis_direction"));
        let axis_origin = vec3_from_val(pattern.get("axis_origin"));
        let kind = pattern
            .get("kind")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("pattern");
        let centroid = context.area_centroid(&face_ids);
        let axis_point = match (direction, axis_origin) {
            (Some(d), Some(o)) => _project_on_line(centroid, Some(o), Some(_unit(d))),
            _ => None,
        };

        let mut nominal = JsonMap::new();
        nominal.insert(
            "count".to_string(),
            pattern.get("N").cloned().unwrap_or(Value::Null),
        );
        nominal.insert(
            "pitch_diameter_estimate_mm".to_string(),
            pattern
                .get("pitch_diameter_estimate_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        nominal.insert(
            "face_width_mm".to_string(),
            pattern.get("face_width_mm").cloned().unwrap_or(Value::Null),
        );

        let mut sizes = JsonMap::new();
        if let Some(n) = pattern.get("N") {
            sizes.insert("count".to_string(), n.clone());
        }
        if let Some(pd) = pattern.get("pitch_diameter_estimate_mm") {
            sizes.insert("pitch_diameter".to_string(), pd.clone());
        }

        let mut row = JsonMap::new();
        row.insert("id".to_string(), Value::String(id.to_string()));
        row.insert("kind".to_string(), Value::String(kind.to_string()));
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context, kind, centroid, direction, axis_point, None, sizes,
            )),
        );
        row.insert(
            "source".to_string(),
            Value::String("classifier.spin_test.manufacturing_features".to_string()),
        );
        rows.push(row);
    }
    rows
}

// ---------------------------------------------------------------------------
// Lathe section features linked to B-rep faces

// py: classifier/feature_register.py::_turned_features @ d22c45bb379b
pub fn _turned_features(
    context: &_Context<'_>,
    spin_test: Option<&JsonMap<String, Value>>,
) -> (
    Vec<JsonMap<String, Value>>,
    Option<JsonMap<String, Value>>,
    Vec<JsonMap<String, Value>>,
) {
    let geometry = context.geometry;
    let bridge = lathe_cam_bridge();
    let Some((origin, direction)) = bridge.resolve_turning_axis(geometry, spin_test) else {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("turning_axis_unavailable".to_string()),
        );
        return (Vec::new(), None, vec![issue]);
    };
    let model = bridge.extract_turning_section(geometry, origin, direction);
    let mut frame = JsonMap::new();
    frame.insert("origin".to_string(), Value::Array(_rp(model.origin)));
    frame.insert("axis".to_string(), Value::Array(_rd(model.axis)));
    frame.insert("radial".to_string(), Value::Array(_rd(model.radial)));
    frame.insert(
        "source".to_string(),
        Value::String(
            "lathe_cam.profile._resolve_axis + material_regions.extract_section_loops".to_string(),
        ),
    );
    if !model.has_loops {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("turning_section_unresolved".to_string()),
        );
        issue.insert(
            "detail".to_string(),
            Value::Array(model.issues.into_iter().map(Value::Object).collect()),
        );
        return (Vec::new(), Some(frame), vec![issue]);
    }

    // A thread or freeform curve leaves a section issue; the other edges still link.
    let mut issue_counts: BTreeMap<String, i64> = BTreeMap::new();
    for item in &model.issues {
        let code = item
            .get("code")
            .and_then(Value::as_str)
            .unwrap_or("None")
            .to_string();
        *issue_counts.entry(code).or_insert(0) += 1;
    }
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    if !model.issues.is_empty() {
        let mut detail = JsonMap::new();
        for (k, v) in issue_counts {
            detail.insert(k, Value::from(v));
        }
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("turning_section_partial".to_string()),
        );
        issue.insert("detail".to_string(), Value::Object(detail));
        issues.push(issue);
    }

    let mut edges: BTreeMap<String, JsonMap<String, Value>> = BTreeMap::new();
    for edge in &model.classified_edges {
        if let Some(eid) = edge.get("edge_id").and_then(Value::as_str) {
            edges.insert(eid.to_string(), edge.clone());
        }
    }
    let links = _section_face_links(context, &model, &edges);
    let mut unlinked: Vec<String> = edges
        .iter()
        .filter(|(edge_id, edge)| {
            edge.get("side").and_then(Value::as_str) != Some("axis")
                && links.get(*edge_id).map(|v| v.is_empty()).unwrap_or(true)
        })
        .map(|(edge_id, _)| edge_id.clone())
        .collect();
    unlinked.sort();
    if !unlinked.is_empty() {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("turned_section_edges_without_face".to_string()),
        );
        issue.insert(
            "edge_ids".to_string(),
            Value::Array(unlinked.into_iter().map(Value::String).collect()),
        );
        issues.push(issue);
    }

    let mut z_values: Vec<f64> = Vec::new();
    for edge in edges.values() {
        if let Some(z0) = edge.get("z_min_mm").and_then(Value::as_f64) {
            z_values.push(z0);
        }
        if let Some(z1) = edge.get("z_max_mm").and_then(Value::as_f64) {
            z_values.push(z1);
        }
    }
    let (z_low, z_high) = if z_values.is_empty() {
        (0.0, 0.0)
    } else {
        (
            z_values.iter().copied().fold(f64::INFINITY, f64::min),
            z_values.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        )
    };
    let axis = model.axis;
    let base = model.origin;
    let place = |z: f64| -> (f64, f64, f64) { _add(base, _scale(axis, z)) };

    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for row_in in &model.recognized_rows {
        let source_edges: Vec<String> = row_in
            .get("source_edges")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_str().map(str::to_string))
                    .collect()
            })
            .unwrap_or_default();
        let mut face_set: BTreeSet<i64> = BTreeSet::new();
        for edge_id in &source_edges {
            if let Some(fids) = links.get(edge_id) {
                for &fid in fids {
                    face_set.insert(fid);
                }
            }
        }
        let face_ids: Vec<i64> = face_set.into_iter().collect();
        let (kind, nominal, mut sizes) = _turned_nominal(row_in, &edges, z_low, z_high);
        let (z0, z1) = _turned_z_range(row_in, &source_edges, &edges);
        let mid = (z0 + z1) / 2.0;
        sizes.insert("z_from_min".to_string(), Value::from(mid - z_low));
        sizes.insert("z_from_max".to_string(), Value::from(z_high - mid));

        let feat_id = row_in
            .get("feature_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let mut row = JsonMap::new();
        row.insert("id".to_string(), Value::String(format!("turned:{feat_id}")));
        row.insert("kind".to_string(), Value::String(kind.to_string()));
        row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                kind,
                Some(place(mid)),
                Some(axis),
                Some(place(mid)),
                None,
                sizes,
            )),
        );
        row.insert(
            "section_feature_id".to_string(),
            Value::String(feat_id.to_string()),
        );
        row.insert(
            "section_edges".to_string(),
            Value::Array(source_edges.into_iter().map(Value::String).collect()),
        );
        row.insert(
            "side".to_string(),
            row_in.get("side").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "recognition".to_string(),
            row_in.get("recognition").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "source".to_string(),
            Value::String("lathe_cam.turning_features".to_string()),
        );
        rows.push(row);
    }

    let mut end_face_set: BTreeSet<i64> = BTreeSet::new();
    for (edge_id, edge) in &edges {
        if edge.get("side").and_then(Value::as_str) == Some("radial_wall") {
            let z0 = edge.get("z_min_mm").and_then(Value::as_f64).unwrap_or(0.0);
            let z1 = edge.get("z_max_mm").and_then(Value::as_f64).unwrap_or(0.0);
            if (z0 - z_low).abs() <= 1e-6 || (z1 - z_high).abs() <= 1e-6 {
                if let Some(fids) = links.get(edge_id) {
                    for &fid in fids {
                        end_face_set.insert(fid);
                    }
                }
            }
        }
    }
    let end_faces: Vec<i64> = end_face_set.into_iter().collect();
    if !z_values.is_empty() {
        let mid = (z_low + z_high) / 2.0;
        let mut nominal = JsonMap::new();
        nominal.insert(
            "length_mm".to_string(),
            opt_f64_to_val(_round(Some(z_high - z_low), 6)),
        );
        nominal.insert(
            "z_min_mm".to_string(),
            opt_f64_to_val(_round(Some(z_low), 6)),
        );
        nominal.insert(
            "z_max_mm".to_string(),
            opt_f64_to_val(_round(Some(z_high), 6)),
        );
        let mut sizes = JsonMap::new();
        sizes.insert("length".to_string(), Value::from(z_high - z_low));

        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            Value::String("turned:length:overall".to_string()),
        );
        row.insert(
            "kind".to_string(),
            Value::String("turned_length".to_string()),
        );
        row.insert("face_ids".to_string(), i64_slice_to_val(&end_faces));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(&end_faces)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                "turned_length",
                Some(place(mid)),
                Some(axis),
                Some(place(mid)),
                None,
                sizes,
            )),
        );
        row.insert("section_feature_id".to_string(), Value::Null);
        row.insert("section_edges".to_string(), Value::Array(vec![]));
        row.insert("side".to_string(), Value::Null);
        row.insert(
            "recognition".to_string(),
            Value::String("recognized".to_string()),
        );
        row.insert(
            "source".to_string(),
            Value::String("lathe_cam.material_regions".to_string()),
        );
        rows.push(row);
    }
    (rows, Some(frame), issues)
}

// py: classifier/feature_register.py::_turned_z_range @ 5a99679d4bad
pub fn _turned_z_range(
    row: &JsonMap<String, Value>,
    source_edges: &[String],
    edges: &BTreeMap<String, JsonMap<String, Value>>,
) -> (f64, f64) {
    if let (Some(z0), Some(z1)) = (
        row.get("z0_mm").and_then(Value::as_f64),
        row.get("z1_mm").and_then(Value::as_f64),
    ) {
        return (z0, z1);
    }
    let mut values: Vec<f64> = Vec::new();
    for edge_id in source_edges {
        if let Some(edge) = edges.get(edge_id) {
            if let Some(z0) = edge.get("z_min_mm").and_then(Value::as_f64) {
                values.push(z0);
            }
            if let Some(z1) = edge.get("z_max_mm").and_then(Value::as_f64) {
                values.push(z1);
            }
        }
    }
    if values.is_empty() {
        (0.0, 0.0)
    } else {
        (
            values.iter().copied().fold(f64::INFINITY, f64::min),
            values.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        )
    }
}

// py: classifier/feature_register.py::_turned_nominal @ 38989b7cedeb
pub fn _turned_nominal(
    row: &JsonMap<String, Value>,
    _edges: &BTreeMap<String, JsonMap<String, Value>>,
    z_low: f64,
    z_high: f64,
) -> (&'static str, JsonMap<String, Value>, JsonMap<String, Value>) {
    let kind = row.get("kind").and_then(Value::as_str);
    if matches!(kind, Some("bore") | Some("centre_hole")) {
        let kind_str = if kind == Some("bore") {
            "bore"
        } else {
            "centre_hole"
        };
        let z0 = row.get("z0_mm").and_then(Value::as_f64).unwrap_or(0.0);
        let z1 = row.get("z1_mm").and_then(Value::as_f64).unwrap_or(0.0);
        let depth = z1 - z0;
        let d_min = row
            .get("diameter_min_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let d_max = row
            .get("diameter_max_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let mut nominal = JsonMap::new();
        nominal.insert(
            "diameter_min_mm".to_string(),
            opt_f64_to_val(_round(Some(d_min), 6)),
        );
        nominal.insert(
            "diameter_max_mm".to_string(),
            opt_f64_to_val(_round(Some(d_max), 6)),
        );
        nominal.insert(
            "depth_mm".to_string(),
            opt_f64_to_val(_round(Some(depth), 6)),
        );
        nominal.insert(
            "topology".to_string(),
            row.get("topology").cloned().unwrap_or(Value::Null),
        );
        if kind_str == "centre_hole" {
            nominal.insert(
                "pilot_diameter_mm".to_string(),
                opt_f64_to_val(_round(
                    row.get("pilot_diameter_mm").and_then(Value::as_f64),
                    6,
                )),
            );
            nominal.insert(
                "seat_angle_deg".to_string(),
                row.get("seat_angle_deg").cloned().unwrap_or(Value::Null),
            );
        }
        let mut sizes = JsonMap::new();
        sizes.insert("diameter_min".to_string(), Value::from(d_min));
        sizes.insert("diameter_max".to_string(), Value::from(d_max));
        sizes.insert("depth".to_string(), Value::from(depth));
        return (kind_str, nominal, sizes);
    }
    if kind == Some("groove") {
        let width = row.get("width_mm").and_then(Value::as_f64).unwrap_or(0.0);
        let depth = row.get("depth_mm").and_then(Value::as_f64).unwrap_or(0.0);
        let radius = row.get("radius_mm").and_then(Value::as_f64).unwrap_or(0.0);
        let entry_d = row
            .get("entry_diameter_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let mut nominal = JsonMap::new();
        nominal.insert(
            "width_mm".to_string(),
            opt_f64_to_val(_round(Some(width), 6)),
        );
        nominal.insert(
            "depth_mm".to_string(),
            opt_f64_to_val(_round(Some(depth), 6)),
        );
        nominal.insert(
            "floor_diameter_mm".to_string(),
            opt_f64_to_val(_round(Some(2.0 * radius), 6)),
        );
        nominal.insert(
            "entry_diameter_mm".to_string(),
            opt_f64_to_val(_round(Some(entry_d), 6)),
        );
        let mut sizes = JsonMap::new();
        sizes.insert("width".to_string(), Value::from(width));
        sizes.insert("depth".to_string(), Value::from(depth));
        sizes.insert("diameter".to_string(), Value::from(2.0 * radius));
        return ("groove", nominal, sizes);
    }

    let points: Vec<(f64, f64)> = row
        .get("points_zr")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let pa = p.as_array()?;
                    Some((pa.first()?.as_f64()?, pa.get(1)?.as_f64()?))
                })
                .collect()
        })
        .unwrap_or_default();
    let (start, end) = if points.is_empty() {
        ((0.0, 0.0), (0.0, 0.0))
    } else {
        (points[0], points[points.len() - 1])
    };
    let dz = (end.0 - start.0).abs();
    let dr = (end.1 - start.1).abs();
    let mapped = turned_profile_kind(kind);
    if mapped == "turned_diameter" {
        let mut nominal = JsonMap::new();
        nominal.insert(
            "diameter_mm".to_string(),
            opt_f64_to_val(_round(Some(2.0 * start.1), 6)),
        );
        nominal.insert("length_mm".to_string(), opt_f64_to_val(_round(Some(dz), 6)));
        let mut sizes = JsonMap::new();
        sizes.insert("diameter".to_string(), Value::from(2.0 * start.1));
        sizes.insert("length".to_string(), Value::from(dz));
        return (mapped, nominal, sizes);
    }
    if mapped == "turned_shoulder" {
        let z = start.0;
        let d_from = 2.0 * start.1.min(end.1);
        let d_to = 2.0 * start.1.max(end.1);
        let mut nominal = JsonMap::new();
        nominal.insert("z_mm".to_string(), opt_f64_to_val(_round(Some(z), 6)));
        nominal.insert(
            "distance_from_z_min_mm".to_string(),
            opt_f64_to_val(_round(Some(z - z_low), 6)),
        );
        nominal.insert(
            "distance_from_z_max_mm".to_string(),
            opt_f64_to_val(_round(Some(z_high - z), 6)),
        );
        nominal.insert(
            "diameter_from_mm".to_string(),
            opt_f64_to_val(_round(Some(d_from), 6)),
        );
        nominal.insert(
            "diameter_to_mm".to_string(),
            opt_f64_to_val(_round(Some(d_to), 6)),
        );
        let mut sizes = JsonMap::new();
        sizes.insert("diameter_from".to_string(), Value::from(d_from));
        sizes.insert("diameter_to".to_string(), Value::from(d_to));
        return (mapped, nominal, sizes);
    }
    if matches!(mapped, "chamfer" | "taper") {
        let angle = if dz != 0.0 || dr != 0.0 {
            dr.atan2(dz).to_degrees()
        } else {
            0.0
        };
        let d_from = 2.0 * start.1.min(end.1);
        let d_to = 2.0 * start.1.max(end.1);
        let mut nominal = JsonMap::new();
        nominal.insert(
            "axial_length_mm".to_string(),
            opt_f64_to_val(_round(Some(dz), 6)),
        );
        nominal.insert(
            "radial_length_mm".to_string(),
            opt_f64_to_val(_round(Some(dr), 6)),
        );
        nominal.insert(
            "angle_to_axis_deg".to_string(),
            opt_f64_to_val(_round(Some(angle), 6)),
        );
        nominal.insert(
            "diameter_from_mm".to_string(),
            opt_f64_to_val(_round(Some(d_from), 6)),
        );
        nominal.insert(
            "diameter_to_mm".to_string(),
            opt_f64_to_val(_round(Some(d_to), 6)),
        );
        if mapped == "taper"
            && points.len() == 2
            && row.get("profile_kind").and_then(Value::as_str) != Some("arc")
        {
            // A Morse or metric taper, inside or outside, gets its designation (step-classifier#219).
            if let Some(standard) = lathe_cam_bridge().taper_standard(d_to, d_from, dz) {
                for (k, v) in standard {
                    nominal.insert(k, v);
                }
            }
        }
        let mut sizes = JsonMap::new();
        sizes.insert("axial_length".to_string(), Value::from(dz));
        sizes.insert("radial_length".to_string(), Value::from(dr));
        sizes.insert("angle_deg".to_string(), Value::from(angle));
        return (mapped, nominal, sizes);
    }
    if mapped == "fillet" {
        let radius = row
            .get("radius_mm")
            .and_then(Value::as_f64)
            .filter(|&r| r != 0.0);
        let mut nominal = JsonMap::new();
        nominal.insert("radius_mm".to_string(), opt_f64_to_val(_round(radius, 6)));
        nominal.insert(
            "curvature".to_string(),
            row.get("curvature").cloned().unwrap_or(Value::Null),
        );
        let mut sizes = JsonMap::new();
        if let Some(r) = radius {
            sizes.insert("radius".to_string(), Value::from(r));
        }
        if let Some(curv) = row.get("curvature") {
            sizes.insert("curvature".to_string(), curv.clone());
        }
        return (mapped, nominal, sizes);
    }
    let mut nominal = JsonMap::new();
    nominal.insert(
        "axial_length_mm".to_string(),
        opt_f64_to_val(_round(Some(dz), 6)),
    );
    nominal.insert(
        "radial_length_mm".to_string(),
        opt_f64_to_val(_round(Some(dr), 6)),
    );
    let mut sizes = JsonMap::new();
    sizes.insert("axial_length".to_string(), Value::from(dz));
    (mapped, nominal, sizes)
}

// py: classifier/feature_register.py::_section_face_links @ 565b85462420
pub fn _section_face_links(
    context: &_Context<'_>,
    model: &TurnedSectionModel,
    edges: &BTreeMap<String, JsonMap<String, Value>>,
) -> BTreeMap<String, Vec<i64>> {
    let non_axis: BTreeMap<String, JsonMap<String, Value>> = edges
        .iter()
        .filter(|(_, edge)| edge.get("side").and_then(Value::as_str) != Some("axis"))
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();
    if !model.same_shape_as_geometry {
        return lathe_cam_bridge().link_section_edges(
            context.geometry,
            model.origin,
            model.axis,
            model.radial,
            &non_axis,
        );
    }
    let mut links: BTreeMap<String, Vec<i64>> = BTreeMap::new();
    for (edge_id, edge) in non_axis {
        let mut fids: Vec<i64> = edge
            .get("face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        fids.sort();
        links.insert(edge_id, fids);
    }
    links
}

// ---------------------------------------------------------------------------
// Planes: coplanar planar faces (primeformlabs/d2o#803)

// py: classifier/feature_register.py::_plane_features @ 9cc3e4948da5
pub fn _plane_features(
    context: &_Context<'_>,
    turning_frame: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let mut clusters: Vec<((f64, f64, f64), Vec<(f64, Vec<i64>)>)> = Vec::new();
    for face in &geometry.face_features {
        let raw = face.oriented_normal.or(face.normal);
        if face.surface_type != "plane" || raw.is_none() {
            continue;
        }
        let normal = _unit(raw.unwrap());
        let offset = _dot(face.center, normal);
        let c_idx = match clusters
            .iter()
            .position(|row| _dot(row.0, normal) >= 1.0 - PLANE_NORMAL_TOLERANCE)
        {
            Some(idx) => idx,
            None => {
                clusters.push((normal, Vec::new()));
                clusters.len() - 1
            }
        };
        let groups = &mut clusters[c_idx].1;
        if let Some(group) = groups
            .iter_mut()
            .find(|row| (row.0 - offset).abs() <= PLANE_OFFSET_TOLERANCE_MM)
        {
            group.1.push(face.index);
        } else {
            groups.push((offset, vec![face.index]));
        }
    }

    let axis = turning_frame
        .and_then(|tf| vec3_from_val(tf.get("axis")))
        .map(_unit);
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for (normal, groups) in clusters {
        for (_offset, mut face_ids) in groups {
            face_ids.sort();
            let area = py_sum_f64(
                face_ids
                    .iter()
                    .map(|&fid| geometry.face_features[fid as usize].area),
                0.0,
            );
            let centroid = context.area_centroid(&face_ids);
            let (length, width) = _plane_rectangle(context, &face_ids, normal);
            let mut nominal = JsonMap::new();
            nominal.insert(
                "area_mm2".to_string(),
                opt_f64_to_val(_round(Some(area), 6)),
            );
            nominal.insert("length_mm".to_string(), opt_f64_to_val(_round(length, 6)));
            nominal.insert("width_mm".to_string(), opt_f64_to_val(_round(width, 6)));
            nominal.insert("face_count".to_string(), Value::from(face_ids.len() as i64));

            let mut sizes = JsonMap::new();
            sizes.insert("area".to_string(), Value::from(area));
            if let Some(l) = length {
                sizes.insert("length".to_string(), Value::from(l));
            }
            if let Some(w) = width {
                sizes.insert("width".to_string(), Value::from(w));
            }
            sizes.insert("face_count".to_string(), Value::from(face_ids.len() as i64));

            let mut row = JsonMap::new();
            row.insert(
                "id".to_string(),
                Value::String(format!("plane:{}", face_ids[0])),
            );
            row.insert("kind".to_string(), Value::String("flat_face".to_string()));
            row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
            row.insert(
                "edge_ids".to_string(),
                i64_slice_to_val(&context.face_edges(&face_ids)),
            );
            row.insert("nominal".to_string(), Value::Object(nominal));
            row.insert(
                "signature".to_string(),
                Value::Object(_signature(
                    context,
                    "plane",
                    centroid,
                    None,
                    None,
                    Some(normal),
                    sizes,
                )),
            );
            row.insert(
                "source".to_string(),
                Value::String("brep_planar_faces".to_string()),
            );
            if let Some(ax) = axis {
                // A face across the turning axis is lathe work (an end face, a shoulder).
                row.insert(
                    "across_turning_axis".to_string(),
                    Value::Bool(_dot(normal, ax).abs() >= 1.0 - PLANE_NORMAL_TOLERANCE),
                );
            }
            rows.push(row);
        }
    }
    rows.sort_by_key(|row| {
        row.get("face_ids")
            .and_then(Value::as_array)
            .and_then(|a| a.first())
            .and_then(Value::as_i64)
            .unwrap_or(0)
    });
    rows
}

// py: classifier/feature_register.py::_plane_rectangle @ 07a83219efff
pub fn _plane_rectangle(
    context: &_Context<'_>,
    face_ids: &[i64],
    normal: (f64, f64, f64),
) -> (Option<f64>, Option<f64>) {
    let points = _plane_boundary_points(context, face_ids);
    if points.len() < 3 {
        return (None, None);
    }
    let helper = if normal.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let u = _unit(_cross(normal, helper));
    let v = _cross(normal, u);
    let projected: Vec<(f64, f64)> = points
        .iter()
        .map(|&point| (_dot(point, u), _dot(point, v)))
        .collect();
    let hull = _convex_hull(&projected);
    if hull.len() < 3 {
        return (None, None);
    }
    let mut best: Option<(f64, f64)> = None;
    for (index, &start) in hull.iter().enumerate() {
        let end = hull[(index + 1) % hull.len()];
        let dx = end.0 - start.0;
        let dy = end.1 - start.1;
        let size = sc_py::py_hypot(dx, dy);
        if size <= 1e-12 {
            continue;
        }
        let ex = dx / size;
        let ey = dy / size;
        let mut min_a = f64::INFINITY;
        let mut max_a = f64::NEG_INFINITY;
        let mut min_b = f64::INFINITY;
        let mut max_b = f64::NEG_INFINITY;
        for &(x, y) in &hull {
            let a = x * ex + y * ey;
            let b = -x * ey + y * ex;
            min_a = min_a.min(a);
            max_a = max_a.max(a);
            min_b = min_b.min(b);
            max_b = max_b.max(b);
        }
        let sides = (max_a - min_a, max_b - min_b);
        if best.is_none() || sides.0 * sides.1 < best.unwrap().0 * best.unwrap().1 - 1e-9 {
            best = Some(sides);
        }
    }
    match best {
        None => (None, None),
        Some(sides) => (Some(sides.0.max(sides.1)), Some(sides.0.min(sides.1))),
    }
}

// py: classifier/feature_register.py::_plane_boundary_points @ 2fb3f49aaf0d
pub fn _plane_boundary_points(context: &_Context<'_>, face_ids: &[i64]) -> Vec<(f64, f64, f64)> {
    let geometry = context.geometry;
    if geometry.shape.is_none() {
        let mut pts: Vec<(f64, f64, f64)> = Vec::new();
        for edge in context.face_edges(face_ids) {
            if let Some(ef) = geometry.edge_features.get(edge as usize) {
                for vertex in &ef.vertex_ids {
                    if let Some(&p) = geometry.vertex_points.get(vertex) {
                        pts.push(p);
                    }
                }
            }
        }
        return pts;
    }
    let shapes = context.face_shapes();
    let mut points: Vec<(f64, f64, f64)> = Vec::new();
    for &face_id in face_ids {
        let Some(face_shape) = shapes.get(face_id as usize) else {
            continue;
        };
        let Ok(mut explorer) = TopExp_Explorer::new(face_shape, TopAbs_EDGE) else {
            continue;
        };
        while explorer.More() {
            let cur = explorer.Current();
            explorer.Next();
            let Ok(cur) = cur else {
                continue;
            };
            let Ok(edge) = topods::Edge(&cur) else {
                continue;
            };
            if BRep_Tool::Degenerated(&edge).unwrap_or(false) {
                continue;
            }
            let Ok(curve) = BRepAdaptor_Curve::new(&edge) else {
                continue;
            };
            let first = curve.FirstParameter();
            let last = curve.LastParameter();
            let count = if curve.GetType() == GeomAbs_Line {
                1
            } else {
                _PLANE_EDGE_SAMPLES
            };
            for step in 0..=count {
                let u = first + (last - first) * (step as f64) / (count as f64);
                if let Ok(point) = curve.Value(u) {
                    points.push((point.X(), point.Y(), point.Z()));
                }
            }
        }
    }
    points
}

// py: classifier/feature_register.py::_convex_hull @ 41b38283e4ea
pub fn _convex_hull(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut unique_set: BTreeSet<(PyFloat, PyFloat)> = BTreeSet::new();
    for &(x, y) in points {
        unique_set.insert((
            PyFloat(_round(Some(x), 9).unwrap_or(0.0)),
            PyFloat(_round(Some(y), 9).unwrap_or(0.0)),
        ));
    }
    let unique: Vec<(f64, f64)> = unique_set.into_iter().map(|(x, y)| (x.0, y.0)).collect();
    if unique.len() < 3 {
        return unique;
    }

    let turn = |origin: (f64, f64), first: (f64, f64), second: (f64, f64)| -> f64 {
        (first.0 - origin.0) * (second.1 - origin.1) - (first.1 - origin.1) * (second.0 - origin.0)
    };

    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &point in &unique {
        while lower.len() >= 2 && turn(lower[lower.len() - 2], lower[lower.len() - 1], point) <= 0.0
        {
            lower.pop();
        }
        lower.push(point);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &point in unique.iter().rev() {
        while upper.len() >= 2 && turn(upper[upper.len() - 2], upper[upper.len() - 1], point) <= 0.0
        {
            upper.pop();
        }
        upper.push(point);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

// ---------------------------------------------------------------------------
// Sheet metal

// py: classifier/feature_register.py::_sheet_features @ 7336a42d15f9
pub fn _sheet_features(
    context: &_Context<'_>,
    analysis: &JsonMap<String, Value>,
    unfold: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let geometry = context.geometry;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let Some(blank) = analysis
        .get("blanks")
        .and_then(Value::as_array)
        .and_then(|a| a.first())
        .and_then(Value::as_object)
    else {
        return rows;
    };
    let (panels, panel_of_face) = _sheet_panels(geometry, blank, unfold);
    let panels_map: BTreeMap<i64, Vec<i64>> = panels.iter().cloned().collect();
    let thickness = blank.get("thickness").cloned().unwrap_or(Value::Null);
    for (panel_id, face_ids) in &panels {
        let face = &geometry.face_features[*panel_id as usize];
        let area = face_ids
            .iter()
            .map(|&fid| geometry.face_features[fid as usize].area)
            .fold(0.0_f64, f64::max);
        let mut nominal = JsonMap::new();
        nominal.insert(
            "area_mm2".to_string(),
            opt_f64_to_val(_round(Some(area), 6)),
        );
        nominal.insert("thickness_mm".to_string(), thickness.clone());
        let mut sizes = JsonMap::new();
        sizes.insert("area".to_string(), Value::from(area));

        let mut row = JsonMap::new();
        row.insert("id".to_string(), Value::String(format!("panel:{panel_id}")));
        row.insert(
            "kind".to_string(),
            Value::String("panel_flatness".to_string()),
        );
        row.insert("face_ids".to_string(), i64_slice_to_val(face_ids));
        row.insert(
            "edge_ids".to_string(),
            i64_slice_to_val(&context.face_edges(face_ids)),
        );
        row.insert("nominal".to_string(), Value::Object(nominal));
        row.insert(
            "signature".to_string(),
            Value::Object(_signature(
                context,
                "panel",
                Some(face.center),
                None,
                None,
                face.oriented_normal.or(face.normal),
                sizes,
            )),
        );
        row.insert(
            "source".to_string(),
            Value::String("classifier.sheet_metal.panels".to_string()),
        );
        rows.push(row);
    }

    if let Some(bends) = blank.get("bends").and_then(Value::as_array) {
        for bend_val in bends {
            let Some(bend) = bend_val.as_object() else {
                continue;
            };
            let Some(bend_id) = bend
                .get("id")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            else {
                continue;
            };
            let mut face_ids: Vec<i64> = bend
                .get("source_face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            face_ids.sort();
            let midpoint = bend
                .get("position")
                .and_then(Value::as_object)
                .and_then(|pos| vec3_from_val(pos.get("midpoint")));
            let angle = bend
                .get("rotation_angle")
                .and_then(Value::as_f64)
                .map(f64::abs);

            let mut nominal = JsonMap::new();
            nominal.insert(
                "bend_angle_deg".to_string(),
                opt_f64_to_val(_round(angle, 6)),
            );
            nominal.insert(
                "inside_angle_deg".to_string(),
                bend.get("inside_angle").cloned().unwrap_or(Value::Null),
            );
            nominal.insert(
                "inside_radius_mm".to_string(),
                bend.get("inside_radius").cloned().unwrap_or(Value::Null),
            );
            nominal.insert(
                "thickness_mm".to_string(),
                bend.get("thickness").cloned().unwrap_or(Value::Null),
            );
            nominal.insert(
                "length_mm".to_string(),
                bend.get("length").cloned().unwrap_or(Value::Null),
            );
            nominal.insert(
                "direction".to_string(),
                bend.get("direction").cloned().unwrap_or(Value::Null),
            );

            let mut sizes = JsonMap::new();
            if let Some(a) = angle {
                sizes.insert("angle_deg".to_string(), Value::from(a));
            }
            if let Some(r) = bend.get("inside_radius") {
                sizes.insert("radius".to_string(), r.clone());
            }
            if let Some(l) = bend.get("length") {
                sizes.insert("length".to_string(), l.clone());
            }

            let mut row = JsonMap::new();
            row.insert("id".to_string(), Value::String(format!("bend:{bend_id}")));
            row.insert("kind".to_string(), Value::String("bend_angle".to_string()));
            row.insert("face_ids".to_string(), i64_slice_to_val(&face_ids));
            row.insert(
                "edge_ids".to_string(),
                i64_slice_to_val(&context.face_edges(&face_ids)),
            );
            row.insert("nominal".to_string(), Value::Object(nominal));
            row.insert(
                "signature".to_string(),
                Value::Object(_signature(
                    context,
                    "bend",
                    midpoint,
                    vec3_from_val(bend.get("axis_direction")),
                    midpoint,
                    None,
                    sizes,
                )),
            );
            row.insert("bend_id".to_string(), Value::String(bend_id.to_string()));
            row.insert(
                "source".to_string(),
                Value::String("classifier.sheet_metal.bends".to_string()),
            );
            rows.push(row);

            for side in ["fixed", "moving"] {
                let panel_key = format!("{side}_panel_id");
                let Some(panel_face) = bend.get(&panel_key).and_then(Value::as_i64) else {
                    continue;
                };
                let panel_id = panel_of_face
                    .get(&panel_face)
                    .copied()
                    .unwrap_or(panel_face);
                let panel_faces = panels_map
                    .get(&panel_id)
                    .cloned()
                    .unwrap_or_else(|| vec![panel_face]);
                let face = &geometry.face_features[panel_face as usize];
                let len_key = format!("flange_length_{side}_mm");
                let length_val = bend.get(&len_key).cloned().unwrap_or(Value::Null);
                let length_f = length_val.as_f64();

                let mut f_nom = JsonMap::new();
                f_nom.insert("flange_length_mm".to_string(), length_val);
                f_nom.insert(
                    "panel_id".to_string(),
                    Value::String(format!("panel:{panel_id}")),
                );
                let mut f_sizes = JsonMap::new();
                if let Some(lf) = length_f {
                    f_sizes.insert("length".to_string(), Value::from(lf));
                }
                f_sizes.insert("side".to_string(), Value::String(side.to_string()));

                let mut f_row = JsonMap::new();
                f_row.insert(
                    "id".to_string(),
                    Value::String(format!("flange:{bend_id}:{side}")),
                );
                f_row.insert(
                    "kind".to_string(),
                    Value::String("flange_length".to_string()),
                );
                f_row.insert("face_ids".to_string(), i64_slice_to_val(&panel_faces));
                f_row.insert(
                    "edge_ids".to_string(),
                    i64_slice_to_val(&context.face_edges(&panel_faces)),
                );
                f_row.insert("nominal".to_string(), Value::Object(f_nom));
                f_row.insert(
                    "signature".to_string(),
                    Value::Object(_signature(
                        context,
                        "flange",
                        Some(face.center),
                        None,
                        None,
                        face.oriented_normal.or(face.normal),
                        f_sizes,
                    )),
                );
                f_row.insert("bend_id".to_string(), Value::String(bend_id.to_string()));
                f_row.insert(
                    "source".to_string(),
                    Value::String("classifier.sheet_metal.bends".to_string()),
                );
                rows.push(f_row);
            }
        }
    }
    rows
}

// py: classifier/feature_register.py::_sheet_panels @ b96464d73540
pub fn _sheet_panels(
    geometry: &StepGeometry,
    blank: &JsonMap<String, Value>,
    unfold: &JsonMap<String, Value>,
) -> (Vec<(i64, Vec<i64>)>, BTreeMap<i64, i64>) {
    let mut parent: BTreeMap<i64, i64> = BTreeMap::new();
    let find = |parent: &mut BTreeMap<i64, i64>, mut value: i64| -> i64 {
        loop {
            let p = *parent.entry(value).or_insert(value);
            if p == value {
                return value;
            }
            let gp = *parent.entry(p).or_insert(p);
            parent.insert(value, gp);
            value = gp;
        }
    };

    if let Some(pairs) = unfold.get("pairs").and_then(Value::as_array) {
        for pair_val in pairs {
            let Some(pair) = pair_val.as_object() else {
                continue;
            };
            if pair.get("kind").and_then(Value::as_str) != Some("plane") {
                continue;
            }
            let (Some(first), Some(second)) = (
                pair.get("first").and_then(Value::as_i64),
                pair.get("second").and_then(Value::as_i64),
            ) else {
                continue;
            };
            let rf = find(&mut parent, first);
            let rs = find(&mut parent, second);
            let (low, high) = if rf <= rs { (rf, rs) } else { (rs, rf) };
            parent.insert(high, low);
        }
    }
    if let Some(panel_rows) = blank.get("panels").and_then(Value::as_array) {
        for panel in panel_rows {
            if let Some(face_id) = panel.get("id").and_then(Value::as_i64) {
                find(&mut parent, face_id);
            }
        }
    }

    let keys: Vec<i64> = parent.keys().copied().collect();
    let mut groups: BTreeMap<i64, Vec<i64>> = BTreeMap::new();
    for face_id in keys {
        if face_id >= 0 && (face_id as usize) < geometry.face_features.len() {
            let root = find(&mut parent, face_id);
            groups.entry(root).or_default().push(face_id);
        }
    }
    let mut panels: Vec<(i64, Vec<i64>)> = groups
        .into_values()
        .map(|mut faces| {
            faces.sort();
            (faces[0], faces)
        })
        .collect();
    panels.sort();
    let mut panel_of_face: BTreeMap<i64, i64> = BTreeMap::new();
    for (panel_id, faces) in &panels {
        for &face_id in faces {
            panel_of_face.insert(face_id, *panel_id);
        }
    }
    (panels, panel_of_face)
}

// ---------------------------------------------------------------------------
// Vector helpers

// py: classifier/feature_register.py::_round @ 1b5248fed789
pub fn _round(value: Option<f64>, digits: i32) -> Option<f64> {
    let v = value?;
    let rounded = py_round(v, digits);
    Some(if rounded == 0.0 { 0.0 } else { rounded })
}

// py: classifier/feature_register.py::_rp @ 8f37c25aab31
pub fn _rp(point: (f64, f64, f64)) -> Vec<Value> {
    vec![
        opt_f64_to_val(_round(Some(point.0), 6)),
        opt_f64_to_val(_round(Some(point.1), 6)),
        opt_f64_to_val(_round(Some(point.2), 6)),
    ]
}

// py: classifier/feature_register.py::_rd @ 10337e0dfeb4
pub fn _rd(direction: (f64, f64, f64)) -> Vec<Value> {
    vec![
        opt_f64_to_val(_round(Some(direction.0), 9)),
        opt_f64_to_val(_round(Some(direction.1), 9)),
        opt_f64_to_val(_round(Some(direction.2), 9)),
    ]
}

// py: classifier/feature_register.py::_dot @ 280e16150e34
pub fn _dot(first: (f64, f64, f64), second: (f64, f64, f64)) -> f64 {
    // The same products in the same order through sum(): the same float as the general form.
    (first.0 * second.0 + first.1 * second.1) + first.2 * second.2
}

// py: classifier/feature_register.py::_sub @ afa085c3df9e
pub fn _sub(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (first.0 - second.0, first.1 - second.1, first.2 - second.2)
}

// py: classifier/feature_register.py::_add @ cd65ed82f0d7
pub fn _add(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (first.0 + second.0, first.1 + second.1, first.2 + second.2)
}

// py: classifier/feature_register.py::_scale @ 608bae53f6c3
pub fn _scale(vector: (f64, f64, f64), factor: f64) -> (f64, f64, f64) {
    (vector.0 * factor, vector.1 * factor, vector.2 * factor)
}

// py: classifier/feature_register.py::_cross @ 937628759970
pub fn _cross(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

// py: classifier/feature_register.py::_unit @ 27382d117385
pub fn _unit(vector: (f64, f64, f64)) -> (f64, f64, f64) {
    let norm = _dot(vector, vector).sqrt();
    if norm <= 1e-15 {
        return vector;
    }
    (vector.0 / norm, vector.1 / norm, vector.2 / norm)
}

// py: classifier/feature_register.py::_canonical @ 397859ce0766
pub fn _canonical(direction: (f64, f64, f64)) -> (f64, f64, f64) {
    for value in [direction.0, direction.1, direction.2] {
        if value.abs() > 1e-9 {
            return if value > 0.0 {
                direction
            } else {
                _scale(direction, -1.0)
            };
        }
    }
    direction
}

// py: classifier/feature_register.py::_project_on_line @ b0dfc78cf52b
pub fn _project_on_line(
    point: Option<(f64, f64, f64)>,
    origin: Option<(f64, f64, f64)>,
    direction: Option<(f64, f64, f64)>,
) -> Option<(f64, f64, f64)> {
    let (Some(p), Some(o), Some(d)) = (point, origin, direction) else {
        return None;
    };
    Some(_add(o, _scale(d, _dot(_sub(p, o), d))))
}

// py: classifier/feature_register.py::_diagonal @ 765341077c7a
pub fn _diagonal(geometry: &StepGeometry) -> Option<f64> {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return None;
    };
    Some(dist3(bmin, bmax))
}
