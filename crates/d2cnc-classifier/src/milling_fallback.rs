//! Milling fallback evidence and 3-axis prismatic face proof.

use sc_py::{py_round, py_sum_f64, JsonMap, Value};

use crate::debug_log::DebugLog;
use crate::manufacturing::detect_manufacturing_features;
use crate::models::{FaceFeature, StepGeometry, TestResult};
use crate::profile_geometry::line_distance;
use crate::thin_plate::measured_thin_plate;
use crate::unfold_test::{machined_plate_faces, run_unfold_test};

// A cardinal direction: one component is 1 within this (the file axes of the part).
pub const CARDINAL_TOLERANCE: f64 = 1e-6;
// Revolved faces that a 3-axis mill makes along their axis: a hole, a boss, a fillet or a chamfer of them.
pub const AXIAL_SURFACES: [&str; 3] = ["cylinder", "cone", "torus"];
// Round faces on one axis line: the axis-line tolerance of the rolled shell check.
pub const COAXIAL_TOLERANCE_MM: f64 = 1e-4;

pub const FILE_AXES: [(f64, f64, f64); 3] = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)];
// The face directions that make the frames of a part turned in its file (the largest faces first).
pub const MAX_FRAME_DIRECTIONS: usize = 12;
// A measured wall that covers this share of the surface is a sheet with features, not a machined plate: the
// skin coverage of a rolled shell (rolled_shell.py). The 1.5 mm door with a boss (d2o#854) has 0.997; the
// EXV-2 purge ring half (a 4 mm ring with a 1 mm step, 3 mm wall on 0.70 of the surface) is a plate.
pub const SHEET_WALL_COVERAGE: f64 = 0.9;

fn is_axial_surface(surface_type: &str) -> bool {
    AXIAL_SURFACES.contains(&surface_type)
}

// py: classifier/milling_fallback.py::run_milling_check @ 6256dcc0e265
pub fn run_milling_check(
    geometry: &StepGeometry,
    debug: Option<&mut DebugLog>,
    flat_route: bool,
) -> TestResult {
    let bbox_volume = _bbox_volume(geometry);
    let fill_ratio = (geometry.volume.unwrap_or(0.0) / bbox_volume.max(1e-12))
        .max(0.0)
        .min(1.0);
    let dimensions = _dimensions(geometry);
    let minimum_dimension = dimensions
        .iter()
        .copied()
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |m| m.min(v)))
        })
        .unwrap_or(0.0);

    let unfold_details = run_unfold_test(geometry, None).details;
    // Without the flat cut-only route (flat_cut_fallback, #73) a thin plate is milled like any stock.
    let thin_stock = flat_route && measured_thin_plate(geometry, &unfold_details);
    // A plate with an edge that a profile cut cannot make: a web end that follows a bore (d2o#854).
    let plate_faces = machined_plate_faces(geometry, &unfold_details);
    let features = detect_manufacturing_features(geometry, false);

    let internal_cylinders: Vec<&FaceFeature> = features
        .get("holes")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|item| {
                    let idx = item.get("cylindrical_face_id")?.as_i64()? as usize;
                    geometry.face_features.get(idx)
                })
                .collect()
        })
        .unwrap_or_default();
    let recesses: Vec<Value> = features
        .get("pockets")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let through_cutouts: Vec<Value> = features
        .get("through_cutouts")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let blind_recesses_len = recesses.len();
    let sharp_internal_corners = features
        .get("sharp_internal_corners")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let sharp_corner_count = sharp_internal_corners.len();

    let hole_score = ((internal_cylinders.len() as f64) * 0.35).min(0.70);
    let recess_score = ((recesses.len() as f64) * 0.22
        + (blind_recesses_len as f64) * 0.20
        + (through_cutouts.len() as f64) * 0.30
        + (sharp_corner_count as f64) * 0.10)
        .min(0.65);
    let stock_score = (fill_ratio * 0.15).min(0.15);
    let mut evidence_score =
        (hole_score.max(recess_score) + hole_score.min(recess_score) * 0.35 + stock_score)
            .min(0.99);
    let mut has_cut_evidence = blind_recesses_len > 0
        || (!thin_stock
            && (!internal_cylinders.is_empty()
                || !recesses.is_empty()
                || !through_cutouts.is_empty()));

    let mut passed = has_cut_evidence && evidence_score >= 0.62;
    let mut evidence = "positive_internal_cut_evidence";
    if !passed && plate_faces.as_ref().map(|v| !v.is_empty()).unwrap_or(false) {
        // Every face is a skin or an edge wall of the plate: an exact proof of the whole surface,
        // with the same 0.99 cap as the flat profile proof.
        evidence_score = 0.99;
        passed = true;
        has_cut_evidence = true;
        evidence = "machined_plate_edges";
    }

    let sharp_edge_ids: Vec<Value> = sharp_internal_corners
        .iter()
        .filter_map(|item| item.get("edge_id").cloned())
        .collect();
    let mut details = JsonMap::new();
    details.insert(
        "evidence_score".to_string(),
        Value::from(py_round(evidence_score, 6)),
    );
    details.insert(
        "stock_fill_ratio".to_string(),
        Value::from(py_round(fill_ratio, 6)),
    );
    details.insert("thin_stock".to_string(), Value::Bool(thin_stock));
    details.insert(
        "minimum_dimension".to_string(),
        Value::from(py_round(minimum_dimension, 9)),
    );
    details.insert(
        "internal_cylindrical_faces".to_string(),
        Value::Array(
            internal_cylinders
                .iter()
                .map(|face| Value::from(face.index))
                .collect(),
        ),
    );
    details.insert(
        "recessed_planar_features".to_string(),
        Value::Array(recesses),
    );
    details.insert(
        "blind_recess_count".to_string(),
        Value::from(blind_recesses_len as i64),
    );
    details.insert(
        "sharp_internal_corner_edges".to_string(),
        Value::Array(sharp_edge_ids),
    );
    details.insert(
        "through_cutout_count".to_string(),
        Value::from(through_cutouts.len() as i64),
    );
    details.insert(
        "has_positive_cut_evidence".to_string(),
        Value::Bool(has_cut_evidence),
    );
    details.insert(
        "machined_plate_face_ids".to_string(),
        Value::Array(
            plate_faces
                .unwrap_or_default()
                .into_iter()
                .map(Value::from)
                .collect(),
        ),
    );
    details.insert(
        "evidence".to_string(),
        if passed {
            Value::String(evidence.to_string())
        } else {
            Value::Null
        },
    );
    details.insert("hex_bar_axial_bore".to_string(), Value::Null);
    details.insert(
        "method".to_string(),
        Value::String("occ_internal_cut_topology".to_string()),
    );

    if let Some(dbg) = debug {
        let mut extra = JsonMap::new();
        extra.insert("passed".to_string(), Value::Bool(passed));
        for (k, v) in &details {
            extra.insert(k.clone(), v.clone());
        }
        dbg.add(
            "milling_check",
            "Evaluated positive internal cut evidence",
            Some(extra),
        );
    }

    TestResult {
        passed,
        confidence: py_round(evidence_score, 6),
        details,
    }
}

// py: classifier/milling_fallback.py::prismatic_faces @ c2460865d367
pub fn prismatic_faces(
    geometry: &StepGeometry,
    unfold_details: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let empty = JsonMap::new();
    let unfold_details = unfold_details.unwrap_or(&empty);
    if _sheet_wall(geometry, unfold_details) {
        return None;
    }
    let faces = &geometry.face_features;
    let total = py_sum_f64(faces.iter().map(|face| face.area), 0.0);
    if faces.is_empty() || total <= 0.0 {
        return None;
    }
    if faces
        .iter()
        .any(|face| face.surface_type != "plane" && !is_axial_surface(&face.surface_type))
    {
        return None;
    }
    let frame = _frames(faces)
        .into_iter()
        .find(|axes| faces.iter().all(|face| _aligned(face, axes)))?;
    let planar = py_sum_f64(
        faces
            .iter()
            .filter(|face| face.surface_type == "plane")
            .map(|face| face.area),
        0.0,
    );

    let mut proof = JsonMap::new();
    proof.insert("face_count".to_string(), Value::from(faces.len() as i64));
    proof.insert(
        "planar_area_share".to_string(),
        Value::from(py_round(planar / total, 6)),
    );
    proof.insert(
        "frame".to_string(),
        Value::Array(
            frame
                .iter()
                .map(|axis| {
                    Value::Array(vec![
                        Value::from(py_round(axis.0, 9)),
                        Value::from(py_round(axis.1, 9)),
                        Value::from(py_round(axis.2, 9)),
                    ])
                })
                .collect(),
        ),
    );
    proof.insert(
        "frame_source".to_string(),
        Value::String(
            if frame == FILE_AXES {
                "file_axes"
            } else {
                "part_faces"
            }
            .to_string(),
        ),
    );
    proof.insert(
        "turned_body".to_string(),
        _turned_body(faces, planar)
            .map(Value::Object)
            .unwrap_or(Value::Null),
    );
    Some(proof)
}

// py: classifier/milling_fallback.py::_sheet_wall @ 6e0b64da6d6f
pub fn _sheet_wall(geometry: &StepGeometry, unfold_details: &JsonMap<String, Value>) -> bool {
    let has_bends = unfold_details
        .get("bend_pair_count")
        .and_then(Value::as_i64)
        .unwrap_or(0)
        != 0;
    let has_outside = unfold_details
        .get("bend_tolerance")
        .and_then(Value::as_object)
        .and_then(|bt| bt.get("outside_tolerance"))
        .and_then(Value::as_array)
        .map(|a| !a.is_empty())
        .unwrap_or(false);
    if has_bends || has_outside {
        return true;
    }
    let thickness = unfold_details
        .get("dominant_thickness")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let coverage = unfold_details
        .get("thickness_coverage")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    if thickness == 0.0 || coverage < SHEET_WALL_COVERAGE {
        return false;
    }
    let sides = if geometry.bounds_min.is_some() {
        _dimensions(geometry)
    } else {
        Vec::new()
    };
    // Without a box the wall is taken as a sheet wall.
    if sides.is_empty() {
        return true;
    }
    let min_side = sides.into_iter().fold(f64::INFINITY, f64::min);
    thickness < min_side - CARDINAL_TOLERANCE
}

// py: classifier/milling_fallback.py::_direction @ 6b6e804ecd49
pub fn _direction(face: &FaceFeature) -> Option<(f64, f64, f64)> {
    if face.surface_type == "plane" {
        face.normal
    } else {
        face.axis_direction
    }
}

// py: classifier/milling_fallback.py::_frames @ 9fd0cb824bcd
pub fn _frames(faces: &[FaceFeature]) -> Vec<[(f64, f64, f64); 3]> {
    let mut frames: Vec<[(f64, f64, f64); 3]> = vec![FILE_AXES];
    let mut sorted_faces: Vec<&FaceFeature> = faces.iter().collect();
    sorted_faces.sort_by(|a, b| (-a.area).total_cmp(&(-b.area)));
    let mut directions: Vec<(f64, f64, f64)> = Vec::new();
    for face in sorted_faces {
        let Some(value) = _direction(face) else {
            continue;
        };
        let unit_dir = _normalize(value);
        if !directions
            .iter()
            .any(|&other| (_dot(unit_dir, other).abs() - 1.0).abs() <= CARDINAL_TOLERANCE)
        {
            directions.push(unit_dir);
        }
        if directions.len() >= MAX_FRAME_DIRECTIONS {
            break;
        }
    }
    for (index, &first) in directions.iter().enumerate() {
        for &second in &directions[index + 1..] {
            if _dot(first, second).abs() <= CARDINAL_TOLERANCE {
                frames.push([first, second, _normalize(_cross(first, second))]);
            }
        }
    }
    frames
}

// py: classifier/milling_fallback.py::_aligned @ 6b3e35babc2b
pub fn _aligned(face: &FaceFeature, axes: &[(f64, f64, f64); 3]) -> bool {
    let Some(value) = _direction(face) else {
        return false;
    };
    let unit_dir = _normalize(value);
    if face.surface_type == "plane" {
        axes.iter()
            .any(|&axis| _dot(unit_dir, axis).abs() <= CARDINAL_TOLERANCE)
    } else {
        axes.iter()
            .any(|&axis| (_dot(unit_dir, axis).abs() - 1.0).abs() <= CARDINAL_TOLERANCE)
    }
}

// py: classifier/milling_fallback.py::_turned_body @ 67f07b3c1765
pub fn _turned_body(faces: &[FaceFeature], planar: f64) -> Option<JsonMap<String, Value>> {
    let rounds: Vec<&FaceFeature> = faces
        .iter()
        .filter(|face| is_axial_surface(&face.surface_type))
        .collect();
    let round_area = py_sum_f64(rounds.iter().map(|face| face.area), 0.0);
    if rounds.is_empty() || round_area <= planar {
        return None;
    }
    let first = rounds[0];
    let first_origin = first.axis_origin?;
    let axis = _normalize(first.axis_direction?);
    for face in &rounds {
        let f_origin = face.axis_origin?;
        let f_dir = _normalize(face.axis_direction?);
        if (_dot(f_dir, axis).abs() - 1.0).abs() > CARDINAL_TOLERANCE {
            return None;
        }
        if line_distance(f_origin, first_origin, axis) > COAXIAL_TOLERANCE_MM {
            return None;
        }
    }
    // The angular span is measured on cylinders only (the loader stores a torus radius in it).
    let spans: Vec<f64> = rounds
        .iter()
        .filter_map(|face| {
            if face.surface_type == "cylinder" {
                face.angular_span.filter(|&s| s != 0.0)
            } else {
                None
            }
        })
        .collect();
    let max_span = spans.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if spans.is_empty() || max_span <= std::f64::consts::PI + CARDINAL_TOLERANCE {
        return None;
    }
    let flats: Vec<i64> = faces
        .iter()
        .filter_map(|face| {
            if face.surface_type == "plane" {
                let n = _normalize(face.normal?);
                if (_dot(n, axis).abs() - 1.0).abs() > CARDINAL_TOLERANCE {
                    return Some(face.index);
                }
            }
            None
        })
        .collect();

    let mut out = JsonMap::new();
    out.insert(
        "axis_direction".to_string(),
        Value::Array(vec![
            Value::from(py_round(axis.0, 9)),
            Value::from(py_round(axis.1, 9)),
            Value::from(py_round(axis.2, 9)),
        ]),
    );
    out.insert(
        "axis_origin".to_string(),
        Value::Array(vec![
            Value::from(py_round(first_origin.0, 6)),
            Value::from(py_round(first_origin.1, 6)),
            Value::from(py_round(first_origin.2, 6)),
        ]),
    );
    out.insert(
        "round_face_ids".to_string(),
        Value::Array(rounds.iter().map(|f| Value::from(f.index)).collect()),
    );
    out.insert(
        "flat_face_ids".to_string(),
        Value::Array(flats.into_iter().map(Value::from).collect()),
    );
    Some(out)
}

// py: classifier/milling_fallback.py::_azimuth @ 7b8fdc2f8827
pub fn _azimuth(normal: (f64, f64, f64), axis: (f64, f64, f64)) -> f64 {
    // Build an orthonormal frame around axis and measure planar angle of the normal.
    let ref_vec = if axis.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let x_axis = _normalize(_cross(axis, ref_vec));
    let y_axis = _normalize(_cross(axis, x_axis));
    _dot(normal, y_axis)
        .atan2(_dot(normal, x_axis))
        .rem_euclid(2.0 * std::f64::consts::PI)
}

// py: classifier/milling_fallback.py::_normalize @ 67d70ed93d4a
pub fn _normalize(vector: (f64, f64, f64)) -> (f64, f64, f64) {
    let raw = (vector.0 * vector.0 + vector.1 * vector.1 + vector.2 * vector.2).sqrt();
    let length = if raw == 0.0 { 1.0 } else { raw };
    (vector.0 / length, vector.1 / length, vector.2 / length)
}

// py: classifier/milling_fallback.py::_cross @ 4cfcaca2310d
pub fn _cross(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

// py: classifier/milling_fallback.py::_dot @ 5671ae02c5b7
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: classifier/milling_fallback.py::_bbox_volume @ 42b7c1069c2e
pub fn _bbox_volume(geometry: &StepGeometry) -> f64 {
    _dimensions(geometry).into_iter().product()
}

// py: classifier/milling_fallback.py::_dimensions @ dee1704c41df
pub fn _dimensions(geometry: &StepGeometry) -> Vec<f64> {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return Vec::new();
    };
    vec![
        (bmax.0 - bmin.0).max(0.0),
        (bmax.1 - bmin.1).max(0.0),
        (bmax.2 - bmin.2).max(0.0),
    ]
}
