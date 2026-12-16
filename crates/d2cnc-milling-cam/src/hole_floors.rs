//! 1:1 Rust port of `backend/app/services/hole_floors.py` (76 lines, 5 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The flat floors of holes (d2o#1350): a floor plane has its normal along the hole axis, lies at one end of the
//! hole wall, and its box across the axis is the hole diameter, centred on the hole axis.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const TOLERANCE_MM: f64 = 0.05;

// py: backend/app/services/hole_floors.py::_number @ d7b9ce73ef50
// py-suspect-ok
pub fn _number(value: &Value) -> Option<f64> {
    py_float(value).ok()
}

// py: backend/app/services/hole_floors.py::_axis_letter @ 7195a7b2d1a1
pub fn _axis_letter(value: &Value) -> Option<String> {
    if !is_dict(value) {
        return None;
    }
    let vector: Vec<f64> = ["x", "y", "z"].iter().map(|key| or_num(_number(get(value, key)), Some(0.0)).unwrap()).collect();
    let length = py_sum_f64(vector.iter().map(|item| item * item), 0.0).powf(0.5);
    if length <= 0.0 {
        return None;
    }
    (0..3).find(|index| vector[*index].abs() / length >= 1.0 - 1e-6).map(|index| ["x", "y", "z"][index].to_string())
}

fn _vec3(value: &Value) -> Option<[f64; 3]> {
    if !is_dict(value) {
        return None;
    }
    let x = _number(get(value, "x"))?;
    let y = _number(get(value, "y"))?;
    let z = _number(get(value, "z"))?;
    if x.is_finite() && y.is_finite() && z.is_finite() {
        Some([x, y, z])
    } else {
        None
    }
}

fn _unit_vec3(value: &Value) -> Option<[f64; 3]> {
    let v = _vec3(value)?;
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len > 1e-6 && len.is_finite() {
        Some([v[0] / len, v[1] / len, v[2] / len])
    } else {
        None
    }
}

/// Flat counterbore floors and internal step shoulders belonging to a non-cardinal (angled) hole.
/// Each matched plane is perpendicular to the angled hole axis, bounded within the hole's cylinder
/// bbox and radius, and no larger than the hole cross-section.
pub fn angled_hole_floor_faces(faces: &[Value], hole: &Value) -> Vec<String> {
    let Some(axis) = _unit_vec3(get(hole, "axis")) else {
        return Vec::new();
    };
    let Some(diameter) = _number(get(hole, "diameter")).filter(|d| *d > 0.0 && d.is_finite()) else {
        return Vec::new();
    };
    let Some(origin) = _vec3(get(hole, "center")) else {
        return Vec::new();
    };
    let source = get(hole, "source_face_ids");
    let fallback = [get(hole, "face_id").clone()];
    let wall_ids: &[Value] = if truthy(source) { as_list(source) } else { &fallback };
    let walls: IndexSet<String> = wall_ids.iter().filter(|face_id| truthy(face_id)).map(py_str).collect();
    let mut union_min = [f64::INFINITY; 3];
    let mut union_max = [f64::NEG_INFINITY; 3];
    let mut has_box = false;
    for face in faces {
        if !is_dict(face) || !walls.contains(&py_str(get(face, "id"))) {
            continue;
        }
        let bbox = get(face, "bbox");
        if !is_dict(bbox) {
            continue;
        }
        let mins = [_number(get(bbox, "x_min")), _number(get(bbox, "y_min")), _number(get(bbox, "z_min"))];
        let maxs = [_number(get(bbox, "x_max")), _number(get(bbox, "y_max")), _number(get(bbox, "z_max"))];
        if mins.iter().all(Option::is_some) && maxs.iter().all(Option::is_some) {
            for i in 0..3 {
                union_min[i] = union_min[i].min(mins[i].unwrap());
                union_max[i] = union_max[i].max(maxs[i].unwrap());
            }
            has_box = true;
        }
    }
    if !has_box {
        return Vec::new();
    }
    let radius = diameter / 2.0;
    let max_area = std::f64::consts::PI * radius * radius * 1.05;
    let mut found = Vec::new();
    for face in faces {
        if !is_dict(face) || get_str(face, "type") != Some("plane") {
            continue;
        }
        let fid = py_str(get(face, "id"));
        if fid.is_empty() || walls.contains(&fid) {
            continue;
        }
        let normal = _unit_vec3(get(face, "normal")).or_else(|| _unit_vec3(get(face, "outward_normal")));
        let Some(normal) = normal else { continue };
        let dot = (normal[0] * axis[0] + normal[1] * axis[1] + normal[2] * axis[2]).abs();
        if dot < 0.999 {
            continue;
        }
        if let Some(area) = _number(get(face, "area")) {
            if area > max_area {
                continue;
            }
        }
        let bbox = get(face, "bbox");
        if !is_dict(bbox) {
            continue;
        }
        let mins = [_number(get(bbox, "x_min")), _number(get(bbox, "y_min")), _number(get(bbox, "z_min"))];
        let maxs = [_number(get(bbox, "x_max")), _number(get(bbox, "y_max")), _number(get(bbox, "z_max"))];
        if mins.iter().any(Option::is_none) || maxs.iter().any(Option::is_none) {
            continue;
        }
        let mut inside_box = true;
        for i in 0..3 {
            if mins[i].unwrap() < union_min[i] - TOLERANCE_MM || maxs[i].unwrap() > union_max[i] + TOLERANCE_MM {
                inside_box = false;
                break;
            }
        }
        if !inside_box {
            continue;
        }
        let center = _vec3(get(face, "center")).unwrap_or([
            (mins[0].unwrap() + maxs[0].unwrap()) * 0.5,
            (mins[1].unwrap() + maxs[1].unwrap()) * 0.5,
            (mins[2].unwrap() + maxs[2].unwrap()) * 0.5,
        ]);
        let rel = [center[0] - origin[0], center[1] - origin[1], center[2] - origin[2]];
        let along = rel[0] * axis[0] + rel[1] * axis[1] + rel[2] * axis[2];
        let perp_sq = (rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2] - along * along).max(0.0);
        if perp_sq.sqrt() > radius + TOLERANCE_MM {
            continue;
        }
        found.push(fid);
    }
    found
}

// py: backend/app/services/hole_floors.py::hole_floor_faces @ f61e9486427a
pub fn hole_floor_faces(faces: &[Value], hole: &Value) -> Vec<String> {
    let axis = _axis_letter(get(hole, "axis"));
    if axis.is_none() {
        return angled_hole_floor_faces(faces, hole);
    }
    let diameter = _number(get(hole, "diameter"));
    let centre = if is_dict(get(hole, "center")) { Some(get(hole, "center")) } else { None };
    let source = get(hole, "source_face_ids");
    let fallback = [get(hole, "face_id").clone()];
    let wall_ids: &[Value] = if truthy(source) { as_list(source) } else { &fallback };
    let walls: IndexSet<String> = wall_ids.iter().filter(|face_id| truthy(face_id)).map(py_str).collect();
    let boxes: Vec<&Value> = faces
        .iter()
        .filter(|face| is_dict(face) && walls.contains(&py_str(get(face, "id"))) && is_dict(get(face, "bbox")))
        .map(|face| get(face, "bbox"))
        .collect();
    let (axis, diameter, centre) = match (axis, diameter, centre) {
        (Some(axis), Some(diameter), Some(centre)) if diameter != 0.0 && !boxes.is_empty() => (axis, diameter, centre),
        _ => return Vec::new(),
    };
    let ends: Vec<f64> = boxes
        .iter()
        .flat_map(|bbox| [_number(get(bbox, &format!("{axis}_min"))), _number(get(bbox, &format!("{axis}_max")))])
        .flatten()
        .collect();
    let across: Vec<&str> = ["x", "y", "z"].into_iter().filter(|key| *key != axis).collect();
    let mut found = Vec::new();
    for face in faces {
        if !is_dict(face)
            || get_str(face, "type") != Some("plane")
            || get_str(face, "axis") != Some(axis.as_str())
            || walls.contains(&py_str(get(face, "id")))
        {
            continue;
        }
        let coordinate = _number(get(face, "coordinate"));
        let empty = json!({});
        let bbox = or(get(face, "bbox"), &empty);
        let coordinate = match coordinate {
            Some(c) if ends.iter().any(|end| (c - end).abs() <= TOLERANCE_MM) => c,
            _ => continue,
        };
        let radius = diameter / 2.0;
        let max_area = std::f64::consts::PI * radius * radius * 1.05;
        let mut fits = _number(get(face, "area")).map_or(true, |area| area <= max_area);
        if fits {
            for key in &across {
                let low = _number(get(bbox, &format!("{key}_min")));
                let high = _number(get(bbox, &format!("{key}_max")));
                let middle = _number(get(centre, key));
                match (low, high, middle) {
                    (Some(low), Some(high), Some(middle))
                        if low >= middle - radius - TOLERANCE_MM
                            && high <= middle + radius + TOLERANCE_MM => {}
                    _ => {
                        fits = false;
                        break;
                    }
                }
            }
        }
        if fits {
            found.push(py_str(get(face, "id")));
        }
    }
    found
}

// py: backend/app/services/hole_floors.py::floor_kind @ 7f66c3f123d9
pub fn floor_kind(faces: &[Value], floor_ids: &[String], diameter: f64) -> String {
    let disc = 3.141592653589793 * diameter * diameter / 4.0;
    let areas: Vec<Option<f64>> = faces
        .iter()
        .filter(|face| is_dict(face) && floor_ids.contains(&py_str(get(face, "id"))))
        .map(|face| _number(get(face, "area")))
        .collect();
    if areas.iter().any(|area| matches!(area, Some(a) if *a < disc * 0.9)) {
        "counterbore".into()
    } else {
        "flat_bottom".into()
    }
}

// py: backend/app/services/hole_floors.py::all_hole_floors @ 49b45534cc5d
pub fn all_hole_floors(faces: &[Value], holes: &[Value]) -> IndexSet<String> {
    holes.iter().filter(|hole| is_dict(hole)).flat_map(|hole| hole_floor_faces(faces, hole)).collect()
}
