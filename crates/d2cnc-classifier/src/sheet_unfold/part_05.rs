//! Part 05 of `classifier/sheet_unfold.py` (6 functions).

use super::*;

// py: classifier/sheet_unfold.py::_point_to_segment_distance @ 07b9593fdc23
pub fn _point_to_segment_distance(point: [f64; 2], seg_start: [f64; 2], seg_end: [f64; 2]) -> f64 {
    let (px, py) = (point[0], point[1]);
    let (x1, y1) = (seg_start[0], seg_start[1]);
    let (x2, y2) = (seg_end[0], seg_end[1]);

    let dx = x2 - x1;
    let dy = y2 - y1;
    let seg_len_sq = dx * dx + dy * dy;

    if seg_len_sq < 1e-12 {
        return ((px - x1).powi(2) + (py - y1).powi(2)).sqrt();
    }

    let t = (((px - x1) * dx + (py - y1) * dy) / seg_len_sq).clamp(0.0, 1.0);
    let proj_x = x1 + t * dx;
    let proj_y = y1 + t * dy;

    ((px - proj_x).powi(2) + (py - proj_y).powi(2)).sqrt()
}

// py: classifier/sheet_unfold.py::_unit__2 @ f0f7dc70c7de
pub fn _unit__2(vector: (f64, f64, f64)) -> (f64, f64, f64) {
    let length = _dot(vector, vector).sqrt();
    if length > 1e-12 {
        (vector.0 / length, vector.1 / length, vector.2 / length)
    } else {
        (1.0, 0.0, 0.0)
    }
}

// py: classifier/sheet_unfold.py::_unit2 @ 6315e98d59be
pub fn _unit2(vector: (f64, f64)) -> (f64, f64) {
    let length = sc_py::py_hypot(vector.0, vector.1);
    if length > 1e-12 {
        (vector.0 / length, vector.1 / length)
    } else {
        (1.0, 0.0)
    }
}

// py: classifier/sheet_unfold.py::_add2 @ 84940bef239b
pub fn _add2(first: [f64; 2], second: (f64, f64)) -> [f64; 2] {
    [first[0] + second.0, first[1] + second.1]
}

// py: classifier/sheet_unfold.py::_distance3 @ 88be01436882
pub fn _distance3(first: [f64; 3], second: [f64; 3]) -> f64 {
    ((first[0] - second[0]).powi(2)
        + (first[1] - second[1]).powi(2)
        + (first[2] - second[2]).powi(2))
    .sqrt()
}

// py: classifier/sheet_unfold.py::_scale2 @ 49b2395ed0f0
pub fn _scale2(vector: (f64, f64), scale: f64) -> (f64, f64) {
    (vector.0 * scale, vector.1 * scale)
}
