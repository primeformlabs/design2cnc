//! 1:1 Rust port of `backend/app/services/milling_stock.py` (78 lines, 3 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// Stored price dimensions are rounded to three decimal places.
pub const DIMENSION_TOLERANCE_MM: f64 = 0.001;
/// `powder_geometry_nodes.STOCK_FRAME_SCHEMA` (owner A; a local copy, pending-calls-w1.md).
pub const STOCK_FRAME_SCHEMA: i64 = 1;

// py: backend/app/services/milling_stock.py::_positive @ 6381a348569d
pub fn _positive(value: &Value) -> Option<f64> {
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    let value = py_float(value).ok()?;
    if value.is_finite() && value > 0.0 {
        Some(value)
    } else {
        None
    }
}

fn sorted_desc(values: &[f64]) -> Vec<f64> {
    let mut out = values.to_vec();
    out.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
    out
}

// py: backend/app/services/milling_stock.py::envelope_check @ a4a2578f261f
pub fn envelope_check(bbox: &Value, stock: &Value) -> Value {
    let finished: Vec<Option<f64>> = ["width", "height", "depth"].iter().map(|key| _positive(get(bbox, key))).collect();
    let blank: Vec<Option<f64>> = ["length", "width", "height"].iter().map(|key| _positive(get(stock, key))).collect();
    if finished.iter().any(Option::is_none) || blank.iter().any(Option::is_none) {
        return json!({"status": "unknown", "method": "axis_aligned_envelope", "reason": "dimensions_missing"});
    }
    let finished = sorted_desc(&finished.into_iter().flatten().collect::<Vec<_>>());
    let blank = sorted_desc(&blank.into_iter().flatten().collect::<Vec<_>>());
    let fits = finished.iter().zip(&blank).all(|(part, raw)| *part <= raw + DIMENSION_TOLERANCE_MM);
    json!({"status": if fits { "contains_envelope" } else { "envelope_exceeded" },
        "method": "axis_aligned_envelope", "finished_mm": finished, "stock_mm": blank})
}

/// The items of a Python iterable value (a list, or the characters of a string).
fn items(value: &Value) -> ScResult<Vec<Value>> {
    match value {
        Value::Array(items) => Ok(items.clone()),
        Value::String(s) => Ok(s.chars().map(|c| json!(c.to_string())).collect()),
        Value::Object(map) => Ok(map.keys().map(|k| json!(k)).collect()),
        _ => Err(ScError::type_error("object is not iterable")),
    }
}

/// `value[index]` of a list or a string.
fn index(value: &Value, index: usize) -> ScResult<Value> {
    match value {
        Value::Array(items) => items.get(index).cloned().ok_or_else(|| ScError::index_error("list index out of range")),
        Value::String(s) => {
            s.chars().nth(index).map(|c| json!(c.to_string())).ok_or_else(|| ScError::index_error("string index out of range"))
        }
        _ => Err(ScError::type_error("object is not subscriptable")),
    }
}

/// `value[key]` of a dict (KeyError) or another value (TypeError).
fn item<'a>(value: &'a Value, key: &str) -> ScResult<&'a Value> {
    match value {
        Value::Object(map) => map.get(key).ok_or_else(|| ScError::key_error(format!("'{key}'"))),
        _ => Err(ScError::type_error("indices must be integers")),
    }
}

// py: backend/app/services/milling_stock.py::registered_blank_frame @ 5babc49b26dc
pub fn registered_blank_frame(bbox: &Value, stock: &Value) -> Option<Value> {
    let frame = get(bbox, "stock_frame");
    if !is_dict(frame) || !py_eq(get(frame, "schema"), &json!(STOCK_FRAME_SCHEMA)) || !py_eq(get(frame, "units"), &json!("mm")) {
        return None;
    }
    let checked = (|| -> ScResult<Option<(Vec<Vec<f64>>, Vec<f64>, Vec<f64>)>> {
        let mut matrix: Vec<Vec<f64>> = vec![];
        for row in items(item(frame, "assembly_to_stock")?)? {
            let mut values = vec![];
            for value in items(&row)? {
                values.push(py_float(&value)?);
            }
            matrix.push(values);
        }
        let bounds = item(frame, "finished_bounds_mm")?;
        let mut dims = vec![];
        for key in ["width", "height", "depth"] {
            dims.push(py_float(item(bbox, key)?)?);
        }
        let mut raw = vec![];
        for key in ["length", "width", "height"] {
            raw.push(py_float(item(stock, key)?)?);
        }
        let raw = sorted_desc(&raw);
        if matrix.len() != 4 || matrix.iter().any(|row| row.len() != 4) {
            return Ok(None);
        }
        if !matrix.iter().flatten().all(|v| v.is_finite()) || matrix[3] != [0.0, 0.0, 0.0, 1.0] {
            return Ok(None);
        }
        for row in 0..3 {
            if !dims[row].is_finite() || dims[row] <= 0.0 {
                return Ok(None);
            }
            let low = py_float(&index(item(bounds, "min")?, row)?)?;
            let high = py_float(&index(item(bounds, "max")?, row)?)?;
            if !low.is_finite()
                || !high.is_finite()
                || (low + dims[row] / 2.0).abs() > DIMENSION_TOLERANCE_MM
                || (high - dims[row] / 2.0).abs() > DIMENSION_TOLERANCE_MM
            {
                return Ok(None);
            }
            for other in 0..3 {
                // Python `sum` starts at the int 0.
                let dot: f64 = (0..3).map(|axis| matrix[row][axis] * matrix[other][axis]).fold(0.0, |total, value| total + value);
                if (dot - if row == other { 1.0 } else { 0.0 }).abs() > 1e-6 {
                    return Ok(None);
                }
            }
        }
        let determinant: f64 = (0..3)
            .map(|axis| {
                matrix[0][axis]
                    * (matrix[1][(axis + 1) % 3] * matrix[2][(axis + 2) % 3]
                        - matrix[1][(axis + 2) % 3] * matrix[2][(axis + 1) % 3])
            })
            .fold(0.0, |total, value| total + value);
        if (determinant - 1.0).abs() > 1e-6 || !raw.iter().all(|v| v.is_finite() && *v > 0.0) {
            return Ok(None);
        }
        Ok(Some((matrix, dims, raw)))
    })();
    let (matrix, dims, raw) = match checked {
        Ok(Some(found)) => found,
        _ => return None,
    };
    let mut order: Vec<usize> = (0..3).collect();
    order.sort_by(|a, b| PyFloat(dims[*b]).cmp(&PyFloat(dims[*a])));
    let mut rows: Vec<Vec<f64>> = order.iter().map(|axis| matrix[*axis].clone()).collect();
    // An odd axis permutation reverses handedness. Reverse the last centred axis to keep a rotation.
    let inversions = (0..3).flat_map(|l| (l + 1..3).map(move |r| (l, r))).filter(|(l, r)| order[*l] > order[*r]).count();
    if inversions % 2 == 1 {
        rows[2] = rows[2].iter().map(|v| -v).collect();
    }
    rows.push(matrix[3].clone());
    let mut out = as_dict(frame).cloned().unwrap_or_default();
    out.insert("assembly_to_stock".into(), json!(rows));
    out.insert("dimension_axes".into(), json!(order.iter().map(|a| ["x", "y", "z"][*a]).collect::<Vec<_>>()));
    out.insert(
        "finished_bounds_mm".into(),
        json!({"min": order.iter().map(|a| -dims[*a] / 2.0).collect::<Vec<_>>(),
               "max": order.iter().map(|a| dims[*a] / 2.0).collect::<Vec<_>>()}),
    );
    out.insert(
        "stock_bounds_mm".into(),
        json!({"min": raw.iter().map(|v| -v / 2.0).collect::<Vec<_>>(), "max": raw.iter().map(|v| v / 2.0).collect::<Vec<_>>()}),
    );
    Some(Value::Object(out))
}
