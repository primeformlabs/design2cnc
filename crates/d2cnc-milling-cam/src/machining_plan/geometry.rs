//! Private shapely helpers of the `machining_plan` port.
//!
//! `math.hypot` is `shared::pymath::py_hypot_n`, and the shapely calls are `shared::shapely` (the GEOS library that
//! shapely loaded), so that the results equal Python.

use crate::shared::prelude::*;
use crate::shared::shapely::{Coord, Geometry};

/// `q[i]` of a coordinate item: a list or a str gives the item at `i` (IndexError past the end), a dict gives
/// KeyError, any other value TypeError.
fn coordinate_item(q: &Value, i: usize) -> ScResult<Value> {
    match q {
        Value::Array(items) => items.get(i).cloned().ok_or_else(|| ScError::index_error("list index out of range")),
        Value::String(text) => text
            .chars()
            .nth(i)
            .map(|c| Value::String(c.to_string()))
            .ok_or_else(|| ScError::index_error("string index out of range")),
        Value::Object(_) => Err(ScError::key_error(i.to_string())),
        Value::Null => Err(ScError::type_error("'NoneType' object is not subscriptable")),
        Value::Bool(_) => Err(ScError::type_error("'bool' object is not subscriptable")),
        Value::Number(n) if n.is_f64() => Err(ScError::type_error("'float' object is not subscriptable")),
        Value::Number(_) => Err(ScError::type_error("'int' object is not subscriptable")),
    }
}

/// `Polygon([(float(q[0]), float(q[1])) for q in points])`. A shell of fewer than 4 coordinates after shapely closes
/// it raises ValueError, as shapely does; a value that is no list is not iterable (TypeError).
pub fn polygon_of(points: &Value) -> ScResult<Geometry> {
    let items = match points {
        Value::Array(items) => items,
        Value::Null => return Err(ScError::type_error("'NoneType' object is not iterable")),
        _ => return Err(ScError::type_error("object is not iterable")),
    };
    let mut shell: Vec<Coord> = Vec::with_capacity(items.len());
    for q in items {
        shell.push((py_float(&coordinate_item(q, 0)?)?, py_float(&coordinate_item(q, 1)?)?));
    }
    if !shell.is_empty() {
        let closed = shell.len() + usize::from(shell.first() != shell.last());
        if closed < 4 {
            return Err(ScError::value_error("A linearring requires at least 4 coordinates."));
        }
    }
    Geometry::polygon(&shell, &[])
}

/// The error kinds that a Python `except (...)` clause catches.
pub fn caught(error: &ScError, kinds: &[&str]) -> bool {
    kinds.contains(&error.py_type())
}
