//! Shared geometry, math, and JSON value helpers for the 3-axis CNC milling CAM engine.

pub mod pymath;
pub mod shapely;
pub mod value;

pub mod prelude {
    pub use super::pymath::*;
    pub use super::shapely;
    pub use super::value::*;
    pub use sc_py::{
        py_ceil, py_float_repr, py_floor, py_floordiv, py_int, py_isclose, py_json_dumps,
        py_json_dumps_canonical, py_max_by_key, py_min_by_key, py_mod, py_range, py_round,
        py_round0, py_sorted, py_sorted_by_key, py_sum_f64, IndexMap, IndexSet, JsonMap, PyFloat,
        ScError, ScResult, Value,
    };
    pub use serde_json::json;
}
