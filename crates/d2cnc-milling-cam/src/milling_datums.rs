//! 1:1 Rust port of `backend/app/services/milling_datums.py` (71 lines, 3 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// The least band that the vise jaws grip (mm).
pub const VISE_GRIP_MM: f64 = 6.0;
pub const GRIP_OVERLAP_MM: f64 = 0.5;

fn pmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
fn pmax(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

// py: backend/app/services/milling_datums.py::grip_bottom_stock @ cda32dd37780
pub fn grip_bottom_stock(part_height: f64, allowance: f64) -> Option<f64> {
    if part_height < VISE_GRIP_MM - 1e-6 {
        return None;
    }
    let needed = pmin(VISE_GRIP_MM + GRIP_OVERLAP_MM, 2.0 * VISE_GRIP_MM + GRIP_OVERLAP_MM - part_height);
    Some(py_round(pmax(allowance, needed), 4))
}

// py: backend/app/services/milling_datums.py::grip_outline_depths @ cdeaa2f6e310
pub fn grip_outline_depths(
    part_height: f64,
    bottom: f64,
    top: Option<f64>,
    band: Option<f64>,
    reach: Option<f64>,
) -> Option<(f64, f64)> {
    let top = top.unwrap_or(0.0);
    let band = band.unwrap_or(VISE_GRIP_MM);
    let held = part_height + bottom;
    let mut first = pmin(held - band, part_height + GRIP_OVERLAP_MM);
    if let Some(reach) = reach {
        first = pmin(first, reach);
    }
    if first >= part_height - 1e-6 {
        return Some((py_round(first, 4), 0.0));
    }
    let second = part_height - first + GRIP_OVERLAP_MM;
    if top + first - GRIP_OVERLAP_MM < band - 1e-6 || reach.map_or(false, |r| second > r + 1e-6) {
        return None;
    }
    Some((py_round(first, 4), py_round(second, 4)))
}

/// A Python number: its value and whether it is an int.
#[derive(Clone, Copy, Debug)]
struct N {
    v: f64,
    int: bool,
}

impl N {
    fn of(value: &Value) -> ScResult<N> {
        match value {
            Value::Bool(b) => Ok(N { v: *b as i64 as f64, int: true }),
            Value::Number(n) => Ok(N { v: n.as_f64().unwrap_or(0.0), int: n.is_i64() || n.is_u64() }),
            _ => Err(ScError::type_error("unsupported operand type(s)")),
        }
    }
    fn float(v: f64) -> N {
        N { v, int: false }
    }
    fn int(v: i64) -> N {
        N { v: v as f64, int: true }
    }
    fn sub(self, o: N) -> N {
        N { v: self.v - o.v, int: self.int && o.int }
    }
    fn add(self, o: N) -> N {
        N { v: self.v + o.v, int: self.int && o.int }
    }
    fn neg(self) -> N {
        N { v: -self.v, int: self.int }
    }
    fn half(self) -> N {
        N::float(self.v / 2.0)
    }
    /// `max(self, o)`: the first one unless the second is larger.
    fn max(self, o: N) -> N {
        if o.v > self.v {
            o
        } else {
            self
        }
    }
    /// `min(self, o)`: the first one unless the second is smaller.
    fn min(self, o: N) -> N {
        if o.v < self.v {
            o
        } else {
            self
        }
    }
    fn value(self) -> Value {
        if self.int {
            json!(self.v as i64)
        } else {
            num_f(self.v)
        }
    }
}

fn req<'a>(value: &'a Value, key: &str) -> ScResult<&'a Value> {
    value.get(key).ok_or_else(|| ScError::key_error(format!("'{key}'")))
}

// py: backend/app/services/milling_datums.py::milling_stock_datums @ e955c15c8ea8
pub fn milling_stock_datums(stock: &Value, finished: &Value, faced: Option<&str>, top: Option<&Value>) -> ScResult<Value> {
    let faced = faced.unwrap_or("both");
    for key in ["length", "width", "height"] {
        let value = get(stock, key);
        let number = match value {
            Value::Number(n) => n.as_f64().unwrap_or(f64::NAN),
            _ => f64::NAN,
        };
        if !number.is_finite() || number <= 0.0 {
            return Err(ScError::value_error(format!("The saved stock {key} must be positive and finite.")));
        }
        if number < N::of(req(finished, key)?)?.v - 1e-6 {
            return Err(ScError::value_error(format!(
                "The saved stock {key} is smaller than the finished part. Correct the stock dimensions."
            )));
        }
    }
    if !["both", ">Z", "<Z"].contains(&faced) {
        return Err(ScError::value_error("The stock datums need the faced Z side: both, >Z or <Z."));
    }
    let height = N::of(req(finished, "height")?)?;
    let excess = N::int(0).max(N::of(req(stock, "height")?)?.sub(height));
    // ``top``: the stock faced from the top when both Z faces are faced (the grip stock stays under the part).
    let top = match top.filter(|t| !t.is_null()) {
        Some(t) if faced == "both" => N::float(pmax(py_float(t)?, 0.0)).min(excess),
        _ => {
            if faced == "both" {
                excess.half()
            } else if faced == ">Z" {
                excess
            } else {
                N::int(0)
            }
        }
    };
    let bottom = excess.sub(top);
    Ok(json!({
        "stock_top_mm": height.half().add(top).value(), "stock_bottom_mm": height.half().neg().sub(bottom).value(),
        "part_top_mm": height.half().value(), "part_bottom_mm": height.neg().half().value(),
        "top_cleanup_depth_mm": top.value(), "bottom_cleanup_depth_mm": bottom.value(),
        "stock_center_offset_mm": top.sub(bottom).half().value(), "faced": faced,
        "stock_frame": "part_centered_mm",
    }))
}
