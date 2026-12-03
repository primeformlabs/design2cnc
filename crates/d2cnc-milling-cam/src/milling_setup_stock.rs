//! 1:1 Rust port of `backend/app/services/milling_setup_stock.py` (71 lines, 2 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const FACES: [&str; 6] = [">X", "<X", ">Y", "<Y", ">Z", "<Z"];
pub const BAND_TOLERANCE_MM: f64 = 0.05;

fn req<'a>(value: &'a Value, key: &str) -> ScResult<&'a Value> {
    value.get(key).ok_or_else(|| ScError::key_error(format!("'{key}'")))
}

/// `isinstance(value, int)` (a bool is an int): its value.
fn int_value(value: &Value) -> Option<i64> {
    match value {
        Value::Bool(b) => Some(*b as i64),
        Value::Number(n) if n.is_i64() || n.is_u64() => n.as_i64(),
        _ => None,
    }
}

// py: backend/app/services/milling_setup_stock.py::setup_start_box @ 65bab7042726
pub fn setup_start_box(inputs: Option<&Value>, rank: Option<i64>, stock_box: Option<&Value>) -> ScResult<Option<Value>> {
    let inputs = inputs.filter(|v| !v.is_null());
    let raw = match stock_box {
        Some(b) if truthy(b) => Some(b.clone()),
        _ => match inputs {
            Some(i) if truthy(i) && truthy(get(i, "stock_box")) => Some(req(i, "stock_box")?.clone()),
            _ => None,
        },
    };
    let (raw, inputs, rank) = match (raw, inputs, rank) {
        (Some(raw), Some(inputs), Some(rank)) if truthy(inputs) && truthy(get(inputs, "finished_box")) => (raw, inputs, rank),
        (raw, _, _) => return Ok(raw),
    };
    let empty = json!({});
    let own = or(get(inputs, "stock_box"), &empty);
    for axis in ["x", "y", "z"] {
        for side in ["min", "max"] {
            let key = format!("{axis}_{side}");
            let value = match raw.get(&key) {
                None => return Ok(Some(raw)),
                Some(v) => py_float(v)?,
            };
            let other = match own.get(&key) {
                None => f64::INFINITY,
                Some(v) => py_float(v)?,
            };
            if (value - other).abs() > BAND_TOLERANCE_MM {
                return Ok(Some(raw));
            }
        }
    }
    let finished = req(inputs, "finished_box")?.clone();
    let mut b = raw.clone();
    let mut earlier: Vec<Value> = vec![];
    for item in as_list(get(inputs, "machined")) {
        let item_rank = int_value(get(item, "rank"));
        let face = get(item, "face");
        if item_rank.map_or(false, |r| r < rank) && is_str(face) && FACES.contains(&face.as_str().unwrap()) {
            earlier.push(item.clone());
        }
    }
    let mut r#move = |b: &mut Value, face: &str| -> ScResult<()> {
        let axis = face[1..2].to_lowercase();
        let key = format!("{axis}_{}", if face.starts_with('>') { "max" } else { "min" });
        let current = req(b, &key)?.clone();
        let target = req(&finished, &key)?.clone();
        let (c, t) = (py_float(&current)?, py_float(&target)?);
        // Only toward the inside: the finished plane of a face that is already inside the stock.
        let chosen = if face.starts_with('>') {
            if t < c { target } else { current }
        } else if t > c {
            target
        } else {
            current
        };
        b[key.as_str()] = chosen;
        Ok(())
    };
    for item in &earlier {
        if get(item, "band").is_null() {
            r#move(&mut b, &py_str(req(item, "face")?))?;
        }
    }
    let mut bands: IndexMap<String, Vec<(PyFloat, PyFloat)>> = IndexMap::new();
    for item in &earlier {
        let band = get(item, "band");
        if is_dict(band) && py_eq(get(band, "axis"), &json!("z")) && items_if_list(get(band, "range")).len() == 2 {
            let mut values = vec![];
            for value in as_list(req(band, "range")?) {
                values.push(py_float(value)?);
            }
            values.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
            bands.entry(py_str(req(item, "face")?)).or_default().push((PyFloat(values[0]), PyFloat(values[1])));
        }
    }
    for (face, mut ranges) in bands {
        // The bands cover the height of the material that is left (after the Z faces of the earlier setups).
        let mut low = py_float(req(&b, "z_min")?)?;
        let high = py_float(req(&b, "z_max")?)?;
        ranges.sort();
        for (start, end) in ranges {
            if start.0 > low + BAND_TOLERANCE_MM {
                break;
            }
            if end.0 > low {
                low = end.0;
            }
        }
        if low >= high - BAND_TOLERANCE_MM {
            r#move(&mut b, &face)?;
        }
    }
    Ok(Some(b))
}

// py: backend/app/services/milling_setup_stock.py::box_top @ 44a0ed55ee8f
pub fn box_top(b: &Value, axis: &[f64]) -> ScResult<f64> {
    let mut best: Option<f64> = None;
    for a in ["min", "max"] {
        for bb in ["min", "max"] {
            for c in ["min", "max"] {
                let sides = [a, bb, c];
                let mut total = 0.0;
                for ((component, name), side) in axis.iter().zip(["x", "y", "z"]).zip(sides) {
                    total += component * py_float(req(b, &format!("{name}_{side}"))?)?;
                }
                if best.map_or(true, |v| total > v) {
                    best = Some(total);
                }
            }
        }
    }
    Ok(best.unwrap())
}
