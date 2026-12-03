//! 1:1 Rust port of `backend/app/services/cnc_stock.py` (412 lines, 15 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! `set_planning_engine` keeps the price engine's stock blank function (`PricingEngine._cnc_stock_blank`, which stays
//! Python) as a closure: Python gives it to Rust. `catalog_snapshot` works on the catalog as a dict.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::cell::RefCell;
use std::sync::{Arc, RwLock};

pub const CNC_PROCESSES: &[&str] = &["cnc_milling", "cnc_turning"];
pub const PLATE_FORMS: &[&str] = &["sheet", "plate"];
pub const ROUNDED_TO_STOCK_SIZE: &str = "stock_size";
pub const ROUNDED_TO_STANDARD_SIZE: &str = "standard_stock_size";
pub const ROUNDED_TO_NEXT_BAND: &str = "next_thicker_band";
pub const NOT_ROUNDED: &str = "none";
const _EXPLICIT_KEYS: &[&str] = &["suggested_blank_mm", "blank_size_mm", "stock_size_mm", "stock", "stock_plan", "material_prep"];
/// `cost_pricing.SHEET_PROCESSES` (private copy: not in the Rust scope).
const SHEET_PROCESSES: &[&str] = &["laser_cutting", "sheet_metal", "bending", "plasma", "waterjet"];
/// `customer_offering.FACTORY_UNAVAILABLE_ATTR`.
const FACTORY_UNAVAILABLE_ATTR: &str = "_factory_unavailable";
const _CATALOG_ITEM_FIELDS: &[&str] = &[
    "id", "category", "parent_key", "key", "display_name", "customer_label", "description", "is_enabled", "sort_order",
    "offering_metadata",
];

/// `engine._cnc_stock_blank(cfg, bbox, process)` of the price engine (Python): the blank dict, None, or the error
/// that Python raised.
pub type CncStockBlankFn = Arc<dyn Fn(&Value, &Value, &str) -> ScResult<Option<Value>> + Send + Sync>;

/// The global `_planning_engine`: the stock blank function of the price engine of the last planning cutters.
static _PLANNING_ENGINE: RwLock<Option<CncStockBlankFn>> = RwLock::new(None);

fn req<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|m| m.get(key)).ok_or_else(|| ScError::key_error(format!("'{key}'")))
}

fn req_float(d: &Value, key: &str) -> ScResult<f64> {
    py_float(req(d, key)?)
}

fn r(x: f64, n: i32) -> Value {
    num_f(py_round(x, n))
}

fn set(map: &mut Value, key: &str, value: Value) {
    if let Value::Object(m) = map {
        m.insert(key.to_string(), value);
    }
}

fn sort_desc(values: &mut Vec<f64>) {
    // Python sorted(reverse=True) is stable; equal floats print the same.
    values.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
}

/// `hex_stock._positive` (private copy).
fn hex_positive(value: &Value) -> Option<f64> {
    if value.is_boolean() || value.is_null() || value.as_str() == Some("") {
        return None;
    }
    py_float(value).ok().filter(|n| n.is_finite() && *n > 0.0)
}

/// `hex_stock.clean_hex_stock_sizes` (private copy).
pub fn clean_hex_stock_sizes(value: &Value) -> ScResult<Vec<f64>> {
    if value.is_null() || value.as_str() == Some("") || items_if_list(value).is_empty() && is_list(value) {
        return Ok(vec![]);
    }
    let items: Vec<Value> = match value {
        Value::String(s) => s
            .replace(';', ",")
            .split(',')
            .map(|part| part.trim())
            .filter(|part| !part.is_empty())
            .map(|part| Value::String(part.to_string()))
            .collect(),
        Value::Array(list) => list.clone(),
        _ => return Err(ScError::value_error("Hex stock sizes must be a list of across-flats dimensions in mm.")),
    };
    let sizes: Vec<Option<f64>> = items.iter().map(hex_positive).collect();
    if sizes.iter().any(Option::is_none) {
        return Err(ScError::value_error("Hex stock sizes must contain only finite positive across-flats dimensions."));
    }
    let mut out: Vec<f64> = vec![];
    for size in sizes.into_iter().flatten() {
        if !out.contains(&size) {
            out.push(size);
        }
    }
    out.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    Ok(out)
}

/// `hex_stock.valid_hex_stock` (private copy).
pub fn valid_hex_stock(stock: &Value) -> bool {
    let across = hex_positive(get(stock, "across_flats_mm"));
    let length = hex_positive(get(stock, "length_mm"));
    let diameter = hex_positive(get(stock, "diameter_mm"));
    match (across, length, diameter) {
        (Some(a), Some(_), Some(d)) => get_str(stock, "form") == Some("hex_bar") && (d - 2.0 * a / 3f64.sqrt()).abs() <= 1e-5,
        _ => false,
    }
}

/// `hex_stock.section_area_mm2` (private copy).
fn section_area_mm2(across_flats_mm: f64) -> ScResult<f64> {
    let across = hex_positive(&num_f(across_flats_mm))
        .ok_or_else(|| ScError::value_error("Hex stock requires a finite positive across-flats dimension."))?;
    Ok(3f64.sqrt() / 2.0 * (across * across))
}

/// `plate_blank.blank_text` (private copy).
fn blank_text(diameter_mm: f64, thickness_mm: f64) -> String {
    format!(
        "Round blank Ø{} mm cut from {} mm {}",
        fmt_g(py_round(diameter_mm, 1)),
        fmt_g(py_round(thickness_mm, 2)),
        crate::stock_forms::flat_stock_word(&num_f(thickness_mm), false)
    )
}

// py: backend/app/services/cnc_stock.py::default_allowance_mm @ 614664e8831a
pub fn default_allowance_mm() -> f64 {
    // py-suspect-ok
    crate::machining_plan::CNC_STOCK_ALLOWANCE_MM
}

// py: backend/app/services/cnc_stock.py::_number @ 998bfdf634d8
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_boolean() || value.is_null() || value.as_str() == Some("") {
        return None;
    }
    py_float(value).ok().filter(|v| v.is_finite())
}

// py: backend/app/services/cnc_stock.py::requires_material_thickness @ f070367e968f
/// Solid CNC stock uses a three-dimensional blank, not a sheet thickness input. Tube stock still needs its wall
/// thickness. An undecided route does not imply sheet stock.
pub fn requires_material_thickness(cfg: &Value) -> bool {
    // py-suspect-ok
    let process = py_str(or(get(cfg, "process"), &json!("")));
    let form = py_str(or(get(cfg, "form_factor"), &json!(""))).trim().to_lowercase();
    SHEET_PROCESSES.contains(&process.as_str()) || process == "tube" || form == "tube"
}

// py: backend/app/services/cnc_stock.py::material_thickness_mm @ 998892e01eb3
/// The configured positive thickness, with the tube wall field taking precedence.
pub fn material_thickness_mm(cfg: &Value) -> Option<f64> {
    let tube = get_str(cfg, "process") == Some("tube")
        || py_str(or(get(cfg, "form_factor"), &json!(""))).to_lowercase() == "tube";
    let values: Vec<&Value> =
        if tube { vec![get(cfg, "tube_wall_thickness"), get(cfg, "thickness")] } else { vec![get(cfg, "thickness")] };
    for value in values {
        if let Some(number) = _number(value) {
            if number > 0.0 {
                return Some(number);
            }
        }
    }
    None
}

// py: backend/app/services/cnc_stock.py::clean_stock_sizes @ 2520c4e9de8d
/// Validated, sorted, de-duplicated stock sizes in mm. Raises ValueError on a bad entry.
pub fn clean_stock_sizes(value: &Value) -> ScResult<Vec<f64>> {
    if value.is_null() || value.as_str() == Some("") || (is_list(value) && items_if_list(value).is_empty()) {
        return Ok(vec![]);
    }
    let entries: Vec<Value> = match value {
        Value::String(s) => s
            .replace(';', ",")
            .split(',')
            .filter(|part| !part.trim().is_empty())
            .map(|part| Value::String(part.to_string()))
            .collect(),
        Value::Array(list) => list.clone(),
        _ => return Err(ScError::value_error("Stock sizes must be a list of sizes in mm, e.g. 10, 12, 16, 20, 25")),
    };
    let mut sizes: Vec<f64> = vec![];
    for entry in &entries {
        let number = match entry {
            Value::String(s) => _number(&Value::String(s.trim().to_string())),
            other => _number(other),
        };
        match number {
            Some(n) if !(n <= 0.0) => {
                let rounded = py_round(n, 3);
                if !sizes.contains(&rounded) {
                    sizes.push(rounded);
                }
            }
            _ => return Err(ScError::value_error(format!("Stock size {} is not a positive number of mm", py_repr(entry)))),
        }
    }
    sizes.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    Ok(sizes)
}

// py: backend/app/services/cnc_stock.py::_stock_sizes @ 5b6380ba57b4
pub fn _stock_sizes(rate_info: &Value) -> Vec<f64> {
    // py-suspect-ok
    clean_stock_sizes(get(rate_info, "stock_sizes_mm")).unwrap_or_default()
}

/// Validated positive cut-size rounding step in mm (`0 < step <= 100`), or `None` when omitted/null.
pub fn clean_cut_size_round_mm(value: &Value) -> Option<f64> {
    _number(value).filter(|step| *step > 0.0 && *step <= 100.0)
}

/// Round a flat-stock cut length or width UP to the nearest multiple of `step_mm`.
/// Uses a `1e-6` floating tolerance so exact multiples (e.g. `125.0` at `5.0` mm) stay unchanged.
pub fn round_up_cut_size(size_mm: f64, step_mm: f64) -> f64 {
    if !size_mm.is_finite() || !step_mm.is_finite() || step_mm <= 0.0 {
        return size_mm;
    }
    py_round(step_mm * ((size_mm - 1e-6) / step_mm).ceil(), 6)
}

/// Effective cut-size rounding step in mm for a flat-stock blank at its rounded `thickness_mm`.
/// Checks the thickness band matched for `thickness_mm` first; when omitted/null on that band,
/// inherits `rate_info["cut_size_round_mm"]`. Returns `None` when unconfigured (no hardcoded default).
pub fn effective_cut_size_round_mm(rate_info: &Value, thickness_mm: f64) -> Option<f64> {
    let bands = get(rate_info, "thickness_rates");
    if is_list(bands) && !as_list(bands).is_empty() && thickness_mm.is_finite() && thickness_mm > 0.0 {
        let (band, _) = crate::thickness_bands::select_thickness_band(bands, &num_f(thickness_mm), None);
        if let Some(band) = band {
            if let Some(step) = clean_cut_size_round_mm(get(&band, "cut_size_round_mm")) {
                return Some(step);
            }
        }
    }
    clean_cut_size_round_mm(get(rate_info, "cut_size_round_mm"))
}

// py: backend/app/services/cnc_stock.py::round_up_to_stock @ 0360624fed21
/// (stock size, rule): the stock D2O buys for a blank of `size_mm` (thickness or diameter) in `form` (bar, plate,
/// block; default the row's form). Python default: `form=None`.
pub fn round_up_to_stock(size_mm: f64, rate_info: &Value, form: Option<&str>) -> (f64, &'static str) {
    let configured = _stock_sizes(rate_info);
    let form_value = match form.filter(|f| !f.is_empty()) {
        Some(f) => Value::String(f.to_string()),
        None => get(rate_info, "form_factor").clone(),
    };
    if let Some(size) = crate::standard_stock_sizes::next_size(size_mm, &configured, &form_value) {
        if size <= size_mm + 1e-6 {
            return (size_mm, NOT_ROUNDED);
        }
        return (size, if configured.contains(&size) { ROUNDED_TO_STOCK_SIZE } else { ROUNDED_TO_STANDARD_SIZE });
    }
    let bands = get(rate_info, "thickness_rates");
    if is_list(bands) && !as_list(bands).is_empty() {
        use crate::thickness_bands::{band_limits, select_thickness_band, NEXT_THICKER};
        let (band, how) = select_thickness_band(bands, &num_f(size_mm), None);
        if let (Some(band), Some(how)) = (band, how) {
            if how == NEXT_THICKER {
                if let Some(limits) = band_limits(&band) {
                    if limits.0 > size_mm {
                        return (limits.0, ROUNDED_TO_NEXT_BAND);
                    }
                }
            }
        }
    }
    (size_mm, NOT_ROUNDED)
}

/// The explicit stock dimensions of the record or one of its stock fields.
pub fn find_stock_dimensions(value: &Value) -> Option<Value> {
    if !is_dict(value) {
        return None;
    }
    let length = _number(or(get(value, "length"), get(value, "length_mm")));
    let width = _number(or(or(or(get(value, "width"), get(value, "width_mm")), get(value, "diameter")), get(value, "diameter_mm")));
    let height =
        _number(or(or(or(get(value, "height"), get(value, "height_mm")), get(value, "diameter")), get(value, "diameter_mm")));
    if let (Some(l), Some(w), Some(h)) = (length, width, height) {
        if l > 0.0 && w > 0.0 && h > 0.0 {
            return Some(json!({"length": l, "width": w, "height": h}));
        }
    }
    for key in _EXPLICIT_KEYS {
        if let Some(found) = find_stock_dimensions(get(value, key)) {
            if truthy(&found) {
                return Some(found);
            }
        }
    }
    None
}

// py: backend/app/services/cnc_stock.py::explicit_stock @ 7d6d6db2de52
// py-suspect-ok (the nested `find` is `find_stock_dimensions`)
/// Stock dimensions saved on the part (the keys the quotation planner reads), or None.
pub fn explicit_stock(cfg: &Value) -> Option<Value> {
    for key in _EXPLICIT_KEYS {
        if let Some(found) = find_stock_dimensions(get(cfg, key)) {
            if truthy(&found) {
                return Some(found);
            }
        }
    }
    None
}

// py: backend/app/services/cnc_stock.py::has_cnc_stock_dimensions @ 561ac53926f7
/// CNC needs either a saved stock blank or three positive CAD dimensions.
pub fn has_cnc_stock_dimensions(cfg: &Value, bbox: &Value) -> bool {
    // py-suspect-ok
    if explicit_stock(cfg).is_some() {
        return true;
    }
    ["width", "height", "depth"].iter().all(|key| or_num(_number(get(bbox, key)), Some(0.0)).unwrap() > 0.0)
}

// py: backend/app/services/cnc_stock.py::_turning_axis @ 855a2abfcc81
/// Index of the lathe axis: the side whose other two sides are the most alike (the diameter).
pub fn _turning_axis(dims: &[f64]) -> usize {
    let (mut best, mut best_gap) = (0usize, f64::INFINITY);
    for index in 0..3 {
        let others: Vec<f64> = (0..3).filter(|i| *i != index).map(|i| dims[i]).collect();
        let gap = (others[0] - others[1]).abs() / py_max2(py_max2(others[0], others[1]), 1e-9);
        if gap < best_gap - 1e-9 || ((gap - best_gap).abs() <= 1e-9 && dims[index] > dims[best]) {
            best = index;
            best_gap = gap;
        }
    }
    best
}

// py: backend/app/services/cnc_stock.py::_mm @ 89f8c47f8a87
pub fn _mm(value: f64) -> String {
    // py-suspect-ok
    fmt_g(value)
}

// py: backend/app/services/cnc_stock.py::catalog_snapshot @ 35142672df74
/// The stock coating catalog as plain values (d2o#2119). In Rust the catalog is a dict already: the snapshot
/// keeps `id`, the item fields and the factory mark, as Python does.
pub fn catalog_snapshot(catalog: &Value) -> Value {
    if catalog.is_null() {
        return Value::Null;
    }
    let items: Vec<Value> = as_list(or(get(catalog, "items"), &json!([])))
        .iter()
        .map(|item| {
            let mut fields = Dict::new();
            for field in _CATALOG_ITEM_FIELDS {
                fields.insert((*field).to_string(), get(item, field).clone());
            }
            Value::Object(fields)
        })
        .collect();
    let mut snapshot = json!({"id": get(catalog, "id").clone(), "items": items});
    let unavailable = get(catalog, FACTORY_UNAVAILABLE_ATTR);
    if !unavailable.is_null() {
        set(&mut snapshot, FACTORY_UNAVAILABLE_ATTR, unavailable.clone());
    }
    snapshot
}

// py: backend/app/services/cnc_stock.py::set_planning_engine @ dac7a094865b
// py-suspect-ok
/// Keep the stock blank function of `engine` (the closure holds plain values, so no catalog snapshot is needed
/// here: Python makes the snapshot before it gives the closure).
pub fn set_planning_engine(engine: Option<CncStockBlankFn>) {
    // py-suspect-ok
    *_PLANNING_ENGINE.write().unwrap_or_else(|e| e.into_inner()) = engine;
}

thread_local! {
    static REVIEW_PLANNING_ENGINE: RefCell<Option<CncStockBlankFn>> = RefCell::new(None);
}

/// Use the request's pricing inputs for the whole blocking review. Restore the previous reader on exit.
pub fn with_planning_engine<T>(engine: CncStockBlankFn, run: impl FnOnce() -> T) -> T {
    struct Restore(Option<CncStockBlankFn>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let _ = REVIEW_PLANNING_ENGINE.with(|cell| cell.replace(self.0.take()));
        }
    }
    let _restore = Restore(REVIEW_PLANNING_ENGINE.with(|cell| cell.replace(Some(engine))));
    run()
}

// py: backend/app/services/cnc_stock.py::planned_block_thickness @ b240f6c503e1
/// The thickness of the block that D2O buys for a milled part (d2o#2047): the blank of the material price
/// (`stock_blank`, the thinnest side rounded up to a stock size), when that blank is the plan's box. None when the
/// price blank is not the plan's box or is not thicker. With no planning engine set, Python uses a default
/// `PricingEngine()`; Rust has no default, so that is an error (a silent None gave the box height, not the bought
/// block: PT-004132 29 mm against 30 mm). The caller (the d2o_native binding, the parity replay) must call
/// `set_planning_engine` before it plans.
pub fn planned_block_thickness(cfg: &Value, bbox: &Value, sides: &[f64]) -> ScResult<Option<f64>> {
    let engine = REVIEW_PLANNING_ENGINE.with(|cell| cell.borrow().clone())
        .or_else(|| _PLANNING_ENGINE.read().unwrap_or_else(|e| e.into_inner()).clone())
        .ok_or_else(|| {
        ScError::RuntimeError("cnc_stock: no planning engine set (call set_planning_engine before planning)".into())
    })?;
    // The Python body; each `return None` of Python is a None of this block.
    let thickness = (|| -> Option<f64> {
    let mut merged = as_dict(cfg).cloned().unwrap_or_default();
    merged.insert("process".into(), json!("cnc_milling"));
    // Every error: no material row (KeyError, LookupError, ValueError, TypeError) or a fault (Python logs it): the
    // plan keeps its box.
    let blank = engine(&Value::Object(merged), bbox, "cnc_milling").ok()??;
    if !truthy(&blank)
        || get_str(&blank, "source") != Some("bounding_box_plus_allowance")
        || !str_in(get(&blank, "shape"), &["plate", "block"])
    {
        return None;
    }
    let mut ordered: Vec<f64> = sides.to_vec();
    ordered.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let blank_l = py_float(or(get(&blank, "raw_length_mm"), get(&blank, "length_mm"))).ok()?;
    let blank_w = py_float(or(get(&blank, "raw_breadth_mm"), get(&blank, "breadth_mm"))).ok()?;
    let mut larger = vec![blank_l, blank_w];
    larger.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    if ordered.iter().skip(1).zip(larger.iter()).any(|(a, b)| (a - b).abs() > 0.05) {
        return None;
    }
    let thickness = py_float(get(&blank, "thickness_mm")).ok()?;
    if thickness > ordered[0] + 1e-6 {
        Some(thickness)
    } else {
        None
    }
    })();
    Ok(thickness)
}

// py: backend/app/services/cnc_stock.py::stock_blank @ 741dd87ee774
/// The blank a CNC part is cut from, rounded up to the stock D2O buys; None for other processes.
/// Python defaults: `cfg=None`, `allowance_mm=None`, `cam_stock=None` (`form_factor` is keyword-only, no default).
pub fn stock_blank(
    process: &str,
    bbox: &Value,
    rate_info: &Value,
    form_factor: Option<&str>,
    cfg: Option<&Value>,
    allowance_mm: Option<f64>,
    cam_stock: Option<&Value>,
) -> ScResult<Option<Value>> {
    if !CNC_PROCESSES.contains(&process) {
        return Ok(None);
    }
    let empty = json!({});
    let cfg = cfg.filter(|c| truthy(c)).unwrap_or(&empty);
    let cam = cam_stock.filter(|c| truthy(c));
    let allowance = match allowance_mm {
        None => default_allowance_mm(),
        Some(a) => py_max2(a, 0.0),
    };
    let finished: Vec<f64> =
        ["width", "height", "depth"].iter().map(|key| py_max2(or_num(_number(get(bbox, key)), Some(0.0)).unwrap(), 0.0)).collect();
    let explicit = explicit_stock(cfg);
    let (raw, source, added): (Vec<f64>, &str, f64) = if let (Some(cam), true) = (cam, process == "cnc_turning") {
        // CAM length is the complete blank, including grip and parting allowance.
        let diameter = req_float(cam, "diameter_mm")?;
        (vec![req_float(cam, "length_mm")?, diameter, diameter], "lathe_cam", 0.0)
    } else if let Some(explicit) = &explicit {
        (
            vec![py_float(get(explicit, "length"))?, py_float(get(explicit, "width"))?, py_float(get(explicit, "height"))?],
            "part_stock_dimensions",
            0.0,
        )
    } else {
        if finished.iter().copied().reduce(py_min2).unwrap() <= 0.0 {
            return Ok(None);
        }
        (finished.iter().map(|value| value + 2.0 * allowance).collect(), "bounding_box_plus_allowance", allowance)
    };
    let form = form_factor.unwrap_or("").trim().to_lowercase();
    let mut finished_sorted = finished.clone();
    sort_desc(&mut finished_sorted);
    let finished_text = finished_sorted.iter().map(|value| _mm(py_round(*value, 2))).collect::<Vec<_>>().join(" × ");

    let volume: f64;
    let rule: &str;
    let label: String;
    let mut blank: Value;
    let size_word: &str;
    let raw_size: f64;
    let mut cut_rounding: Option<(f64, f64, f64, f64, f64)> = None;
    let cam_get = |key: &str| cam.map(|c| get(c, key).clone()).unwrap_or(Value::Null);
    if process == "cnc_turning"
        && cam.is_some()
        && get_str(cam.unwrap(), "blank") == Some("plate_blank")
        && num_truthy(_number(get(cam.unwrap(), "plate_thickness_mm")))
    {
        // A round blank cut from plate (step-classifier#148, plate_blank.plate_stock): the material is the square
        // of plate of one blank (the blank diameter plus the kerf on each side) at the plate thickness.
        // Intentionally does NOT apply vendor `cut_size_round_mm`: round plate blanks are nested and profiled
        // in-house by D2O's laser or gas cutter from stocked sheets (`plate_blank.rs`), not ordered cut-to-size.
        let cam = cam.unwrap();
        let thickness = req_float(cam, "plate_thickness_mm")?;
        let diameter = match _number(get(cam, "blank_diameter_mm")) {
            Some(d) if num_truthy(Some(d)) => d,
            _ => req_float(cam, "diameter_mm")?,
        };
        let side = or_num(_number(get(cam, "plate_side_mm")), Some(diameter)).unwrap();
        volume = side * side * thickness;
        rule = NOT_ROUNDED;
        label = blank_text(diameter, thickness);
        blank = json!({
            "shape": "plate_blank", "diameter_mm": r(diameter, 3), "length_mm": r(thickness, 3),
            "thickness_mm": r(thickness, 3), "raw_thickness_mm": r(thickness, 3),
            "plate_side_mm": r(side, 3), "plate_area_mm2": r(side * side, 3),
            "kerf_mm": cam_get("plate_kerf_mm"), "stock_size_mm": r(thickness, 3),
            "width_mm": r(side, 3), "height_mm": r(side, 3), "depth_mm": r(thickness, 3),
            "grip_mm": cam_get("grip_mm"),
        });
        size_word = "thickness";
        raw_size = thickness;
    } else if process == "cnc_turning" && cam.is_some() && get_str(cam.unwrap(), "form") == Some("hex_bar") {
        let cam = cam.unwrap();
        if !valid_hex_stock(cam) {
            return Err(ScError::value_error("Hex CAM stock lacks valid dimensions."));
        }
        let (across, diameter, length) = (req_float(cam, "across_flats_mm")?, raw[1], raw[0]);
        volume = section_area_mm2(across)? * length;
        rule = NOT_ROUNDED;
        label = format!("{} mm across flats × {} mm hex bar", _mm(py_round(across, 3)), _mm(py_round(length, 2)));
        // A hex size that is not on the grade's Setup list is an assumed size (lathe_cam_runs.quote_hex_sizes).
        let listed = clean_hex_stock_sizes(get(rate_info, "hex_stock_sizes_mm")).unwrap_or_default();
        let size_assumed = !listed.iter().any(|size| (size - across).abs() <= 1e-3);
        blank = json!({
            "size_assumed": size_assumed,
            "shape": "hex_bar", "profile_type": "solid_hex", "across_flats_mm": across,
            "diameter_mm": diameter, "length_mm": length, "stock_length_mm": length,
            "stock_size_mm": across, "raw_diameter_mm": diameter,
            "width_mm": length, "height_mm": diameter, "depth_mm": diameter,
            "grip_mm": cam_get("grip_mm"), "parting_allowance_mm": cam_get("parting_allowance_mm"),
            "normal_angle_rad": cam_get("normal_angle_rad"),
        });
        if !get(cam, "saw_kerf_mm").is_null() {
            set(&mut blank, "saw_kerf_mm", req(cam, "saw_kerf_mm")?.clone());
        }
        size_word = "across-flats dimension";
        raw_size = across;
    } else if process == "cnc_turning" && (cam.is_some() || ["", "bar", "round_bar"].contains(&form.as_str())) {
        let axis = if explicit.is_some() || cam.is_some() { 0 } else { _turning_axis(&raw) };
        let length = raw[axis];
        let raw_diameter = (0..3).filter(|i| *i != axis).map(|i| raw[i]).reduce(py_max2).unwrap();
        let (diameter, how) = if cam.is_some() { (raw_diameter, NOT_ROUNDED) } else { round_up_to_stock(raw_diameter, rate_info, Some("bar")) };
        rule = how;
        volume = std::f64::consts::PI / 4.0 * (diameter * diameter) * length;
        label = format!("Ø{} × {} mm round bar", _mm(py_round(diameter, 2)), _mm(py_round(length, 2)));
        blank = json!({
            "shape": "round_bar", "diameter_mm": r(diameter, 3), "length_mm": r(length, 3),
            "raw_diameter_mm": r(raw_diameter, 3), "stock_size_mm": r(diameter, 3),
            "width_mm": r(length, 3), "height_mm": r(diameter, 3), "depth_mm": r(diameter, 3),
        });
        if let Some(cam) = cam {
            set(&mut blank, "grip_mm", get(cam, "grip_mm").clone());
            set(&mut blank, "parting_allowance_mm", get(cam, "parting_allowance_mm").clone());
            if !get(cam, "slice_length_mm").is_null() {
                // A sawn slice (#1113): the length is the slice plus the saw kerf (bar_cutoff.sawn_stock).
                set(&mut blank, "slice_length_mm", req(cam, "slice_length_mm")?.clone());
                set(&mut blank, "saw_kerf_mm", get(cam, "saw_kerf_mm").clone());
            } else if !get(cam, "saw_kerf_mm").is_null() {
                // A bar blank that a saw cuts from the bar (#1618): the length includes the kerf.
                set(&mut blank, "saw_kerf_mm", req(cam, "saw_kerf_mm")?.clone());
            }
        }
        size_word = "diameter";
        raw_size = raw_diameter;
    } else {
        let mut ordered = raw.clone();
        sort_desc(&mut ordered);
        if process == "cnc_milling" && source == "bounding_box_plus_allowance" {
            // The grip stock under a thin plate (#878): the plan keeps it for the vise jaws and faces it off in the
            // flip setup (machining_plan "Grip stock"), so the blank is that much thicker.
            let part = finished.iter().copied().reduce(py_min2).unwrap();
            if let Some(bottom) = crate::milling_datums::grip_bottom_stock(part, allowance) {
                if bottom > allowance + 1e-9 {
                    ordered = vec![ordered[0], ordered[1], part + allowance + bottom];
                    sort_desc(&mut ordered);
                }
            }
        }
        let (raw_length, raw_width, raw_thickness) = (ordered[0], ordered[1], ordered[2]);
        let shape = if PLATE_FORMS.contains(&form.as_str()) { "plate" } else { "block" };
        let (thickness, how) = round_up_to_stock(raw_thickness, rate_info, Some(shape));
        let cut_step = effective_cut_size_round_mm(rate_info, thickness);
        let (length, width) = match cut_step {
            Some(step) => (round_up_cut_size(raw_length, step), round_up_cut_size(raw_width, step)),
            None => (raw_length, raw_width),
        };
        rule = how;
        volume = length * width * thickness;
        // The label word is the one word of the part card (d2o#2070 C, `stock_forms.flat_stock_word`).
        let word = crate::stock_forms::flat_stock_word(&num_f(thickness), process == "cnc_milling");
        label = format!("{} × {} × {} mm {}", _mm(py_round(length, 2)), _mm(py_round(width, 2)), _mm(py_round(thickness, 2)), word);
        blank = json!({
            "shape": shape, "length_mm": r(length, 3), "breadth_mm": r(width, 3),
            "thickness_mm": r(thickness, 3), "raw_thickness_mm": r(raw_thickness, 3),
            "stock_size_mm": r(thickness, 3),
            "width_mm": r(length, 3), "height_mm": r(width, 3), "depth_mm": r(thickness, 3),
        });
        if let Some(step) = cut_step {
            set(&mut blank, "raw_length_mm", r(raw_length, 3));
            set(&mut blank, "raw_breadth_mm", r(raw_width, 3));
            set(&mut blank, "cut_size_round_mm", r(step, 3));
            cut_rounding = Some((step, raw_length, raw_width, length, width));
        }
        size_word = "thickness";
        raw_size = raw_thickness;
    }

    let stock_size = py_float(get(&blank, "stock_size_mm"))?;
    let bf = |key: &str| py_float(get(&blank, key));
    let mut explanation: String;
    if source == "lathe_cam" && get_str(&blank, "shape") == Some("plate_blank") {
        let side = _mm(py_round(bf("plate_side_mm")?, 1));
        explanation = format!(
            "We cut the round blank Ø{} mm from a {} × {} mm square of {} mm {}",
            _mm(py_round(bf("diameter_mm")?, 1)),
            side,
            side,
            _mm(py_round(bf("thickness_mm")?, 2)),
            crate::stock_forms::flat_stock_word(get(&blank, "thickness_mm"), false)
        );
    } else if source == "lathe_cam" && !get(&blank, "slice_length_mm").is_null() {
        explanation = format!("Sawn slice {} mm", _mm(py_round(bf("slice_length_mm")?, 2)));
        if truthy(get(&blank, "saw_kerf_mm")) {
            explanation += &format!(" + {} mm kerf", _mm(py_round(bf("saw_kerf_mm")?, 2)));
        }
    } else if source == "lathe_cam" {
        explanation = "CAM stock blank includes chuck grip and parting allowance".to_string();
        if truthy(get(&blank, "saw_kerf_mm")) {
            explanation += &format!(" + {} mm saw kerf", _mm(py_round(bf("saw_kerf_mm")?, 2)));
        }
    } else if source == "part_stock_dimensions" {
        explanation = "Stock blank saved on the part".to_string();
    } else {
        explanation = format!("Part {} mm + {} mm machining allowance per side", finished_text, _mm(added));
    }
    if rule == ROUNDED_TO_STOCK_SIZE {
        explanation += &format!("; {} {} mm rounded up to {} mm stock", size_word, _mm(py_round(raw_size, 2)), _mm(stock_size));
    } else if rule == ROUNDED_TO_NEXT_BAND {
        explanation += &format!(
            "; {} {} mm rounded up to the next stock band, {} mm",
            size_word,
            _mm(py_round(raw_size, 2)),
            _mm(stock_size)
        );
    } else if rule == ROUNDED_TO_STANDARD_SIZE {
        explanation += &format!(
            "; {} {} mm rounded up to the standard {} mm market size",
            size_word,
            _mm(py_round(raw_size, 2)),
            _mm(stock_size)
        );
    }
    if let Some((step, raw_l, raw_w, rounded_l, rounded_w)) = cut_rounding {
        if rounded_l > raw_l + 1e-6 || rounded_w > raw_w + 1e-6 {
            explanation += &format!(
                "; cut size {} × {} mm rounded up to {} × {} mm ({} mm step)",
                _mm(py_round(raw_l, 2)),
                _mm(py_round(raw_w, 2)),
                _mm(py_round(rounded_l, 2)),
                _mm(py_round(rounded_w, 2)),
                _mm(py_round(step, 2)),
            );
        }
    }
    let mut out = as_dict(&blank).cloned().unwrap_or_default();
    if process == "cnc_milling" {
        let dimensions = json!({
            "length": get(&blank, "width_mm").clone(),
            "width": get(&blank, "height_mm").clone(),
            "height": get(&blank, "depth_mm").clone(),
        });
        out.insert("containment_check".into(), crate::milling_stock::envelope_check(bbox, &dimensions));
        if let Some(frame) = crate::milling_stock::registered_blank_frame(bbox, &dimensions) {
            if truthy(&frame) {
                out.insert("stock_frame".into(), frame);
            }
        }
    }
    out.insert("process".into(), json!(process));
    out.insert("source".into(), json!(source));
    out.insert("allowance_per_side_mm".into(), num_f(added));
    out.insert("finished_mm".into(), Value::Array(finished.iter().map(|v| r(*v, 3)).collect()));
    out.insert("rounding".into(), json!(rule));
    out.insert("volume_mm3".into(), r(volume, 3));
    out.insert("label".into(), json!(label));
    out.insert("explanation".into(), json!(explanation + "."));
    Ok(Some(Value::Object(out)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_up_cut_size_respects_step_and_exact_multiples() {
        assert_eq!(round_up_cut_size(125.0, 5.0), 125.0);
        assert_eq!(round_up_cut_size(125.0000001, 5.0), 125.0);
        assert_eq!(round_up_cut_size(124.0, 5.0), 125.0);
        assert_eq!(round_up_cut_size(104.0, 5.0), 105.0);
        assert_eq!(round_up_cut_size(629.0, 5.0), 630.0);
        assert_eq!(round_up_cut_size(144.0, 10.0), 150.0);
        assert_eq!(round_up_cut_size(124.0, 10.0), 130.0);
        assert_eq!(round_up_cut_size(150.0, 10.0), 150.0);
        assert_eq!(round_up_cut_size(101.0, 2.5), 102.5);
    }

    #[test]
    fn vendor_example_1_rounds_lw_to_5mm_step() {
        // Finished 120 x 100 x 12 + 2 mm/side allowance -> required 124 x 104 x 16 mm
        let bbox = json!({"width": 120.0, "height": 100.0, "depth": 12.0});
        let rate = json!({
            "form_factor": "sheet",
            "stock_sizes_mm": [16, 20, 32, 130],
            "cut_size_round_mm": 5,
        });
        let blank = stock_blank("cnc_milling", &bbox, &rate, Some("sheet"), None, Some(2.0), None)
            .unwrap()
            .unwrap();
        assert_eq!(blank["length_mm"], json!(125.0));
        assert_eq!(blank["breadth_mm"], json!(105.0));
        assert_eq!(blank["thickness_mm"], json!(16.0));
        assert_eq!(blank["raw_length_mm"], json!(124.0));
        assert_eq!(blank["raw_breadth_mm"], json!(104.0));
        assert_eq!(blank["cut_size_round_mm"], json!(5.0));
        assert_eq!(blank["volume_mm3"], json!(125.0 * 105.0 * 16.0));
        assert_eq!(blank["label"], json!("125 × 105 × 16 mm block"));
        let expl = blank["explanation"].as_str().unwrap();
        assert!(
            expl.contains("; cut size 124 × 104 mm rounded up to 125 × 105 mm (5 mm step)"),
            "unexpected explanation: {expl}"
        );
    }

    #[test]
    fn vendor_example_2_snaps_thickness_and_rounds_lw_to_5mm() {
        // Finished 625 x 120 x 21 + 2 mm/side -> required 629 x 124 x 25 mm -> 630 x 125 x 32 mm
        let bbox = json!({"width": 625.0, "height": 120.0, "depth": 21.0});
        let rate = json!({
            "form_factor": "sheet",
            "stock_sizes_mm": [16, 20, 32, 130],
            "cut_size_round_mm": 5,
            "thickness_rates": [
                {"thickness_min_mm": 0.5, "thickness_max_mm": 50.0, "rate_per_kg": 350.0},
                {"thickness_min_mm": 50.01, "thickness_max_mm": 200.0, "rate_per_kg": 380.0, "cut_size_round_mm": 10.0}
            ]
        });
        let blank = stock_blank("cnc_milling", &bbox, &rate, Some("sheet"), None, Some(2.0), None)
            .unwrap()
            .unwrap();
        assert_eq!(blank["length_mm"], json!(630.0));
        assert_eq!(blank["breadth_mm"], json!(125.0));
        assert_eq!(blank["thickness_mm"], json!(32.0));
        assert_eq!(blank["raw_length_mm"], json!(629.0));
        assert_eq!(blank["raw_breadth_mm"], json!(124.0));
        assert_eq!(blank["raw_thickness_mm"], json!(25.0));
        assert_eq!(blank["cut_size_round_mm"], json!(5.0));
        assert_eq!(blank["volume_mm3"], json!(630.0 * 125.0 * 32.0));
        assert_eq!(blank["label"], json!("630 × 125 × 32 mm block"));
    }

    #[test]
    fn vendor_example_3_thick_block_band_override_10mm() {
        // Finished 140 x 120 x 96 + 2 mm/side -> required 144 x 124 x 100 mm -> 150 x 130 x 130 mm
        let bbox = json!({"width": 140.0, "height": 120.0, "depth": 96.0});
        let rate = json!({
            "form_factor": "sheet",
            "stock_sizes_mm": [16, 20, 32, 130],
            "cut_size_round_mm": 5,
            "thickness_rates": [
                {"thickness_min_mm": 0.5, "thickness_max_mm": 50.0, "rate_per_kg": 350.0},
                {"thickness_min_mm": 50.01, "thickness_max_mm": 200.0, "rate_per_kg": 380.0, "cut_size_round_mm": 10.0}
            ]
        });
        let blank = stock_blank("cnc_milling", &bbox, &rate, Some("sheet"), None, Some(2.0), None)
            .unwrap()
            .unwrap();
        assert_eq!(blank["length_mm"], json!(150.0));
        assert_eq!(blank["breadth_mm"], json!(130.0));
        assert_eq!(blank["thickness_mm"], json!(130.0));
        assert_eq!(blank["raw_length_mm"], json!(144.0));
        assert_eq!(blank["raw_breadth_mm"], json!(124.0));
        assert_eq!(blank["raw_thickness_mm"], json!(100.0));
        assert_eq!(blank["cut_size_round_mm"], json!(10.0));
        assert_eq!(blank["volume_mm3"], json!(150.0 * 130.0 * 130.0));
        assert_eq!(blank["label"], json!("150 × 130 × 130 mm block"));
        let expl = blank["explanation"].as_str().unwrap();
        assert!(
            expl.contains("; thickness 100 mm rounded up to 130 mm stock; cut size 144 × 124 mm rounded up to 150 × 130 mm (10 mm step)."),
            "unexpected explanation: {expl}"
        );
    }

    #[test]
    fn thickness_band_matches_using_rounded_stock_thickness() {
        // Raw thickness 48 mm (<= 50) snaps up to 130 mm (> 50), so the >50 mm band's 10 mm step must apply.
        let bbox = json!({"width": 140.0, "height": 120.0, "depth": 44.0});
        let rate = json!({
            "form_factor": "sheet",
            "stock_sizes_mm": [16, 20, 32, 130],
            "cut_size_round_mm": 5,
            "thickness_rates": [
                {"thickness_min_mm": 0.5, "thickness_max_mm": 50.0, "rate_per_kg": 350.0},
                {"thickness_min_mm": 50.01, "thickness_max_mm": 200.0, "rate_per_kg": 380.0, "cut_size_round_mm": 10.0}
            ]
        });
        let blank = stock_blank("cnc_milling", &bbox, &rate, Some("sheet"), None, Some(2.0), None)
            .unwrap()
            .unwrap();
        assert_eq!(blank["thickness_mm"], json!(130.0));
        assert_eq!(blank["cut_size_round_mm"], json!(10.0));
        assert_eq!(blank["length_mm"], json!(150.0));
        assert_eq!(blank["breadth_mm"], json!(130.0));
    }

    #[test]
    fn unconfigured_cut_size_round_leaves_exact_dimensions_untouched() {
        let bbox = json!({"width": 120.0, "height": 100.0, "depth": 12.0});
        let rate = json!({
            "form_factor": "sheet",
            "stock_sizes_mm": [16, 20, 32, 130],
            "cut_size_round_mm": null,
        });
        let blank = stock_blank("cnc_milling", &bbox, &rate, Some("sheet"), None, Some(2.0), None)
            .unwrap()
            .unwrap();
        assert_eq!(blank["length_mm"], json!(124.0));
        assert_eq!(blank["breadth_mm"], json!(104.0));
        assert_eq!(blank["thickness_mm"], json!(16.0));
        assert!(blank.get("cut_size_round_mm").is_none());
        assert!(blank.get("raw_length_mm").is_none());
        assert!(blank.get("raw_breadth_mm").is_none());
        assert!(!blank["explanation"].as_str().unwrap().contains("cut size"));
    }

    #[test]
    fn exact_multiple_does_not_append_redundant_cut_rounding_explanation() {
        let bbox = json!({"width": 146.0, "height": 126.0, "depth": 96.0});
        let rate = json!({
            "form_factor": "sheet",
            "stock_sizes_mm": [130],
            "cut_size_round_mm": 10,
        });
        let blank = stock_blank("cnc_milling", &bbox, &rate, Some("sheet"), None, Some(2.0), None)
            .unwrap()
            .unwrap();
        assert_eq!(blank["length_mm"], json!(150.0));
        assert_eq!(blank["breadth_mm"], json!(130.0));
        assert_eq!(blank["cut_size_round_mm"], json!(10.0));
        assert!(!blank["explanation"].as_str().unwrap().contains("cut size"));
    }

    #[test]
    fn planned_block_thickness_still_matches_when_cut_size_rounded() {
        let bbox = json!({"width": 140.0, "height": 120.0, "depth": 96.0});
        let rate = json!({
            "form_factor": "sheet",
            "stock_sizes_mm": [16, 20, 32, 130],
            "cut_size_round_mm": 10,
        });
        let engine: CncStockBlankFn = Arc::new(move |cfg, b, proc| {
            stock_blank(proc, b, &rate, Some("sheet"), Some(cfg), Some(2.0), None)
        });
        let bought = with_planning_engine(engine, || {
            planned_block_thickness(&json!({}), &bbox, &[144.0, 124.0, 100.0]).unwrap()
        });
        assert_eq!(bought, Some(130.0));
    }
}
