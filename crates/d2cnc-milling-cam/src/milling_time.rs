//! 1:1 Rust port of `backend/app/services/milling_time.py` (875 lines, 25 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! The plan is `MachiningGeometryPlan.to_dict()` (operations with id, label, operation_type, status and params; stock;
//! coverage; finished_envelope). A formula row is a dict; its `_timed` is a list of `[tool, seconds]` and its
//! `_chosen` is `[tool, seconds]` (Python: tuples). The `_rust_milling_math` bridge is not used: each function is the
//! Python fallback path.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_cutting_data::Feeds;
use crate::milling_hole_methods::OwnedCutters;
use crate::milling_roughing::Cutters;
use crate::shared::prelude::*;

pub const BASIS: &str = "formula";
pub const FACING_STEP_RATIO: f64 = 0.7;
pub const FINISH_STEP_RATIO: f64 = 0.5;
pub const APPROACH_MM: f64 = 50.0;
pub const TURNING_PREFIX: &str = "turn_";
pub const SKIP_TYPES: &[&str] = &["final_step_geometry"];
pub const HOLE_TYPES: &[&str] = &["drill", "side_drill", "bore"];
pub const POCKET_TYPES: &[&str] = &["profile_pocket_exact", "profile_pocket"];
/// `milling_surface_finish.SCALLOP_MM`.
const SCALLOP_MM: f64 = 0.0125;

/// `x or default` of a Python float that can be 0.0.
fn nz(value: Option<f64>) -> Option<f64> {
    value.filter(|v| *v != 0.0)
}

fn getf(row: &Value, key: &str) -> f64 {
    get(row, key).as_f64().unwrap_or(0.0)
}

fn set(row: &mut Value, key: &str, value: Value) {
    if let Value::Object(map) = row {
        map.insert(key.to_string(), value);
    }
}

fn has_key(row: &Value, key: &str) -> bool {
    as_dict(row).map_or(false, |d| d.contains_key(key))
}

fn push_list(row: &mut Value, key: &str, value: Value) {
    if let Value::Object(map) = row {
        let entry = map.entry(key.to_string()).or_insert_with(|| Value::Array(vec![]));
        if let Value::Array(list) = entry {
            list.push(value);
        }
    }
}

fn with_seconds(record: Value, seconds: f64) -> Value {
    let mut map = as_dict(&record).cloned().unwrap_or_default();
    map.insert("cutting_seconds".into(), num_f(seconds));
    Value::Object(map)
}

fn first_max<T>(items: impl IntoIterator<Item = T>, mut key: impl FnMut(&T) -> f64) -> Option<T> {
    let mut best: Option<(f64, T)> = None;
    for item in items {
        let k = key(&item);
        match &best {
            Some((bk, _)) if !(k > *bk) => {}
            _ => best = Some((k, item)),
        }
    }
    best.map(|(_, item)| item)
}

/// CPython 3.11 `math.dist` of two 2D points (`vector_norm` of the differences: Dekker products and a compensated
/// sum, so the result equals Python bit for bit).
fn py_dist(p: (f64, f64), q: (f64, f64)) -> f64 {
    fn split(x: f64) -> (f64, f64) {
        let t = x * 134217729.0;
        let hi = t - (t - x);
        (hi, x - hi)
    }
    fn dl_mul(x: f64, y: f64) -> (f64, f64) {
        let (xh, xl) = split(x);
        let (yh, yl) = split(y);
        let p = xh * yh;
        let q = xh * yl + xl * yh;
        let z = p + q;
        let zz = p - z + q + xl * yl;
        (z, zz)
    }
    fn fast_sum(a: f64, b: f64) -> (f64, f64) {
        let x = a + b;
        let z = x - a;
        (x, b - z)
    }
    fn norm(vec: [f64; 2], max: f64) -> f64 {
        if max == 0.0 {
            return max;
        }
        if max.is_infinite() {
            return max;
        }
        let bits = max.to_bits();
        let exponent = ((bits >> 52) & 0x7ff) as i32;
        if exponent == 0 {
            // A subnormal maximum: scale up by DBL_MIN as CPython does.
            let scaled = [vec[0] / f64::MIN_POSITIVE, vec[1] / f64::MIN_POSITIVE];
            return f64::MIN_POSITIVE * norm(scaled, max / f64::MIN_POSITIVE);
        }
        let e = exponent - 1022; // frexp: max = m * 2**e, 0.5 <= m < 1
        let scale = 2f64.powi(-e);
        let (mut csum, mut f1, mut f2) = (1.0f64, 0.0f64, 0.0f64);
        for x in vec {
            let x = x.abs() * scale;
            let (ph, pl) = dl_mul(x, x);
            let (sh, sl) = fast_sum(csum, ph);
            csum = sh;
            f1 += pl;
            f2 += sl;
        }
        let mut h = (csum - 1.0 + (f1 + f2)).sqrt();
        let (ph, pl) = dl_mul(-h, h);
        let (sh, sl) = fast_sum(csum, ph);
        csum = sh;
        f1 += pl;
        f2 += sl;
        let x = csum - 1.0 + (f1 + f2);
        h += x / (2.0 * h);
        h / scale
    }
    let diff = [(p.0 - q.0).abs(), (p.1 - q.1).abs()];
    if diff.iter().any(|v| v.is_nan()) {
        return if diff.iter().any(|v| v.is_infinite()) { f64::INFINITY } else { f64::NAN };
    }
    let max = if diff[1] > diff[0] { diff[1] } else { diff[0] };
    norm(diff, max)
}

// py: backend/app/services/milling_time.py::_number @ 53ec0bf2d114
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_boolean() {
        return None;
    }
    py_float(value).ok().filter(|v| v.is_finite())
}

/// The solid end mill feeds of the formula steps: `milling_cutting_data.resolve` with the mill and the CNC group.
#[derive(Clone, Debug)]
pub struct _Feeds {
    pub cutting: Value,
    pub end_mill: Value,
    pub rates: Value,
    pub machine: Value,
    pub group: Option<String>,
    pub tolerance: Option<f64>,
    pub assumed: IndexSet<String>,
    /// (cutter, cut) of each cut over the deflection limit (d2o#1680).
    pub unheld: Vec<(Value, Feeds)>,
    pub relaxed: bool,
    pub warnings: Vec<Value>,
}

impl _Feeds {
    // py: backend/app/services/milling_time.py::_Feeds.__init__ @ d4ee2dd26577
    /// `tolerance_mm`: the tightest feature tolerance band of the part, for the deflection of a finishing pass.
    /// Python defaults: `group=None`, `tolerance_mm=None`.
    pub fn __init__(cutting: Option<&Value>, rates: &Value, machine: Option<&Value>, group: Option<&str>, tolerance_mm: Option<f64>) -> Self {
        let cutting = cutting.filter(|c| truthy(c)).cloned().unwrap_or_else(|| Value::Object(Dict::new()));
        let end_mill = if truthy(get(&cutting, "end_mill")) { get(&cutting, "end_mill").clone() } else { Value::Object(Dict::new()) };
        _Feeds {
            cutting,
            end_mill,
            rates: rates.clone(),
            machine: crate::milling_cutting_data::machine_values(machine).clone(),
            group: group.map(str::to_string),
            tolerance: tolerance_mm,
            assumed: IndexSet::new(),
            unheld: Vec::new(),
            relaxed: false,
            warnings: Vec::new(),
        }
    }

    // py: backend/app/services/milling_time.py::_Feeds.resolved @ d2c43d02f57e
    /// The cutting data within the deflection limit (d2o#1680); a finishing pass also within the tolerance share
    /// and with no chip thinning. Python defaults: `ae=None`, `ap=None`, `reach=None`, `finishing=False`.
    pub fn resolved(&mut self, tool: &Value, ae: Option<f64>, ap: Option<f64>, reach: Option<f64>, finishing: bool) -> ScResult<Option<Feeds>> {
        use crate::milling_cutting_data::{resolve, ResolveArgs};
        let limit_key = if finishing { "finish_deflection_limit_mm" } else { "deflection_limit_mm" };
        let found = resolve(
            Some(tool),
            Some(&self.cutting),
            ResolveArgs {
                operation: "mill",
                machine: Some(&self.machine),
                group: self.group.as_deref(),
                ae_mm: ae,
                ap_mm: ap,
                deflection_limit_mm: _number(get(&self.rates, limit_key)),
                reach_mm: reach,
                tolerance_mm: if finishing { self.tolerance } else { None },
                chip_thinning: !finishing,
                finishing,
                ..Default::default()
            },
        )?;
        if let Some(found) = &found {
            self.assumed.extend(found.assumed.iter().cloned());
            if !found.held {
                self.unheld.push((tool.clone(), found.clone()));
            }
        }
        Ok(found)
    }

    // py: backend/app/services/milling_time.py::_Feeds.ok @ 47de8046126a
    pub fn ok(&self, found: Option<&Feeds>) -> bool {
        matches!(found, Some(f) if f.held || self.relaxed) // py-suspect-ok
    }

    // py: backend/app/services/milling_time.py::_Feeds.finishing @ f64bd66dbec9
    /// The finishing pass: `FINISH_ALLOWANCE_MM` wide and `ap` deep at the plain feed (d2o#1680). Python default:
    /// `reach=None`.
    pub fn finishing(&mut self, tool: &Value, ap: f64, reach: Option<f64>) -> ScResult<Option<Feeds>> {
        use crate::milling_cutting_data::FINISH_ALLOWANCE_MM;
        let diameter = nz(_number(get(tool, "diameter_mm"))).unwrap_or(0.0);
        self.resolved(tool, Some(py_min2(FINISH_ALLOWANCE_MM, diameter)), Some(py_max2(ap, 0.01)), reach, true)
    }

    // py: backend/app/services/milling_time.py::_Feeds.rpm @ 864677dc9b1c
    pub fn rpm(&mut self, tool: &Value) -> ScResult<Option<f64>> {
        Ok(self.resolved(tool, None, None, None, false)?.map(|found| found.rpm)) // py-suspect-ok
    }

    // py: backend/app/services/milling_time.py::_Feeds.feed @ 11d3dee3e28a
    /// mm/min of the cutter; with ae and ap also the radial chip thinning and the spindle power.
    pub fn feed(&mut self, tool: &Value, ae: Option<f64>, ap: Option<f64>) -> ScResult<Option<f64>> {
        Ok(self.resolved(tool, ae, ap, None, false)?.map(|found| found.feed_mm_min)) // py-suspect-ok
    }

    // py: backend/app/services/milling_time.py::_Feeds.depth @ 1d72da04873c
    pub fn depth(&self, tool: &Value) -> f64 {
        let diameter = nz(_number(get(tool, "diameter_mm"))).unwrap_or(0.0);
        let ratio = nz(_number(get(&self.rates, "roughing_depth_ratio"))).unwrap_or(1.0);
        let flute = nz(_number(get(tool, "flute_mm"))).or_else(|| nz(_number(get(tool, "reach_mm")))).unwrap_or(diameter);
        py_max2(py_min2(ratio * diameter, flute), 0.1)
    }

    // py: backend/app/services/milling_time.py::_Feeds.width @ 3c808d18b3de
    pub fn width(&self, tool: &Value) -> f64 {
        nz(_number(get(&self.rates, "roughing_width_ratio"))).unwrap_or(0.5) * nz(_number(get(tool, "diameter_mm"))).unwrap_or(0.0) // py-suspect-ok
    }
}

fn is_market(cutter: &Value) -> bool {
    get(cutter, "source").as_str() == Some("catalogue")
}

/// Sort owned first, then the largest diameter (stable, as Python `sorted`).
fn owned_largest_first(mills: &mut Vec<Value>) -> ScResult<()> {
    let mut keyed = Vec::new();
    for mill in mills.drain(..) {
        keyed.push(((is_market(&mill), -py_float(get(&mill, "diameter_mm"))?), mill));
    }
    keyed.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    mills.extend(keyed.into_iter().map(|(_, mill)| mill));
    Ok(())
}

// py: backend/app/services/milling_time.py::_end_mills @ 62bb24368867
pub fn _end_mills(cutters: Option<&[Value]>) -> Vec<Value> {
    let mut keyed: Vec<((bool, f64), Value)> = cutters
        .unwrap_or(&[])
        .iter()
        .filter(|cutter| {
            get(cutter, "category").as_str() == Some("end_mill")
                && nz(_number(get(cutter, "diameter_mm"))).unwrap_or(0.0) > 0.0
                && nz(_number(get(cutter, "flutes"))).unwrap_or(0.0) > 0.0
        })
        .map(|cutter| ((is_market(cutter), -nz(_number(get(cutter, "diameter_mm"))).unwrap_or(0.0)), cutter.clone()))
        .collect();
    // Owned first: a catalogue mill only when no owned one fits (the planning rule of milling_catalogue).
    keyed.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    keyed.into_iter().map(|(_, cutter)| cutter).collect()
}

// py: backend/app/services/milling_time.py::_mill_for @ 8cc1131edb3f
/// The largest end mill for a pocket `narrow` wide whose flutes cut a `wall` high wall (owned first,
/// `milling_end_mill_rule.pocket_fits`); None when none fits. Python defaults: `wall=0.0`, `limit=None`.
pub fn _mill_for(mills: &[Value], narrow: Option<f64>, wall: f64, limit: Option<f64>) -> ScResult<Option<Value>> {
    use crate::milling_end_mill_rule::pocket_fits;
    let fitting: Vec<&Value> = mills.iter().filter(|mill| pocket_fits(mill, narrow, wall, limit, false, None)).collect();
    if fitting.is_empty() {
        return Ok(None);
    }
    let owned: Vec<&Value> = fitting.iter().copied().filter(|mill| !is_market(mill)).collect();
    let pool = if owned.is_empty() { fitting } else { owned };
    let mut keyed = Vec::new();
    for mill in pool {
        keyed.push((py_float(get(mill, "diameter_mm"))?, mill));
    }
    Ok(first_max(keyed, |(d, _)| *d).map(|(_, mill)| mill.clone()))
}

fn axis_of(selector: &str) -> String {
    sc_py::py_lower(&selector.chars().last().map(|c| c.to_string()).unwrap_or_default())
}

// py: backend/app/services/milling_time.py::_face_area @ 42472aa5e0f1
pub fn _face_area(stock: &Value, selector: &str) -> f64 {
    let length = nz(_number(get(stock, "length"))).unwrap_or(0.0);
    let width = nz(_number(get(stock, "width"))).unwrap_or(0.0);
    let height = nz(_number(get(stock, "height"))).or_else(|| nz(_number(get(stock, "thickness")))).unwrap_or(0.0);
    if let Some((u, v, _)) = crate::milling_setup_frame::indexed_projected_dims(selector, length, width, height) {
        return u * v;
    }
    match axis_of(selector).as_str() {
        "z" => length * width,
        "x" => width * height,
        "y" => length * height,
        _ => length * width,
    }
}

// py: backend/app/services/milling_time.py::_stock_height @ 5662267c2fa9
pub fn _stock_height(stock: &Value, selector: &str) -> f64 {
    if let Some((rot_axis, _, _)) = crate::milling_setup_frame::parse_indexed_face(selector) {
        let length = nz(_number(get(stock, "length"))).unwrap_or(0.0);
        let width = nz(_number(get(stock, "width"))).unwrap_or(0.0);
        let height = nz(_number(get(stock, "height"))).or_else(|| nz(_number(get(stock, "thickness")))).unwrap_or(0.0);
        if rot_axis == 'Z' && (length - width).abs() <= 1.0 {
            return length.max(width);
        }
        return crate::milling_setup_frame::indexed_projected_dims(selector, length, width, height)
            .map(|(_, _, w)| w)
            .unwrap_or(height);
    }
    let key = match axis_of(selector).as_str() {
        "z" => "height",
        "x" => "length",
        "y" => "width",
        _ => "height",
    };
    nz(_number(get(stock, key))).unwrap_or(0.0) // py-suspect-ok
}

fn point_pairs(points: &Value) -> ScResult<Vec<(f64, f64)>> {
    let mut pairs = Vec::new();
    for point in as_list(points) {
        if let Value::Array(items) = point {
            if items.len() >= 2 {
                pairs.push((py_float(&items[0])?, py_float(&items[1])?));
            }
        }
    }
    Ok(pairs)
}

// py: backend/app/services/milling_time.py::_polygon_length @ c28f8572d2c9
pub fn _polygon_length(points: &Value) -> ScResult<f64> {
    let pairs = point_pairs(points)?;
    if pairs.len() <= 1 {
        return Ok(0.0);
    }
    let n = pairs.len();
    let mut total = 0.0;
    for index in 0..n {
        total += py_dist(pairs[(index + n - 1) % n], pairs[index]);
    }
    Ok(total)
}

// py: backend/app/services/milling_time.py::_polygon_area @ 31a26e0b48f2
pub fn _polygon_area(points: &Value) -> ScResult<f64> {
    let pairs = point_pairs(points)?;
    if pairs.len() <= 2 {
        return Ok(0.0);
    }
    let n = pairs.len();
    let mut total = 0.0;
    for index in 0..n {
        let previous = pairs[(index + n - 1) % n];
        total += previous.0 * pairs[index].1 - pairs[index].0 * previous.1;
    }
    Ok(total.abs() / 2.0)
}

/// (cutting seconds, removed volume, end mill, reason when it has no time).
pub type PocketRow = (f64, f64, Option<Value>, Option<String>);

// py: backend/app/services/milling_time.py::_level_pockets_row @ a751953589cf
/// Closed-span width constraint for a pocket or open-sided relief (`open_sides` matches `milling_math_program.rs`).
/// Sides open to air do not constrain end-mill diameter; returns `None` when neither X nor Y is closed on both sides.
fn _pocket_closed_narrow(params: &Value, length: f64, width: f64) -> Option<f64> {
    let open_sides: Vec<String> = as_list(get(params, "open_sides"))
        .iter()
        .filter_map(|v| v.as_str().map(|s| s.trim().to_lowercase()))
        .collect();
    if open_sides.is_empty() {
        let sides: Vec<f64> = [length, width].into_iter().filter(|v| *v > 0.0).collect();
        return match sides.len() {
            2 => Some(py_min2(sides[0], sides[1])),
            1 => Some(sides[0]),
            _ => None,
        };
    }
    let open_pos_x = open_sides.iter().any(|s| s == "+x");
    let open_neg_x = open_sides.iter().any(|s| s == "-x");
    let open_pos_y = open_sides.iter().any(|s| s == "+y");
    let open_neg_y = open_sides.iter().any(|s| s == "-y");
    let mut closed_spans: Vec<f64> = Vec::new();
    if !open_pos_x && !open_neg_x && length > 0.0 {
        closed_spans.push(length);
    }
    if !open_pos_y && !open_neg_y && width > 0.0 {
        closed_spans.push(width);
    }
    closed_spans.into_iter().reduce(py_min2)
}

/// A pocket step by levels (the rough of a 3D cavity, d2o#2123): each pocket cuts only its band (`band_mm`) at its full
/// depth for the tool reach. One end mill for the step: the one that fits the narrowest pocket at the deepest wall.
pub fn _level_pockets_row(params: &Value, mills: &[Value], feeds: &mut _Feeds) -> ScResult<PocketRow> {
    use crate::milling_end_mill_rule::{pocket_fits, reason};
    let pockets: Vec<&Value> = items_if_list(get(params, "pockets")).iter().filter(|p| is_dict(p)).collect();
    let mut min_size: Option<f64> = None;
    let mut narrow_limit: Option<f64> = None;
    let mut deepest: Option<f64> = None;
    for pocket in &pockets {
        let length = nz(_number(get(pocket, "length"))).unwrap_or(0.0);
        let width = nz(_number(get(pocket, "width"))).unwrap_or(0.0);
        let side = if width < length { width } else { length };
        min_size = Some(match min_size {
            Some(n) if !(side < n) => n,
            _ => side,
        });
        if let Some(closed) = _pocket_closed_narrow(pocket, length, width) {
            narrow_limit = Some(match narrow_limit {
                Some(n) if !(closed < n) => n,
                _ => closed,
            });
        }
        let depth = nz(_number(get(pocket, "depth"))).unwrap_or(0.0);
        deepest = Some(match deepest {
            Some(d) if !(depth > d) => d,
            _ => depth,
        });
    }
    let (min_size, deepest) = (min_size.unwrap_or(0.0), deepest.unwrap_or(0.0));
    if pockets.is_empty() || min_size <= 0.0 || deepest <= 0.0 {
        return Ok((0.0, 0.0, None, Some("The pocket has no size.".to_string())));
    }
    let fitting: Vec<Value> = mills.iter().filter(|mill| pocket_fits(mill, narrow_limit, deepest, None, false, None)).cloned().collect();
    if fitting.is_empty() {
        return Ok((0.0, 0.0, None, Some(reason(deepest, narrow_limit, None, false))));
    }
    let (mut seconds, mut volume) = (0.0, 0.0);
    let mut used: Option<Value> = None;
    for pocket in &pockets {
        let depth = nz(_number(get(pocket, "depth"))).unwrap_or(0.0);
        let band = py_min2(nz(_number(get(pocket, "band_mm"))).unwrap_or(depth), depth);
        let mut with_depth = as_dict(pocket).cloned().unwrap_or_default();
        with_depth.insert("depth".into(), num_f(depth));
        let found = _pocket_row(&Value::Object(with_depth), &fitting, feeds)?;
        if found.3.as_ref().map_or(false, |r| !r.is_empty()) {
            return Ok(found);
        }
        // The row times the pocket from the top of the stock face: this pocket cuts only its band.
        let share = if depth > 0.0 { band / depth } else { 0.0 };
        seconds += found.0 * share;
        volume += found.1 * share;
        if !used.as_ref().map_or(false, truthy) {
            used = found.2;
        }
    }
    Ok((seconds, volume, used, None))
}

/// The `timed(tool)` of `_pocket_row`: (seconds, volume, the cuts) or None.
fn _pocket_timed(
    tool: &Value,
    feeds: &mut _Feeds,
    params: &Value,
    depth: f64,
    narrow: f64,
    outline: f64,
    volume: f64,
) -> ScResult<Option<(f64, f64, Vec<Feeds>)>> {
    if !num_truthy(feeds.feed(tool, None, None)?) {
        return Ok(None);
    }
    let diameter = py_float(get(tool, "diameter_mm"))?;
    let mut step = py_min2(feeds.depth(tool), depth);
    let finish = feeds.finishing(tool, step, Some(depth))?;
    if !feeds.ok(finish.as_ref()) {
        return Ok(None);
    }
    let finish = finish.unwrap();
    // The finishing passes along the outline: one at each depth that the finishing deflection permits.
    let finish_passes = ((depth / py_min2(nz(finish.ap_mm).unwrap_or(step), step) - 1e-9).ceil()).max(1.0);
    if num_truthy(_number(get(params, "rest_from_diameter"))) {
        // A rest pass cuts what the larger cutter left in the corners: one pass along the outline at each pass depth.
        return Ok(Some((outline * finish_passes / finish.feed_mm_min * 60.0, 0.0, vec![finish])));
    }
    // A mill that fills the narrow side cuts the full width (a keyway); a smaller one cuts the roughing width.
    let mut engaged = if diameter >= narrow - 1e-6 { py_min2(narrow, diameter) } else { feeds.width(tool) };
    // The roughing feed, width and depth that the spindle power and the deflection permit, with the chip thinning.
    let cut = feeds.resolved(tool, Some(engaged), Some(step), Some(depth), false)?;
    if cut.is_some() && !feeds.ok(cut.as_ref()) {
        return Ok(None);
    }
    let rough_feed = match &cut {
        Some(c) => {
            step = nz(c.ap_mm).unwrap_or(step);
            engaged = nz(c.ae_mm).unwrap_or(engaged);
            c.feed_mm_min
        }
        None => finish.feed_mm_min,
    };
    let passes = py_max2(py_max2((depth / step - 1e-9).ceil(), 1.0), finish_passes);
    let roughing = volume / (engaged * step * rough_feed) * 60.0;
    let finishing = outline * passes / finish.feed_mm_min * 60.0;
    let mut cuts = vec![finish];
    cuts.extend(cut);
    Ok(Some((roughing + finishing, volume, cuts)))
}

// py: backend/app/services/milling_time.py::_pocket_row @ 081807d3291e
/// A pocket or slot: (cutting seconds, removed volume, end mill, reason when it has no time).
pub fn _pocket_row(params: &Value, mills: &[Value], feeds: &mut _Feeds) -> ScResult<PocketRow> {
    use crate::milling_cutting_data::{over_limit_warning, stiffest};
    use crate::milling_end_mill_rule::{pocket_fits, reason};
    let length = nz(_number(get(params, "length"))).unwrap_or(0.0);
    let width = nz(_number(get(params, "width"))).unwrap_or(0.0);
    let depth = nz(_number(get(params, "depth"))).unwrap_or(0.0);
    let points = or(get(or(get(params, "profile"), &NONE), "points"), &NONE).clone();
    let area = nz(Some(_polygon_area(&points)?)).unwrap_or(length * width);
    let narrow = if length > 0.0 || width > 0.0 {
        let sides: Vec<f64> = [length, width].into_iter().filter(|v| *v > 0.0).collect();
        Some(if sides.len() == 2 && sides[1] < sides[0] { sides[1] } else { sides[0] })
    } else {
        None
    };
    let narrow = match narrow.filter(|n| *n != 0.0) {
        Some(n) if area > 0.0 && depth > 0.0 => n,
        _ => return Ok((0.0, 0.0, None, Some("The pocket has no size.".to_string()))),
    };
    // The plan's cutter for the corners (#748, #1493): the first cutter of the rest ladder, or the cutter of a rest pass.
    // Open-sided reliefs (e.g. raised housing profile strips) are not width-constrained on their open axes.
    let width_limit = _pocket_closed_narrow(params, length, width);
    let limit = _number(get(params, "max_tool_diameter"));
    let tool = match _mill_for(mills, width_limit, depth, limit)? {
        Some(tool) => tool,
        None => return Ok((0.0, 0.0, None, Some(reason(depth, width_limit, None, false)))),
    };
    if !num_truthy(feeds.feed(&tool, None, None)?) {
        return Ok((0.0, 0.0, None, Some("No end mill with cutting data for the pocket.".to_string())));
    }
    let outline = nz(Some(_polygon_length(&points)?)).unwrap_or(2.0 * (length + width));
    let volume = area * depth;
    let unheld = feeds.unheld.len();
    // The largest fitting mill first (owned first, as `_mill_for`); a mill that cannot hold the deflection limit at
    // the pocket depth gives the step to the next one (d2o#1680).
    let mut ordered: Vec<Value> = mills.iter().filter(|mill| pocket_fits(mill, width_limit, depth, limit, false, None)).cloned().collect();
    owned_largest_first(&mut ordered)?;
    for tool in &ordered {
        if let Some(found) = _pocket_timed(tool, feeds, params, depth, narrow, outline, volume)? {
            return Ok((found.0, found.1, Some(tool.clone()), None));
        }
    }
    // No mill holds the deflection limit: the stiffest one at its least cut, with a warning (never "Cannot make").
    if let Some(tool) = stiffest(&feeds.unheld[unheld..]) {
        feeds.relaxed = true;
        let found = _pocket_timed(&tool, feeds, params, depth, narrow, outline, volume);
        feeds.relaxed = false;
        if let Some(found) = found? {
            let worst = first_max(found.2.iter(), |cut| nz(cut.deflection_mm).unwrap_or(0.0) / nz(cut.deflection_limit_mm).unwrap_or(1.0));
            if let Some(worst) = worst {
                feeds.warnings.push(over_limit_warning(worst)?);
            }
            return Ok((found.0, found.1, Some(tool), None));
        }
    }
    Ok((0.0, 0.0, None, Some("No end mill with cutting data for the pocket.".to_string())))
}

// py: backend/app/services/milling_time.py::_tool_record @ 1b2a5d8f82e3
pub fn _tool_record(tool: Option<&Value>) -> Value {
    let empty = Value::Object(Dict::new());
    let tool = tool.filter(|t| truthy(t)).unwrap_or(&empty);
    let cutter = crate::milling_plan_match::owned_cutter_id(tool);
    let mut out = Dict::new();
    out.insert("assembly_id".into(), json!(crate::milling_cutting_data::text_or_empty(or(get(tool, "assembly_id"), get(tool, "id")))));
    out.insert("tool_type".into(), get(tool, "category").clone());
    if let Some(cutter) = cutter.filter(|c| !c.is_empty()) {
        out.insert("cutter_id".into(), json!(cutter));
    }
    out.insert("diameter_mm".into(), _number(get(tool, "diameter_mm")).map(num_f).unwrap_or(Value::Null));
    if truthy(get(tool, "catalogue_id")) {
        out.insert("catalogue_id".into(), get(tool, "catalogue_id").clone());
    }
    if truthy(get(tool, "name")) {
        out.insert("name".into(), get(tool, "name").clone());
    }
    if truthy(get(tool, "reach_mm")) {
        out.insert("reach_mm".into(), _number(get(tool, "reach_mm")).map(num_f).unwrap_or(Value::Null));
    }
    out.insert("source".into(), json!(if is_market(tool) { "catalogue" } else { "owned" }));
    Value::Object(out)
}

// py: backend/app/services/milling_time.py::_side_allowance @ eab62b040cc8
/// The stock allowance of a side setup face (±X, ±Y): half the stock extent less the part extent; 0 for ±Z.
pub fn _side_allowance(plan: &Value, part: &Value, selector: &str) -> f64 {
    let axis = axis_of(selector);
    let extent = match axis.as_str() {
        "x" => Some("length"),
        "y" => Some("width"),
        _ => None,
    };
    let box_v = if is_dict(get(part, "bounding_box")) { get(part, "bounding_box") } else { &NONE };
    let low = _number(get(box_v, &format!("{axis}_min")));
    let high = _number(get(box_v, &format!("{axis}_max")));
    let stock = extent.and_then(|key| _number(get(or(get(plan, "stock"), &NONE), key)));
    match (stock, low, high) {
        (Some(stock), Some(low), Some(high)) => py_max2((stock - (high - low)) / 2.0, 0.0),
        _ => 0.0,
    }
}

/// The state that `pick` and `stiffest_pick` of `formula_program` change.
struct Picks<'a> {
    payback: bool,
    context: Option<&'a Value>,
    iso: Option<&'a str>,
    quantity: i64,
    bought: Vec<Value>,
    /// (row index, the bought cutter and seconds, the saving) of the payback rule.
    pending: Vec<(usize, (Value, f64), f64)>,
}

impl Picks<'_> {
    fn pick(&mut self, timed: Vec<(Value, Option<f64>)>, row: &mut Value, index: usize) -> Option<(Value, f64)> {
        use crate::milling_roughing::{choose, compare, purchases};
        let timed: Vec<(Value, f64)> = timed.into_iter().filter_map(|(tool, seconds)| seconds.map(|s| (tool, s))).collect();
        let chosen = if self.payback {
            let found = compare(&timed, self.context, self.iso);
            if let (Some(_), Some(bought), Some(saving)) = (&found.owned, &found.bought, found.saving) {
                if saving != 0.0 && saving > 1e-9 {
                    self.pending.push((index, bought.clone(), saving));
                }
            }
            found.owned.clone().or(found.bought.clone())
        } else {
            choose(&timed, self.context, self.iso, self.quantity)
        };
        if let Some((tool, _)) = &chosen {
            if is_market(tool) {
                self.bought.extend(purchases(tool, self.iso));
            }
        }
        if let Some((tool, seconds)) = &chosen {
            // The candidates and the choice: a step whose tool gets no holder takes another one (d2o#2119).
            set(row, "_timed", Value::Array(timed.iter().map(|(t, s)| json!([t, s])).collect()));
            set(row, "_chosen", json!([tool, seconds]));
        }
        chosen
    }

    /// No cutter of the step holds the deflection limit (d2o#1680): the stiffest one at its least cut, priced, with
    /// the warning `deflection_over_limit` on the step (never "Cannot make", never a review).
    fn stiffest_pick(
        &mut self,
        rough: &mut Cutters,
        start: usize,
        timing: &dyn Fn(&mut Cutters, &Value) -> ScResult<Option<f64>>,
        row: &mut Value,
        index: usize,
    ) -> ScResult<Option<(Value, f64)>> {
        use crate::milling_cutting_data::{over_limit_warning, stiffest};
        let tool = match stiffest(&rough.unheld[start..]) {
            Some(tool) => tool,
            None => return Ok(None),
        };
        rough.relaxed = true;
        let seconds = timing(rough, &tool);
        rough.relaxed = false;
        let chosen = self.pick(vec![(tool.clone(), seconds?)], row, index);
        if chosen.is_some() {
            if let Some((_, found)) = rough.unheld.iter().rev().find(|(item, _)| py_eq(item, &tool)) {
                push_list(row, "warnings", over_limit_warning(found)?);
            }
        }
        Ok(chosen)
    }
}

fn timed_of(
    rough: &mut Cutters,
    tools: Vec<Value>,
    timing: &dyn Fn(&mut Cutters, &Value) -> ScResult<Option<f64>>,
) -> ScResult<Vec<(Value, Option<f64>)>> {
    let mut timed = Vec::new();
    for tool in tools {
        let seconds = timing(rough, &tool)?;
        timed.push((tool, seconds));
    }
    Ok(timed)
}

// py: backend/app/services/milling_time.py::formula_program @ 1ae88e82f207
/// The milling time of the plan, as a complete program (or `incomplete` with the steps that have no formula).
/// Facing, level roughing and the outside profile take the cutter of `milling_roughing.choose` (the purchase rule;
/// `group` the CNC group, `iso` the ISO material group, `quantity` the parts of the order for the payback rule).
/// `tolerance_mm`: the tightest feature tolerance band of the part. Python defaults: `removal_mm3=None`,
/// `face_rows=None`, `group=None`, `iso=None`, `quantity=1`, `tolerance_mm=None`.
pub fn formula_program(
    plan: &Value,
    part: &Value,
    cutters: Option<&OwnedCutters>,
    cutting: Option<&Value>,
    rates: &Value,
    machine: Option<&Value>,
    removal_mm3: Option<f64>,
    face_rows: Option<&[Value]>,
    group: Option<&str>,
    iso: Option<&str>,
    quantity: i64,
    tolerance_mm: Option<f64>,
) -> ScResult<Value> {
    formula_program_inner(
        plan, part, cutters, cutting, rates, machine, removal_mm3, face_rows, group, iso, quantity, tolerance_mm, false,
    )
}

/// Fast-quote variant of [`formula_program`]: includes full per-operation `tools_used`, `assemblies`,
/// `setup_rank`, extended pocket/slot/keyway handling, and accurate `milling_tapping` timing on
/// `threading` steps so downstream `program_evidence`, `program_tapping`, `resolve_standalone_tapping`,
/// `magazine_check`, and `program_holder_purchases` reconcile cleanly.
pub fn formula_program_for_fast_quote(
    plan: &Value,
    part: &Value,
    cutters: Option<&OwnedCutters>,
    cutting: Option<&Value>,
    rates: &Value,
    machine: Option<&Value>,
    removal_mm3: Option<f64>,
    face_rows: Option<&[Value]>,
    group: Option<&str>,
    iso: Option<&str>,
    quantity: i64,
    tolerance_mm: Option<f64>,
) -> ScResult<Value> {
    formula_program_inner(
        plan, part, cutters, cutting, rates, machine, removal_mm3, face_rows, group, iso, quantity, tolerance_mm, true,
    )
}

fn _fast_quote_tapping_row(
    params: &Value,
    stock: &Value,
    selector: &str,
    cutters: Option<&[Value]>,
    cutting: Option<&Value>,
    machine_values: &Value,
    rapid: f64,
    group: Option<&str>,
) -> ScResult<(f64, f64, Vec<Value>, Option<String>)> {
    use crate::milling_tapping::{
        blind_thread_depth, made_thread, metric_thread, tap_cutting, tap_values, tapping_seconds,
    };
    let tool_ref = get(params, "tool");
    if !is_dict(tool_ref) || !(truthy(get(tool_ref, "assembly_id")) || truthy(get(tool_ref, "id"))) {
        let reason = if truthy(get(params, "tool_reason")) {
            py_str(get(params, "tool_reason"))
        } else {
            "No machine tap for these threads that we have or can buy.".to_string()
        };
        return Ok((0.0, 0.0, vec![], Some(reason)));
    }
    let tool_asm = py_str(or(get(tool_ref, "assembly_id"), get(tool_ref, "id")));
    let matched_cutter = cutters.unwrap_or(&[]).iter().find(|c| {
        py_str(or(get(c, "assembly_id"), get(c, "id"))) == tool_asm
            || (truthy(get(tool_ref, "id")) && py_str(get(c, "id")) == py_str(get(tool_ref, "id")))
    });
    let full_tool = matched_cutter.unwrap_or(tool_ref);
    let threads = items_if_list(get(params, "threads"));
    if threads.is_empty() {
        return Ok((0.0, 0.0, vec![], Some("The threading step has no threads.".to_string())));
    }
    let max_rpm = _number(get(machine_values, "maximum_spindle_speed_rpm"))
        .or_else(|| _number(get(machine_values, "max_spindle_rpm")));
    let max_feed = _number(get(machine_values, "max_cutting_feed_mm_min"));
    if crate::milling_thread_mill::is_thread_mill(full_tool) {
        use crate::milling_thread_mill::{
            default_passes_for_group, thread_mill_cutting, thread_mill_seconds, thread_mill_values,
        };
        let tm_vals = thread_mill_values(Some(full_tool))?.unwrap_or(Value::Null);
        let tool_dia = match nz(_number(get(&tm_vals, "diameter_mm"))) {
            Some(d) => d,
            None => return Ok((0.0, 0.0, vec![], Some("The thread mill has no diameter.".to_string()))),
        };
        let flutes = get(&tm_vals, "flutes").as_i64().unwrap_or(3).max(1);
        let teeth = get(&tm_vals, "teeth").as_i64().unwrap_or(1).max(1) as usize;
        let keys = vec![
            json!(tool_asm.clone()),
            get(&tm_vals, "tool_material").clone(),
            get(full_tool, "tool_material").clone(),
        ];
        let (cut, _) = thread_mill_cutting(cutting, &keys, group)?;
        let vc = nz(_number(get(&cut, "vc_m_min"))).unwrap_or(80.0);
        let fz = nz(_number(get(&cut, "fz_mm"))).unwrap_or(0.025);
        let mut total_cut_s = 0.0;
        let mut count = 0usize;
        for raw_thread in threads {
            if !is_dict(raw_thread) {
                continue;
            }
            let (diameter, pitch) = match metric_thread(get(raw_thread, "size"), get(raw_thread, "thread_pitch")) {
                Ok(pair) => pair,
                Err(_) => match crate::milling_tapping::thread_size(raw_thread) {
                    (Some(d), Some(p)) => (d, p),
                    _ => {
                        let p = nz(_number(get(&tm_vals, "pitch_mm"))).unwrap_or(1.5);
                        (tool_dia + 1.5 * p, p)
                    }
                },
            };
            let hole_depth = nz(_number(get(raw_thread, "hole_depth"))).unwrap_or(diameter * 1.5);
            let depth = nz(_number(get(raw_thread, "depth"))).unwrap_or(hole_depth);
            let passes = nz(_number(get(raw_thread, "passes")))
                .map(|p| (p.round() as usize).clamp(1, 10))
                .unwrap_or_else(|| default_passes_for_group(group));
            let spring_pass = truthy(get(raw_thread, "spring_pass"));
            let timed = thread_mill_seconds(
                diameter, pitch, depth, tool_dia, flutes, teeth, vc, fz, passes, spring_pass, max_rpm, max_feed,
            )?;
            let secs = nz(_number(get(&timed, "seconds"))).unwrap_or(0.0);
            if secs > 0.0 {
                total_cut_s += secs;
                count += 1;
            }
        }
        if count == 0 || total_cut_s <= 0.0 {
            return Ok((0.0, 0.0, vec![], Some("The thread milling step has no valid thread parameters.".to_string())));
        }
        let rapid_s = (2.0 * (APPROACH_MM + _stock_height(stock, selector))
            + (count.saturating_sub(1) as f64) * 20.0)
            / rapid
            * 60.0;
        let rounded_cut = py_round(total_cut_s, 3);
        let rounded_rapid = py_round(rapid_s, 3);
        let mut rec = as_dict(&with_seconds(_tool_record(Some(full_tool)), rounded_cut))
            .cloned()
            .unwrap_or_default();
        rec.insert("tool_type".into(), json!("thread_mill"));
        rec.insert("finishing".into(), json!(false));
        return Ok((rounded_cut, rounded_rapid, vec![Value::Object(rec)], None));
    }
    let specs = or(
        get(full_tool, "tap_specs"),
        or(get(or(get(full_tool, "snapshot"), &NONE), "tap_specs"), get(full_tool, "specs")),
    );
    let tap_vals = tap_values(if is_dict(specs) && truthy(specs) { Some(specs) } else { None })?.unwrap_or(Value::Null);
    let keys = vec![
        json!(tool_asm.clone()),
        get(&tap_vals, "tool_material").clone(),
        get(specs, "tool_material").clone(),
    ];
    let (cut, _) = tap_cutting(cutting, &keys, group)?;
    let vc = nz(_number(get(&cut, "vc_m_min"))).unwrap_or(8.0);
    let peck_opt = _number(get(&cut, "peck_depth_mm")).filter(|p| *p > 0.0);
    let mut total_cut_s = 0.0;
    let mut count = 0usize;
    for raw_thread in threads {
        if !is_dict(raw_thread) {
            continue;
        }
        let thread = made_thread(raw_thread, None).unwrap_or_else(|_| raw_thread.clone());
        let (diameter, pitch) = match metric_thread(get(&thread, "size"), get(&thread, "thread_pitch")) {
            Ok(pair) => pair,
            Err(_) => {
                let d = nz(_number(get(full_tool, "diameter_mm"))).unwrap_or(6.0);
                let p = nz(_number(get(&tap_vals, "pitch_mm"))).unwrap_or(1.0);
                (d, p)
            }
        };
        let lead = nz(_number(get(&tap_vals, "lead_length_mm"))).unwrap_or(3.0 * pitch);
        let hole_depth = nz(_number(get(&thread, "hole_depth"))).unwrap_or(diameter * 2.0);
        let mut depth = nz(_number(get(&thread, "depth"))).unwrap_or(hole_depth);
        if truthy(get(&thread, "depth_assumed")) && !crate::milling_tapping::thread_is_open_exit(&thread) {
            if let Some(fitted) = blind_thread_depth(Some(hole_depth), Some(pitch), Some(diameter), Some(lead)) {
                depth = py_min2(depth, fitted);
            }
        }
        let stroke = py_max2(depth + lead + 2.0, pitch);
        let peck = peck_opt.filter(|p| depth > *p);
        let timed = tapping_seconds(diameter, pitch, stroke, vc, max_rpm, max_feed, peck)?;
        let secs = nz(_number(get(&timed, "seconds"))).unwrap_or(0.0);
        if secs > 0.0 {
            total_cut_s += secs;
            count += 1;
        }
    }
    if count == 0 || total_cut_s <= 0.0 {
        return Ok((0.0, 0.0, vec![], Some("The threading step has no valid thread parameters.".to_string())));
    }
    let rapid_s = (2.0 * (APPROACH_MM + _stock_height(stock, selector))
        + (count.saturating_sub(1) as f64) * 20.0)
        / rapid
        * 60.0;
    let rounded_cut = py_round(total_cut_s, 3);
    let rounded_rapid = py_round(rapid_s, 3);
    let mut rec = as_dict(&with_seconds(_tool_record(Some(full_tool)), rounded_cut))
        .cloned()
        .unwrap_or_default();
    rec.insert("tool_type".into(), json!("tap"));
    rec.insert("finishing".into(), json!(false));
    Ok((rounded_cut, rounded_rapid, vec![Value::Object(rec)], None))
}

fn formula_program_inner(
    plan: &Value,
    part: &Value,
    cutters: Option<&OwnedCutters>,
    cutting: Option<&Value>,
    rates: &Value,
    machine: Option<&Value>,
    removal_mm3: Option<f64>,
    face_rows: Option<&[Value]>,
    group: Option<&str>,
    iso: Option<&str>,
    quantity: i64,
    tolerance_mm: Option<f64>,
    fast_quote: bool,
) -> ScResult<Value> {
    use crate::cutting_data_model::milling_hole_seconds;
    use crate::milling_catalogue::{purchase_rule, PAYBACK};
    use crate::milling_cutting_data::over_limit_warning;
    use crate::milling_roughing::{cutting_for_group, power_limit, purchase_price, purchases, FACING_KINDS, ROUGHING_KINDS};
    let empty = Value::Object(Dict::new());
    let machine_v = machine.filter(|m| truthy(m)).unwrap_or(&empty);
    let values = if truthy(get(machine_v, "values")) { get(machine_v, "values").clone() } else { machine_v.clone() };
    let rapid = _number(get(&values, "rapid_rate_mm_min"));
    let change = _number(get(&values, "tool_change_seconds"));
    let (rapid, change) = match (nz(rapid), change) {
        (Some(r), Some(c)) => (r, c),
        _ => {
            return Ok(json!({"status": "unavailable", "basis": BASIS,
                             "reason": "The milling machine has no rapid speed or tool change time in Setup → Machines."}))
        }
    };
    let mut feeds = _Feeds::__init__(cutting, rates, Some(&values), group, tolerance_mm);
    if !truthy(&feeds.end_mill) {
        return Ok(json!({"status": "unavailable", "basis": BASIS, "reason": "The material has no end mill cutting data."}));
    }
    let cutter_items: Option<&[Value]> = cutters.map(|c| c.items.as_slice());
    let mills = _end_mills(cutter_items);
    let (full_cutting, assumed_data) = cutting_for_group(cutting, group);
    let (limit, power_assumed) = power_limit(Some(&values), group);
    let mut rough = Cutters::__init__(cutter_items, &full_cutting, rates, Some(&values), group);
    let context = cutters.and_then(|c| c.context.as_ref()).filter(|c| !c.is_null());
    let mut picks = Picks {
        payback: purchase_rule(context) == PAYBACK,
        context,
        iso,
        quantity,
        bought: Vec::new(),
        pending: Vec::new(),
    };
    let stock = or(get(plan, "stock"), &empty).clone();
    let mut rows: Vec<Value> = Vec::new();
    let mut other_volume = 0.0;
    let mut level_ops: Vec<(Value, usize)> = Vec::new();
    let mut assumed_scallop = false;
    let mut hole_assumed: IndexSet<String> = IndexSet::new();
    for operation in as_list(get(plan, "operations")) {
        let kind = get(operation, "operation_type").as_str().unwrap_or("").to_string();
        if kind.starts_with(TURNING_PREFIX) || SKIP_TYPES.contains(&kind.as_str()) || get(operation, "status").as_str() != Some("ready") {
            continue;
        }
        let params = or(get(operation, "params"), &empty).clone();
        let selector = if truthy(get(&params, "face_selector")) { py_str(get(&params, "face_selector")) } else { ">Z".to_string() };
        let index = rows.len();
        let mut row = json!({"id": get(operation, "id"), "label": get(operation, "label"), "kind": kind,
            "setup_rank": get(&params, "setup_rank"),
            "cutting_seconds": 0.0,
            "rapid_seconds": 2.0 * (APPROACH_MM + _stock_height(&stock, &selector)) / rapid * 60.0, "tools_used": []});
        if kind == "face_mill" {
            let depth = nz(_number(get(&params, "depth"))).unwrap_or(0.0);
            let area = _face_area(&stock, &selector);
            let facing = move |rough: &mut Cutters, tool: &Value| -> ScResult<Option<f64>> {
                let ap = py_min2(rough.depth(tool)?, depth);
                let found = if depth > 0.0 { rough.resolved(tool, Some(rough.width(tool, true)?), Some(ap), None)? } else { None };
                if !rough.ok(found.as_ref()) {
                    return Ok(None);
                }
                let found = found.unwrap();
                let feed = found.feed_mm_min;
                let passes = py_max2((depth / nz(found.ap_mm).unwrap_or(ap) - 1e-9).ceil(), 1.0);
                let ae = match nz(found.ae_mm) {
                    Some(ae) => ae,
                    None => rough.width(tool, true)?,
                };
                let path = passes * (area / ae + py_float(get(tool, "diameter_mm"))?);
                let seconds = path / feed * 60.0;
                // The spindle power limits a deep or wide cut too.
                Ok(Some(match nz(limit) {
                    Some(limit) => py_max2(seconds, area * depth / limit * 60.0),
                    None => seconds,
                }))
            };
            let unheld = rough.unheld.len();
            let tools = rough.of(FACING_KINDS, None, None, None)?;
            let timed = timed_of(&mut rough, tools, &facing)?;
            let chosen = match picks.pick(timed, &mut row, index) {
                Some(c) => Some(c),
                None => picks.stiffest_pick(&mut rough, unheld, &facing, &mut row, index)?,
            };
            if let Some((tool, seconds)) = chosen {
                set(&mut row, "cutting_seconds", num_f(seconds));
                other_volume += area * depth;
                set(&mut row, "tools_used", json!([with_seconds(_tool_record(Some(&tool)), seconds)]));
            } else {
                set(&mut row, "reason", json!("No end mill with cutting data for facing."));
            }
        } else if kind == "level_rough" {
            level_ops.push((operation.clone(), index));
        } else if kind == "finish_envelope" {
            let profile = or(get(&params, "profile"), &empty).clone();
            let mut outline = _polygon_length(or(get(&profile, "points"), &NONE))?;
            if outline <= 0.0 && get(&profile, "type").as_str() == Some("rect") {
                // A part with no exact outer profile has the box rectangle (machining_plan): its outline is the perimeter.
                outline = 2.0 * (nz(_number(get(&profile, "length"))).unwrap_or(0.0) + nz(_number(get(&profile, "width"))).unwrap_or(0.0));
            }
            // A two-sided profile (#1398) cuts its own half from each Z face, not the full height.
            let two_sided = if truthy(get(&params, "two_sided")) { _number(get(&params, "depth")) } else { None };
            let height = nz(two_sided).unwrap_or_else(|| _stock_height(&stock, &selector));
            // The radial cut of the profile is the stock allowance of the sides (one radial pass, at most the cutter).
            let allowance = py_max2(_side_allowance(plan, part, ">X"), _side_allowance(plan, part, ">Y"));
            let profiling = move |rough: &mut Cutters, tool: &Value| -> ScResult<Option<f64>> {
                let ap = if height > 0.0 { py_min2(rough.depth(tool)?, height) } else { rough.depth(tool)? };
                let ae = if allowance > 0.0 { Some(py_min2(allowance, py_float(get(tool, "diameter_mm"))?)) } else { None };
                let found = rough.resolved(tool, ae, Some(ap), Some(height))?;
                if !rough.ok(found.as_ref()) || outline <= 0.0 {
                    return Ok(None);
                }
                let found = found.unwrap();
                let passes = py_max2((height / nz(found.ap_mm).unwrap_or(ap) - 1e-9).ceil(), 1.0);
                // A cut narrower than the allowance (the deflection limit) takes more radial passes.
                let radial = match (nz(ae), nz(found.ae_mm)) {
                    (Some(ae), Some(cut)) => py_max2((ae / cut - 1e-9).ceil(), 1.0),
                    _ => 1.0,
                };
                Ok(Some(outline * passes * radial / found.feed_mm_min * 60.0))
            };
            // The plan's cutter for the inside corners of the outline (`max_tool_diameter`, a rest pass: #880, #1493).
            let unheld = rough.unheld.len();
            let tools = rough.of(ROUGHING_KINDS, _number(get(&params, "max_tool_diameter")), Some(height), Some(height))?;
            let timed = timed_of(&mut rough, tools, &profiling)?;
            let chosen = match picks.pick(timed, &mut row, index) {
                Some(c) => Some(c),
                None => picks.stiffest_pick(&mut rough, unheld, &profiling, &mut row, index)?,
            };
            if let Some((tool, seconds)) = chosen {
                set(&mut row, "cutting_seconds", num_f(seconds));
                set(&mut row, "tools_used", json!([with_seconds(_tool_record(Some(&tool)), seconds)]));
            } else {
                let text = if outline > 0.0 && !rough.of(ROUGHING_KINDS, None, None, None)?.is_empty() {
                    crate::milling_end_mill_rule::reason(height, None, None, false)
                } else {
                    "The outside profile has no outline or no end mill with cutting data.".to_string()
                };
                set(&mut row, "reason", json!(text));
            }
        } else if kind == "turned_profile" {
            // A shape across the axis after turning (#1350): its waste at the cutter's removal rate, then one finishing
            // pass of the milled outline at each pass depth.
            let volume = nz(_number(get(&params, "volume_mm3"))).unwrap_or(0.0);
            let outline = nz(_number(get(&params, "outline_mm"))).unwrap_or(0.0);
            let depth = nz(_number(get(&params, "depth"))).unwrap_or(0.0);
            let length = nz(_number(get(&params, "length"))).unwrap_or(depth);
            let shaping = move |rough: &mut Cutters, tool: &Value| -> ScResult<Option<f64>> {
                let (rate, ap) = rough.rate(tool, Some(length), false, Some(depth))?;
                let feed = rough.feed(tool, None, None)?;
                let (rate, feed) = match (nz(rate), nz(feed)) {
                    (Some(r), Some(f)) if r > 0.0 => (r, f),
                    _ => return Ok(None),
                };
                let ap = if ap != 0.0 { ap } else { rough.depth(tool)? };
                let passes = py_max2((length / ap - 1e-9).ceil(), 1.0);
                Ok(Some((volume / rate + outline * passes / feed) * 60.0))
            };
            let unheld = rough.unheld.len();
            // Prefer the explicit planned cutter when a gap step (e.g. `op55_side_corner` or `op56_side_profile`)
            // already selected one, so the priced program tool matches the review/plan tool 1:1.
            let planned_tool = if is_dict(get(&params, "tool")) && truthy(get(&params, "tool")) {
                Some(get(&params, "tool").clone())
            } else {
                None
            };
            let planned_is_form = planned_tool
                .as_ref()
                .and_then(|t| get_str(t, "category"))
                .is_some_and(|cat| cat == "corner_radius_end_mill" || cat == "ball_end_mill");
            let chosen = if let Some(ref tool) = planned_tool {
                if let Some(secs) = shaping(&mut rough, tool)? {
                    Some((tool.clone(), secs))
                } else if planned_is_form {
                    rough.relaxed = true;
                    let secs = shaping(&mut rough, tool)?;
                    rough.relaxed = false;
                    if let Some(s) = secs {
                        if let Some((_, f)) = rough.unheld.iter().rev().find(|(t, _)| t == tool) {
                            push_list(&mut row, "warnings", crate::milling_cutting_data::over_limit_warning(f)?);
                        }
                        Some((tool.clone(), s))
                    } else {
                        None
                    }
                } else {
                    let tools = rough.of(ROUGHING_KINDS, _number(get(&params, "max_tool_diameter")), Some(depth), None)?;
                    let timed = timed_of(&mut rough, tools, &shaping)?;
                    match picks.pick(timed, &mut row, index) {
                        Some(c) => Some(c),
                        None => picks.stiffest_pick(&mut rough, unheld, &shaping, &mut row, index)?,
                    }
                }
            } else {
                // A slot from the side takes no end mill wider than the slot (`max_tool_diameter`, d2o#2060).
                let tools = rough.of(ROUGHING_KINDS, _number(get(&params, "max_tool_diameter")), Some(depth), None)?;
                let timed = timed_of(&mut rough, tools, &shaping)?;
                match picks.pick(timed, &mut row, index) {
                    Some(c) => Some(c),
                    None => picks.stiffest_pick(&mut rough, unheld, &shaping, &mut row, index)?,
                }
            };
            if let Some((tool, seconds)) = chosen {
                set(&mut row, "cutting_seconds", num_f(seconds));
                other_volume += volume;
                set(&mut row, "tools_used", json!([with_seconds(_tool_record(Some(&tool)), seconds)]));
            } else {
                set(&mut row, "reason", json!(format!("No end mill with cutting data reaches {} mm for this shape.", fmt_g(depth))));
            }
        } else if kind == "axial_cone" {
            // A cone that the lathe hands to milling (d2o#1417): its waste at the planned end mill's removal rate, then a
            // z-level finishing contour of the mean circumference at the finishing step.
            let tool = if is_dict(get(&params, "tool")) { Some(get(&params, "tool").clone()) } else { None };
            let volume = nz(_number(get(&params, "volume_mm3"))).unwrap_or(0.0);
            let length = nz(_number(get(&params, "length"))).unwrap_or(0.0);
            let unheld = rough.unheld.len();
            let mut rate = match &tool {
                Some(t) => rough.rate(t, Some(length), false, None)?.0,
                None => None,
            };
            if let Some(t) = &tool {
                if !num_truthy(rate) && rough.unheld.len() > unheld {
                    // The planned end mill bends more than the limit: its least cut, with the warning (d2o#1680).
                    rough.relaxed = true;
                    let again = rough.rate(t, Some(length), false, None);
                    rough.relaxed = false;
                    rate = again?.0;
                    if num_truthy(rate) {
                        let last = rough.unheld.last().map(|(_, found)| found.clone());
                        if let Some(found) = last {
                            push_list(&mut row, "warnings", over_limit_warning(&found)?);
                        }
                    }
                }
            }
            let feed = match &tool {
                Some(t) => rough.feed(t, None, None)?,
                None => None,
            };
            match (&tool, nz(rate), nz(feed)) {
                (Some(t), Some(rate), Some(feed)) if truthy(t) => {
                    let passes = py_max2((length / nz(_number(get(&params, "finish_step_mm"))).unwrap_or(0.2) - 1e-9).ceil(), 1.0);
                    let seconds = (volume / rate + nz(_number(get(&params, "outline_mm"))).unwrap_or(0.0) * passes / feed) * 60.0;
                    set(&mut row, "cutting_seconds", num_f(seconds));
                    other_volume += volume;
                    set(&mut row, "tools_used", json!([with_seconds(_tool_record(Some(t)), seconds)]));
                }
                _ => set(&mut row, "reason", json!("The cone has no end mill with cutting data.")),
            }
        } else if POCKET_TYPES.contains(&kind.as_str())
            || (fast_quote && matches!(kind.as_str(), "pocket" | "slot_mill" | "keyway_milling"))
        {
            let warned = feeds.warnings.len();
            let (seconds, volume, tool, reason) = if truthy(get(&params, "pockets")) {
                _level_pockets_row(&params, &mills, &mut feeds)?
            } else {
                _pocket_row(&params, &mills, &mut feeds)?
            };
            if feeds.warnings.len() > warned {
                set(&mut row, "warnings", Value::Array(feeds.warnings[warned..].to_vec()));
            }
            match reason.filter(|r| !r.is_empty()) {
                Some(reason) => set(&mut row, "reason", json!(reason)),
                None => {
                    set(&mut row, "cutting_seconds", num_f(seconds));
                    other_volume += volume;
                    set(&mut row, "tools_used", json!([with_seconds(_tool_record(tool.as_ref()), seconds)]));
                }
            }
        } else if kind == "threading" || kind == "thread_milling" {
            if fast_quote || kind == "thread_milling" {
                let (cut_s, rapid_s, tools_used, reason) =
                    _fast_quote_tapping_row(&params, &stock, &selector, cutter_items, cutting, &values, rapid, group)?;
                if let Some(reason) = reason {
                    set(&mut row, "reason", json!(reason));
                    set(&mut row, "rapid_seconds", json!(0.0));
                } else {
                    set(&mut row, "cutting_seconds", num_f(cut_s));
                    set(&mut row, "rapid_seconds", num_f(rapid_s));
                    set(&mut row, "tools_used", Value::Array(tools_used));
                }
            } else {
                // A thread is priced by the threading rate of Setup (`_threading_cost_node`): no machine time here.
                set(&mut row, "rapid_seconds", json!(0.0));
            }
        } else if HOLE_TYPES.contains(&kind.as_str()) || ["semi_cylindrical_groove", "side_bore_rough", "side_bore_finish"].contains(&kind.as_str()) {
            let items: Vec<Value> = if HOLE_TYPES.contains(&kind.as_str()) {
                as_list(get(&params, "holes")).to_vec()
            } else {
                let mut one = as_dict(&params).cloned().unwrap_or_default();
                one.insert("id".into(), get(operation, "id").clone());
                vec![Value::Object(one)]
            };
            for hole in items.iter().filter(|h| is_dict(h)) {
                let share = if kind == "semi_cylindrical_groove" {
                    nz(_number(get(hole, "angular_span_deg"))).unwrap_or(360.0) / 360.0
                } else {
                    1.0
                };
                let mut input = as_dict(hole).cloned().unwrap_or_default();
                input.insert("method".into(), or(get(hole, "method"), get(&params, "method")).clone());
                input.insert("tool".into(), or(get(hole, "tool"), get(&params, "tool")).clone());
                let timed = milling_hole_seconds(&Value::Object(input), cutting, rates, Some(&values), group)?;
                hole_assumed.extend(as_list(get(&timed, "assumed")).iter().map(py_str));
                let seconds = match get(&timed, "seconds") {
                    Value::Null => {
                        set(&mut row, "reason", get(&timed, "reason").clone());
                        continue;
                    }
                    s => py_float(s)?,
                };
                let total = getf(&row, "cutting_seconds") + seconds * share;
                set(&mut row, "cutting_seconds", num_f(total));
                let diameter = nz(_number(get(hole, "diameter"))).unwrap_or(0.0);
                let depth = nz(_number(get(hole, "depth"))).unwrap_or(0.0);
                other_volume += std::f64::consts::PI / 4.0 * diameter.powf(2.0) * depth * share;
                let cut = if truthy(get(&timed, "cutting_seconds")) { py_float(get(&timed, "cutting_seconds"))? } else { 0.0 };
                push_list(&mut row, "tools_used", with_seconds(_tool_record(Some(or(get(hole, "tool"), get(&params, "tool")))), cut));
            }
        } else if kind == "countersink" {
            let tool = get(&params, "tool").clone();
            for item in as_list(get(&params, "countersinks")) {
                let major = nz(_number(get(item, "countersink_diameter"))).unwrap_or(0.0);
                let mut minor = nz(_number(get(item, "diameter"))).unwrap_or(0.0);
                let angle = nz(_number(get(item, "countersink_angle"))).unwrap_or(90.0);
                let mut depth = py_max2(major - minor, 0.0) / 2.0 / (angle / 2.0).to_radians().tan();
                if truthy(get(item, "spot")) {
                    // A spot drill cone (B6): the full cone from its point, on the surface of an undrilled hole.
                    minor = 0.0;
                    depth = major / 2.0 / (angle / 2.0).to_radians().tan();
                }
                let timed = milling_hole_seconds(
                    &json!({"method": "countersink", "diameter": major, "depth": depth, "tool": tool, "hole_diameter": minor}),
                    cutting,
                    rates,
                    Some(&values),
                    group,
                )?;
                hole_assumed.extend(as_list(get(&timed, "assumed")).iter().map(py_str));
                let seconds = match get(&timed, "seconds") {
                    Value::Null => {
                        set(&mut row, "reason", get(&timed, "reason").clone());
                        continue;
                    }
                    s => py_float(s)?,
                };
                let total = getf(&row, "cutting_seconds") + seconds;
                set(&mut row, "cutting_seconds", num_f(total));
                let cut = if truthy(get(&timed, "cutting_seconds")) { py_float(get(&timed, "cutting_seconds"))? } else { 0.0 };
                push_list(&mut row, "tools_used", with_seconds(_tool_record(Some(&tool)), cut));
            }
        } else if kind == "edge_break" {
            let tool = if is_dict(get(&params, "tool")) { Some(get(&params, "tool").clone()) } else { None };
            let length = nz(_number(get(&params, "length_mm"))).unwrap_or(0.0);
            let feed = match &tool {
                Some(t) if truthy(t) => feeds.feed(t, None, None)?,
                _ => None,
            };
            // A chamfer wider than the cone of its mill: one pass along the outline for each band (milling_edge_breaks).
            let passes = std::cmp::max(py_int(nz(_number(get(&params, "passes"))).unwrap_or(1.0))?, 1) as f64;
            match nz(feed) {
                Some(feed) if length > 0.0 => {
                    let seconds = passes * length / feed * 60.0;
                    set(&mut row, "cutting_seconds", num_f(seconds));
                    set(&mut row, "tools_used", json!([with_seconds(_tool_record(tool.as_ref()), seconds)]));
                }
                _ => set(&mut row, "reason", json!("The edge break has no mill with cutting data or no outline length.")),
            }
        } else if kind == "surface_finish" {
            // A 3D surface (d2o#1440): the face area ÷ the step-over that leaves the scallop height, at the feed of the
            // ball end mill. The roughing of the waste above the faces is level roughing.
            use crate::milling_surface_finish::scallop_step;
            let tool = if is_dict(get(&params, "tool")) { Some(get(&params, "tool").clone()) } else { None };
            let area = nz(_number(get(&params, "area_mm2"))).unwrap_or(0.0);
            let feed = match &tool {
                Some(t) if truthy(t) => feeds.feed(t, None, None)?,
                _ => None,
            };
            let scallop = _number(get(rates, "surface_scallop_mm"));
            if scallop.is_none() {
                assumed_scallop = true;
            }
            let step = match &tool {
                Some(t) if truthy(t) => scallop_step(py_float(get(t, "diameter_mm"))? / 2.0, nz(scallop).unwrap_or(SCALLOP_MM)),
                _ => 0.0,
            };
            match nz(feed) {
                Some(feed) if area > 0.0 && step > 0.0 => {
                    let seconds = area / step / feed * 60.0;
                    set(&mut row, "cutting_seconds", num_f(seconds));
                    let mut record = as_dict(&with_seconds(_tool_record(tool.as_ref()), seconds)).cloned().unwrap_or_default();
                    record.insert("finishing".into(), json!(true));
                    set(&mut row, "tools_used", json!([Value::Object(record)]));
                }
                _ => set(&mut row, "reason", json!("The 3D surface has no ball end mill with cutting data or no area.")),
            }
        } else {
            set(&mut row, "reason", json!(format!("We have no time formula yet for the step {}.", py_str(get(operation, "label")))));
        }
        rows.push(row);
    }
    // Level roughing: the waste left by the other steps, shared by the regions in proportion to their box volume.
    if !level_ops.is_empty() {
        let waste = py_max2(removal_mm3.filter(|v| *v != 0.0).unwrap_or(0.0) - other_volume, 0.0);
        let mut boxes: Vec<f64> = Vec::new();
        for (operation, _) in &level_ops {
            let params = or(get(operation, "params"), &empty);
            let mut total = 0.0;
            for level in items_if_list(get(params, "levels")) {
                if !is_dict(level) || items_if_list(get(level, "corners")).len() != 2 {
                    continue;
                }
                let corners = as_list(get(level, "corners"));
                let c0 = as_list(&corners[0]);
                let c1 = as_list(&corners[1]);
                let f = |v: &Value| py_float(v);
                total += (f(&c1[0])? - f(&c0[0])?).abs() * (f(&c1[1])? - f(&c0[1])?).abs() * nz(_number(get(level, "depth"))).unwrap_or(0.0);
            }
            boxes.push(if total != 0.0 { total } else { 1.0 });
        }
        let multiplier = nz(_number(get(rates, "finishing_multiplier"))).unwrap_or(1.0);
        let mut level_cache: Option<(crate::milling_step_document::Frame, crate::milling_step_document::PartFaces)> = None;
        let box_sum: f64 = boxes.iter().fold(0.0, |acc, b| acc + b);
        for ((operation, index), boxed) in level_ops.iter().zip(boxes.iter()) {
            let index = *index;
            let params = or(get(operation, "params"), &empty).clone();
            let volume = waste * boxed / box_sum;
            let level_depth = _number(get(&params, "depth"));
            let selector = if truthy(get(&params, "face_selector")) { py_str(get(&params, "face_selector")) } else { ">Z".to_string() };
            let width = _closed_width(&params, part, &selector)?;
            // A side setup reaches its levels through the stock allowance of that side (it stays until the outside
            // profile), as the plan's holes and SubCAD's level roughing (#878).
            let reach = level_depth.map(|d| d + _side_allowance(plan, part, &selector));
            // The one end mill rule (milling_end_mill_rule, d2o#2060): the flutes of a solid end mill cut the deepest
            // wall of the bands, the reach covers the full local depth (step_document.level_wall).
            let wall = _level_wall(&params, part, plan, &mut level_cache).unwrap_or_else(|| nz(level_depth).unwrap_or(0.0));
            let mut candidates = rough.of(ROUGHING_KINDS, width, reach, Some(wall))?;
            if candidates.is_empty() {
                candidates = rough.of(ROUGHING_KINDS, width, None, Some(wall))?;
            }
            if candidates.is_empty() {
                candidates = rough.of(&["end_mill"], None, None, Some(wall))?;
            }
            let roughing = move |rough: &mut Cutters, tool: &Value| -> ScResult<Option<f64>> {
                let (rate, _) = rough.rate(tool, level_depth, false, reach)?;
                Ok(match nz(rate) {
                    Some(rate) if rate > 0.0 => Some(volume / rate * 60.0 * multiplier),
                    _ => None,
                })
            };
            let unheld = rough.unheld.len();
            let timed = timed_of(&mut rough, candidates, &roughing)?;
            let mut row = std::mem::take(&mut rows[index]);
            let chosen = match picks.pick(timed, &mut row, index) {
                Some(c) => Some(c),
                None => picks.stiffest_pick(&mut rough, unheld, &roughing, &mut row, index)?,
            };
            match chosen {
                None => {
                    let text = if wall != 0.0 && rough.of(ROUGHING_KINDS, None, None, Some(wall))?.is_empty() {
                        crate::milling_end_mill_rule::reason(wall, None, None, false)
                    } else {
                        "No end mill with cutting data for level roughing.".to_string()
                    };
                    set(&mut row, "reason", json!(text));
                }
                Some((tool, seconds)) => {
                    set(&mut row, "cutting_seconds", num_f(seconds));
                    set(&mut row, "volume_mm3", num_f(py_round(volume, 3)));
                    set(&mut row, "tools_used", json!([with_seconds(_tool_record(Some(&tool)), seconds)]));
                }
            }
            rows[index] = row;
        }
    }
    // The payback rule: a catalogue cutter is bought when what it saves on all its steps, for the parts of the order,
    // pays its price (the cutter, its holder parts and its inserts).
    let mut by_tool: IndexMap<String, Vec<(usize, (Value, f64), f64)>> = IndexMap::new();
    for (index, bought, saving) in picks.pending.drain(..) {
        let key = py_str(or(get(&bought.0, "assembly_id"), get(&bought.0, "id")));
        by_tool.entry(key).or_default().push((index, bought, saving));
    }
    for steps in by_tool.values() {
        let tool = steps[0].1 .0.clone();
        let saved = steps.iter().fold(0.0, |acc, (_, _, saving)| acc + saving);
        if saved * (std::cmp::max(quantity, 1) as f64) < purchase_price(&tool, iso) {
            continue;
        }
        picks.bought.extend(purchases(&tool, iso));
        for (index, bought, _) in steps {
            let row = &mut rows[*index];
            set(row, "cutting_seconds", num_f(bought.1));
            set(row, "tools_used", json!([with_seconds(_tool_record(Some(&tool)), bought.1)]));
            set(row, "_chosen", json!([bought.0, bought.1]));
        }
    }
    // Holders are a resource of the job (d2o#2119): each tool keeps its own holder for the whole job.
    let mut bought = std::mem::take(&mut picks.bought);
    let holding = context.filter(|c| is_dict(c)).map(|c| get(c, "holding").clone()).unwrap_or(Value::Null);
    if truthy(&holding) {
        bought = _fit_holders(&mut rows, cutters, &holding, context.unwrap(), iso, quantity, bought)?;
    }
    // Finishing: the milled inside faces of the face check.
    if let Some(finish) = _finish_row(part, face_rows, &mills, &mut feeds, rapid)? {
        rows.push(finish);
    }
    let timed: Vec<&Value> = rows.iter().filter(|row| !truthy(get(row, "reason"))).collect();
    let sequence: Vec<String> = timed
        .iter()
        .filter_map(|row| as_list(get(row, "tools_used")).first())
        .filter(|tool| truthy(get(tool, "assembly_id")))
        .map(|tool| py_str(get(tool, "assembly_id")))
        .collect();
    let changes = (1..sequence.len()).filter(|index| sequence[*index] != sequence[index - 1]).count() as i64;
    let mut tools: IndexMap<String, Value> = IndexMap::new();
    for row in &timed {
        for used in as_list(get(row, "tools_used")) {
            // A finishing pass is a tool line of its own: the tool wear takes the finishing life for it (#1640).
            let mut key = if truthy(get(used, "assembly_id")) { py_str(get(used, "assembly_id")) } else { String::new() };
            if !key.is_empty() && truthy(get(used, "finishing")) {
                key.push_str(":finishing");
            }
            let entry = tools.entry(key).or_insert_with(|| with_seconds(used.clone(), 0.0));
            let total = getf(entry, "cutting_seconds") + if truthy(get(used, "cutting_seconds")) { py_float(get(used, "cutting_seconds"))? } else { 0.0 };
            set(entry, "cutting_seconds", num_f(total));
        }
    }
    let cutting_total = timed.iter().fold(0.0, |acc, row| acc + getf(row, "cutting_seconds"));
    let rapid_total = timed.iter().fold(0.0, |acc, row| acc + getf(row, "rapid_seconds"));
    let untooled = timed.iter().filter(|row| as_list(get(row, "tools_used")).is_empty()).fold(0.0, |acc, row| acc + getf(row, "cutting_seconds"));
    let mut operations = Vec::new();
    for row in &rows {
        let failed = truthy(get(row, "reason"));
        let mut op = Dict::new();
        op.insert("id".into(), get(row, "id").clone());
        op.insert("label".into(), get(row, "label").clone());
        if fast_quote && !get(row, "setup_rank").is_null() {
            op.insert("setup_rank".into(), get(row, "setup_rank").clone());
        }
        op.insert("status".into(), json!(if failed { "failed" } else { "ready" }));
        op.insert("cutting_seconds".into(), num_f(py_round(getf(row, "cutting_seconds"), 3)));
        op.insert("rapid_seconds".into(), num_f(py_round(getf(row, "rapid_seconds"), 3)));
        if failed {
            op.insert("reason".into(), get(row, "reason").clone());
        }
        if truthy(get(row, "tools_used")) {
            op.insert("tool".into(), as_list(get(row, "tools_used"))[0].clone());
        }
        if fast_quote {
            let mut assemblies: Vec<Value> = Vec::new();
            let mut grouped_tools: IndexMap<(String, bool), Dict> = IndexMap::new();
            for used in as_list(get(row, "tools_used")) {
                let asm = py_str(get(used, "assembly_id"));
                if asm.is_empty() {
                    continue;
                }
                let asm_v = json!(asm);
                if !assemblies.contains(&asm_v) {
                    assemblies.push(asm_v);
                }
                let is_finishing = truthy(get(used, "finishing"));
                let entry = grouped_tools.entry((asm.clone(), is_finishing)).or_insert_with(|| {
                    let mut m = Dict::new();
                    m.insert("assembly_id".into(), json!(asm));
                    m.insert("tool_type".into(), get(used, "tool_type").clone());
                    m.insert("diameter_mm".into(), get(used, "diameter_mm").clone());
                    m.insert("cutting_seconds".into(), json!(0.0));
                    m.insert("finishing".into(), json!(is_finishing));
                    if truthy(get(used, "cutter_id")) {
                        m.insert("cutter_id".into(), get(used, "cutter_id").clone());
                    }
                    m
                });
                let prev = entry.get("cutting_seconds").and_then(Value::as_f64).unwrap_or(0.0);
                let add = get(used, "cutting_seconds").as_f64().unwrap_or(0.0);
                entry.insert("cutting_seconds".into(), num_f(prev + add));
            }
            let tools_used: Vec<Value> = grouped_tools
                .into_values()
                .map(|mut m| {
                    let s = m.get("cutting_seconds").and_then(Value::as_f64).unwrap_or(0.0);
                    m.insert("cutting_seconds".into(), num_f(py_round(s, 3)));
                    Value::Object(m)
                })
                .collect();
            op.insert("assemblies".into(), Value::Array(assemblies));
            op.insert("tools_used".into(), Value::Array(tools_used));
        }
        if truthy(get(row, "holder_to_buy")) {
            op.insert("tool_to_buy".into(), get(row, "holder_to_buy").clone());
        }
        if has_key(row, "volume_mm3") {
            op.insert("volume_mm3".into(), get(row, "volume_mm3").clone());
        }
        if truthy(get(row, "warnings")) {
            op.insert("warnings".into(), get(row, "warnings").clone());
        }
        operations.push(Value::Object(op));
    }
    let mut warnings = Vec::new();
    for row in &rows {
        for warning in as_list(get(row, "warnings")) {
            let mut map = as_dict(warning).cloned().unwrap_or_default();
            map.insert("operation_id".into(), get(row, "id").clone());
            warnings.push(Value::Object(map));
        }
    }
    let change_seconds = changes as f64 * change;
    let mut result = Dict::new();
    result.insert("status".into(), json!(if !rows.is_empty() && timed.len() == rows.len() { "complete" } else { "incomplete" }));
    result.insert("basis".into(), json!(BASIS));
    result.insert("machine_code".into(), or(get(machine_v, "code"), get(machine_v, "machine_code")).clone());
    result.insert("operations".into(), Value::Array(operations));
    result.insert("cutting_seconds".into(), num_f(py_round(cutting_total, 3)));
    result.insert("rapid_seconds".into(), num_f(py_round(rapid_total, 3)));
    result.insert("tool_changes".into(), json!(changes));
    result.insert("tool_change_seconds".into(), num_f(py_round(change_seconds, 3)));
    result.insert("total_seconds".into(), num_f(py_round(cutting_total + rapid_total + change_seconds, 3)));
    result.insert(
        "tools".into(),
        Value::Array(
            tools
                .iter()
                .filter(|(key, _)| !key.is_empty())
                .map(|(_, tool)| with_seconds(tool.clone(), py_round(getf(tool, "cutting_seconds"), 3)))
                .collect(),
        ),
    );
    result.insert("untooled_cutting_seconds".into(), num_f(py_round(untooled, 3)));
    if !warnings.is_empty() {
        result.insert("warnings".into(), Value::Array(warnings));
    }
    let planned = as_list(get(or(get(plan, "coverage"), &NONE), "tools_to_procure")).to_vec();
    result.insert("tools_to_procure".into(), Value::Array(_merged_purchases(&planned, &bought)));
    let mut assumed: std::collections::BTreeSet<String> = assumed_data.into_iter().collect();
    if power_assumed {
        assumed.insert("spindle_power_kw".into());
    }
    if assumed_scallop {
        assumed.insert("surface_scallop_mm".into());
    }
    assumed.extend(feeds.assumed.iter().cloned());
    assumed.extend(rough.assumed.iter().cloned());
    assumed.extend(hole_assumed.into_iter());
    if !assumed.is_empty() {
        result.insert("assumed".into(), json!(assumed.into_iter().collect::<Vec<_>>()));
    }
    Ok(Value::Object(result))
}

// py: backend/app/services/milling_time.py::_fit_holders @ 9c84a522780c
/// `milling_holder_limit.fit_holders` on the steps of the formula; the purchases of the chosen catalogue tools
/// again when a step changed its tool, and a holder and a collet for each tool that still gets no holder.
pub fn _fit_holders(
    rows: &mut Vec<Value>,
    cutters: Option<&OwnedCutters>,
    holding: &Value,
    context: &Value,
    iso: Option<&str>,
    quantity: i64,
    bought: Vec<Value>,
) -> ScResult<Vec<Value>> {
    use crate::milling_holder_limit::{fit_holders, holder_purchase, tool_key};
    use crate::milling_job_tooling::shank_mm;
    use crate::milling_roughing::{choose, purchases};
    let mut by_assembly: IndexMap<String, Value> = IndexMap::new();
    for item in cutters.map(|c| c.items.as_slice()).unwrap_or(&[]) {
        by_assembly.insert(crate::milling_cutting_data::text_or_empty(or(get(item, "assembly_id"), get(item, "id"))), item.clone());
    }
    let tools_of = |row: &Value| -> Vec<Value> {
        if has_key(row, "_chosen") {
            return vec![as_list(get(row, "_chosen")).first().cloned().unwrap_or(Value::Null)];
        }
        as_list(get(row, "tools_used"))
            .iter()
            .filter_map(|used| get(used, "assembly_id").as_str().and_then(|key| by_assembly.get(key)).cloned())
            .collect()
    };
    let assign = |row: &mut Value, chosen: &(Value, f64)| {
        set(row, "_chosen", json!([chosen.0, chosen.1]));
        set(row, "cutting_seconds", num_f(chosen.1));
        set(row, "tools_used", json!([with_seconds(_tool_record(Some(&chosen.0)), chosen.1)]));
    };
    let chosen_keys = |rows: &Vec<Value>| -> Vec<String> {
        rows.iter()
            .filter(|row| has_key(row, "_chosen"))
            .map(|row| tool_key(as_list(get(row, "_chosen")).first().unwrap_or(&NONE)))
            .collect()
    };
    let before = chosen_keys(rows);
    let choose_rule = |timed: &[(Value, f64)]| choose(timed, Some(context), iso, quantity);
    let missing = fit_holders(rows, &tools_of, Some(holding), &choose_rule, &assign)?;
    let mut bought = bought;
    if chosen_keys(rows) != before {
        let mut tools: IndexMap<String, Value> = IndexMap::new();
        for row in rows.iter().filter(|row| has_key(row, "_chosen") && !truthy(get(row, "reason"))) {
            let tool = as_list(get(row, "_chosen")).first().cloned().unwrap_or(Value::Null);
            tools.insert(tool_key(&tool), tool);
        }
        bought = tools.values().flat_map(|tool| purchases(tool, iso)).collect();
    }
    let mut records: IndexMap<String, Value> = IndexMap::new();
    for item in as_list(get(holding, "cutters")) {
        records.insert(py_str(get(item, "id")), item.clone());
    }
    // Each tool in the magazine keeps its own holder: two tools of one shank size need two chucks and two collets.
    let mut holders: IndexMap<String, Value> = IndexMap::new();
    let empty = Value::Object(Dict::new());
    for (key, condition) in &missing {
        let shank = if truthy(get(condition, "shank_mm")) {
            Some(py_float(get(condition, "shank_mm"))?)
        } else {
            shank_mm(records.get(key).filter(|r| truthy(r)).unwrap_or(&empty))
        };
        let shank = nz(shank);
        for row in rows.iter_mut() {
            if tools_of(row).iter().any(|tool| tool_key(tool) == *key) && !truthy(get(row, "reason")) {
                let text = match shank {
                    Some(s) => format!("Tool to buy: a holder and a collet for the {} mm shank.", fmt_g(s)),
                    None => "Tool to buy: a holder.".to_string(),
                };
                set(row, "holder_to_buy", json!(text));
            }
        }
        if let Some(shank) = shank {
            let interface = if truthy(get(condition, "interface")) { py_str(get(condition, "interface")) } else { "BT40".to_string() };
            let rows_v = as_list(get(context, "holder_rows")).to_vec();
            for line in holder_purchase(&rows_v, shank, &interface, None)? {
                let entry = holders.entry(py_str(get(&line, "catalogue_id"))).or_insert_with(|| {
                    let mut map = as_dict(&line).cloned().unwrap_or_default();
                    map.insert("quantity".into(), json!(0));
                    Value::Object(map)
                });
                let quantity = get(entry, "quantity").as_i64().unwrap_or(0) + 1;
                set(entry, "quantity", json!(quantity));
            }
        }
    }
    bought.extend(holders.into_values());
    Ok(bought)
}

// py: backend/app/services/milling_time.py::_merged_purchases @ 3a2c1d128f78
/// The tools to buy of the plan and the roughing cutters chosen here, each catalogue row once.
pub fn _merged_purchases(planned: &[Value], chosen: &[Value]) -> Vec<Value> {
    let mut merged: IndexMap<String, Value> = IndexMap::new();
    for (position, item) in planned.iter().chain(chosen.iter()).enumerate() {
        if !is_dict(item) {
            continue;
        }
        let key_v = or(get(item, "catalogue_id"), get(item, "tool_key"));
        // Python `id(item)`: a key of its own for an item with no catalogue id or tool key.
        let key = if truthy(key_v) { py_str(key_v) } else { format!("\u{0}object:{position}") };
        merged.entry(key).or_insert_with(|| item.clone());
    }
    merged.into_values().collect()
}

// py: backend/app/services/milling_time.py::_level_wall @ d926f6b60803
/// The deepest band wall of a level roughing step (milling_step_document.level_wall); the part faces are made once
/// for the steps of a plan. None (the full step depth) when the plan or the part record has no level data.
pub fn _level_wall(
    params: &Value,
    part: &Value,
    plan: &Value,
    cache: &mut Option<(crate::milling_step_document::Frame, crate::milling_step_document::PartFaces)>,
) -> Option<f64> {
    use crate::milling_step_document::{level_faces, level_wall};
    if cache.is_none() {
        match level_faces(part, or(get(plan, "stock"), &NONE), or(get(plan, "finished_envelope"), &NONE)) {
            Ok(faces) => *cache = Some(faces),
            Err(_) => return None, // no level data: the full step depth, as before
        }
    }
    let (frame, faces) = cache.as_ref().unwrap();
    level_wall(params, faces, frame).ok().flatten()
}

// py: backend/app/services/milling_time.py::_closed_width @ feb406642ac6
/// The narrowest width of a level region that walls close on both sides (a slot): the roughing end mill must fit it.
/// A region open on a side takes any end mill: None.
pub fn _closed_width(params: &Value, part: &Value, selector: &str) -> ScResult<Option<f64>> {
    let tool_axis = axis_of(selector);
    let (first, second) = match tool_axis.as_str() {
        "z" => ("x", "y"),
        "x" => ("y", "z"),
        "y" => ("x", "z"),
        other => return Err(ScError::key_error(format!("'{other}'"))),
    };
    let planes: Vec<&Value> = as_list(get(part, "faces"))
        .iter()
        .filter(|face| {
            is_dict(face)
                && get(face, "type").as_str() == Some("plane")
                && matches!(get(face, "axis").as_str(), Some(a) if a == first || a == second)
                && _number(get(face, "coordinate")).is_some()
        })
        .collect();
    let mut widths: Vec<f64> = Vec::new();
    for level in items_if_list(get(params, "levels")) {
        let corners = if is_dict(level) { items_if_list(get(level, "corners")) } else { &[] };
        if corners.len() != 2 {
            continue;
        }
        for (index, axis) in [first, second].iter().enumerate() {
            let a = py_float(as_list(&corners[0]).get(index).unwrap_or(&NONE))?;
            let b = py_float(as_list(&corners[1]).get(index).unwrap_or(&NONE))?;
            let (low, high) = if b < a { (b, a) } else { (a, b) };
            let wall = |at: f64, facing: &str| -> ScResult<bool> {
                for face in &planes {
                    if get(face, "axis").as_str() == Some(axis)
                        && (py_float(get(face, "coordinate"))? - at).abs() <= 0.05
                        && crate::milling_cutting_data::text_or_empty(get(face, "outward_side")).starts_with(facing)
                    {
                        return Ok(true);
                    }
                }
                Ok(false)
            };
            // A wall on the low side faces + (into the region), a wall on the high side faces -.
            if wall(low, "+")? && wall(high, "-")? {
                widths.push(high - low);
            }
        }
    }
    let mut best: Option<f64> = None;
    for width in widths {
        best = Some(match best {
            Some(b) if !(width < b) => b,
            _ => width,
        });
    }
    Ok(best)
}

// py: backend/app/services/milling_time.py::_finish_row @ 010d61f9fbe4
/// One finishing pass over each milled inside face (floors and walls), with the largest owned solid end mill: a
/// roughing or an insert cutter does not finish (#1404).
pub fn _finish_row(part: &Value, face_rows: Option<&[Value]>, mills: &[Value], feeds: &mut _Feeds, rapid: f64) -> ScResult<Option<Value>> {
    use crate::milling_cutting_data::{over_limit_warning, stiffest};
    use crate::milling_roughing::is_solid_end_mill;
    let mills: Vec<Value> = mills.iter().filter(|mill| is_solid_end_mill(mill)).cloned().collect();
    let face_rows = match face_rows.filter(|rows| !rows.is_empty()) {
        Some(rows) if !mills.is_empty() => rows,
        _ => return Ok(None),
    };
    let box_v = or(get(part, "bounding_box"), &NONE).clone();
    let mut faces: IndexMap<String, &Value> = IndexMap::new();
    for face in items_if_list(get(part, "faces")).iter().filter(|f| is_dict(f)) {
        faces.insert(py_str(get(face, "id")), face);
    }
    let mut area = 0.0;
    for row in face_rows {
        let face = match faces.get(&py_str(get(row, "id"))) {
            Some(face) if get(row, "by").as_str() == Some("milling") && get(row, "status").as_str() == Some("made") => *face,
            _ => continue,
        };
        let axis = get(face, "axis").as_str();
        let coordinate = _number(get(face, "coordinate"));
        if get(face, "type").as_str() == Some("plane") && matches!(axis, Some("x") | Some("y") | Some("z")) {
            if let Some(coordinate) = coordinate {
                let axis = axis.unwrap();
                let on_box = ["min", "max"].iter().any(|side| {
                    (coordinate - nz(_number(get(&box_v, &format!("{axis}_{side}")))).unwrap_or(0.0)).abs() <= 0.05
                });
                if on_box {
                    continue;
                }
            }
        }
        area += nz(_number(get(face, "area"))).unwrap_or(0.0);
    }
    let tool = _mill_for(&mills, None, 0.0, None)?;
    let tool = match tool {
        Some(tool) if area > 0.0 => tool,
        _ => return Ok(None),
    };
    if !num_truthy(feeds.feed(&tool, None, None)?) {
        return Ok(None);
    }
    // The largest mill (owned first) that holds the finishing deflection limit (d2o#1680).
    let unheld = feeds.unheld.len();
    let rapid_seconds = 2.0 * APPROACH_MM / rapid * 60.0;
    let row = |tool: &Value, found: &Feeds, warnings: Vec<Value>| -> ScResult<Value> {
        // A wall finished in shallower passes (the deflection) has a smaller step.
        let step = py_min2(FINISH_STEP_RATIO * py_float(get(tool, "diameter_mm"))?, nz(found.ap_mm).unwrap_or(f64::INFINITY));
        let seconds = area / step / found.feed_mm_min * 60.0;
        let mut record = as_dict(&with_seconds(_tool_record(Some(tool)), seconds)).cloned().unwrap_or_default();
        record.insert("finishing".into(), json!(true));
        let mut out = Dict::new();
        out.insert("id".into(), json!("finish_faces"));
        out.insert("label".into(), json!("Finish the milled faces"));
        out.insert("kind".into(), json!("finish"));
        out.insert("cutting_seconds".into(), num_f(seconds));
        out.insert("rapid_seconds".into(), num_f(rapid_seconds));
        if !warnings.is_empty() {
            out.insert("warnings".into(), Value::Array(warnings));
        }
        out.insert("tools_used".into(), json!([Value::Object(record)]));
        Ok(Value::Object(out))
    };
    let mut ordered = mills.clone();
    owned_largest_first(&mut ordered)?;
    for tool in &ordered {
        let depth = feeds.depth(tool);
        let found = feeds.finishing(tool, depth, None)?;
        if let Some(found) = found.filter(|f| f.held) {
            return Ok(Some(row(tool, &found, vec![])?));
        }
    }
    // No mill holds the finishing limit: the stiffest one at its least cut, with the warning (d2o#1680).
    let tool = match stiffest(&feeds.unheld[unheld..]) {
        Some(tool) => tool,
        None => return Ok(None),
    };
    let found = feeds
        .unheld
        .iter()
        .rev()
        .find(|(item, _)| py_eq(item, &tool))
        .map(|(_, found)| found.clone())
        .ok_or_else(|| ScError::value_error("StopIteration: the stiffest cutter has no cut".to_string()))?;
    let warning = over_limit_warning(&found)?;
    Ok(Some(row(&tool, &found, vec![warning])?))
}
