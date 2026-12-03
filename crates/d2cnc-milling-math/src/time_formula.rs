//! Milling time by formula (`milling_time.py`, #1361 phase 2):
//! facing, level roughing, outside profile, turned profile, axial cone, pockets/slots/rest passes,
//! holes/grooves/bores, countersinks, outer edge breaks, 3D surface scallop finish, finishing passes,
//! rapids, tool changes, payback aggregation, warnings, assumed values, and `program_evidence` output.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::f64::consts::PI;

use serde_json::{json, Map, Value};

use crate::cutting_data::{
    machine_values, over_limit_warning, resolve, stiffest, Feeds, ResolveOptions,
    FINISH_ALLOWANCE_MM,
};
use crate::end_mill_rule::{pocket_fits, reason as end_mill_reason};
use crate::hole_methods::milling_hole_seconds;
use crate::roughing::{
    choose, compare, cutting_for_group, is_solid_end_mill, power_limit, purchase_price,
    purchase_rule, purchases, CompareResult, Cutters, FACING_KINDS, PAYBACK, ROUGHING_KINDS,
};
use crate::util::{fin_num, fmt_g, owned_cutter_id, round_dp, val_str};

pub const BASIS: &str = "formula";
pub const FACING_STEP_RATIO: f64 = 0.7;
pub const FINISH_STEP_RATIO: f64 = 0.5;
pub const APPROACH_MM: f64 = 50.0;
pub const SCALLOP_MM: f64 = 0.0125;

/// The step-over of a ball of `radius` that leaves `scallop` between two passes
/// (`milling_surface_finish.scallop_step`).
pub fn scallop_step(radius: f64, scallop: f64) -> f64 {
    let s = scallop.min(radius);
    2.0 * (s * (2.0 * radius - s)).max(0.0).sqrt()
}

/// Solid end-mill feed tracker for formula steps (`milling_time._Feeds`).
#[derive(Debug, Clone)]
pub struct FormulaFeeds {
    pub cutting: Value,
    pub rates: Value,
    pub machine: Value,
    pub group: Option<String>,
    pub tolerance: Option<f64>,
    pub assumed: HashSet<String>,
    pub unheld: Vec<(Value, Feeds)>,
    pub relaxed: bool,
    pub warnings: Vec<Value>,
}

impl FormulaFeeds {
    pub fn new(
        cutting: Option<&Value>,
        rates: Value,
        machine: Option<&Value>,
        group: Option<&str>,
        tolerance_mm: Option<f64>,
    ) -> Self {
        Self {
            cutting: cutting.cloned().unwrap_or_else(|| Value::Object(Map::new())),
            rates,
            machine: machine_values(machine),
            group: group.map(str::to_string),
            tolerance: tolerance_mm,
            assumed: HashSet::new(),
            unheld: Vec::new(),
            relaxed: false,
            warnings: Vec::new(),
        }
    }

    pub fn has_end_mill_data(&self) -> bool {
        self.cutting
            .get("end_mill")
            .and_then(Value::as_object)
            .map_or(false, |o| !o.is_empty())
    }

    pub fn resolved(
        &mut self,
        tool: &Value,
        ae: Option<f64>,
        ap: Option<f64>,
        reach: Option<f64>,
        finishing: bool,
    ) -> Option<Feeds> {
        let defl_key = if finishing {
            "finish_deflection_limit_mm"
        } else {
            "deflection_limit_mm"
        };
        let opts = ResolveOptions {
            operation: "mill",
            machine: Some(&self.machine),
            group: self.group.as_deref(),
            ae_mm: ae,
            ap_mm: ap,
            section_mm2: None,
            deflection_limit_mm: fin_num(self.rates.get(defl_key)),
            tolerance_mm: if finishing { self.tolerance } else { None },
            reach_mm: reach,
            chip_thinning: !finishing,
            finishing,
        };
        let found = resolve(Some(tool), Some(&self.cutting), &opts);
        if let Some(ref f) = found {
            for a in &f.assumed {
                self.assumed.insert(a.clone());
            }
            if !f.held {
                self.unheld.push((tool.clone(), f.clone()));
            }
        }
        found
    }

    pub fn ok(&self, found: Option<&Feeds>) -> bool {
        found.map_or(false, |f| f.held || self.relaxed)
    }

    pub fn finishing(&mut self, tool: &Value, ap: f64, reach: Option<f64>) -> Option<Feeds> {
        let diameter = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
        self.resolved(
            tool,
            Some(FINISH_ALLOWANCE_MM.min(diameter)),
            Some(ap.max(0.01)),
            reach,
            true,
        )
    }

    pub fn rpm(&mut self, tool: &Value) -> Option<f64> {
        self.resolved(tool, None, None, None, false).map(|f| f.rpm)
    }

    pub fn feed(&mut self, tool: &Value, ae: Option<f64>, ap: Option<f64>) -> Option<f64> {
        self.resolved(tool, ae, ap, None, false)
            .map(|f| f.feed_mm_min)
    }

    pub fn depth(&self, tool: &Value) -> f64 {
        let diameter = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
        let ratio = fin_num(self.rates.get("roughing_depth_ratio"))
            .filter(|&v| v != 0.0)
            .unwrap_or(1.0);
        let flute = fin_num(tool.get("flute_mm"))
            .filter(|&v| v != 0.0)
            .or_else(|| fin_num(tool.get("reach_mm")).filter(|&v| v != 0.0))
            .unwrap_or(diameter);
        (ratio * diameter).min(flute).max(0.1)
    }

    pub fn width(&self, tool: &Value) -> f64 {
        let ratio = fin_num(self.rates.get("roughing_width_ratio"))
            .filter(|&v| v != 0.0)
            .unwrap_or(0.5);
        ratio * fin_num(tool.get("diameter_mm")).unwrap_or(0.0)
    }
}

pub fn end_mills(cutters: Option<&[Value]>) -> Vec<Value> {
    let mut mills: Vec<Value> = cutters
        .unwrap_or(&[])
        .iter()
        .filter(|c| {
            c.get("category").and_then(Value::as_str) == Some("end_mill")
                && fin_num(c.get("diameter_mm")).unwrap_or(0.0) > 0.0
                && fin_num(c.get("flutes")).unwrap_or(0.0) > 0.0
        })
        .cloned()
        .collect();
    mills.sort_by(|a, b| {
        let ca = a.get("source").and_then(Value::as_str) == Some("catalogue");
        let cb = b.get("source").and_then(Value::as_str) == Some("catalogue");
        let da = fin_num(a.get("diameter_mm")).unwrap_or(0.0);
        let db = fin_num(b.get("diameter_mm")).unwrap_or(0.0);
        ca.cmp(&cb).then_with(|| (-da).total_cmp(&(-db)))
    });
    mills
}

fn mill_for<'a>(
    mills: &'a [Value],
    narrow: Option<f64>,
    wall: f64,
    limit: Option<f64>,
) -> Option<&'a Value> {
    let mut best_owned: Option<(f64, &'a Value)> = None;
    let mut best_any: Option<(f64, &'a Value)> = None;
    for m in mills {
        if !pocket_fits(m, narrow, wall, limit, false, None) {
            continue;
        }
        let d = fin_num(m.get("diameter_mm")).unwrap_or(0.0);
        if m.get("source").and_then(Value::as_str) != Some("catalogue") {
            if best_owned.map_or(true, |(bd, _)| d.total_cmp(&bd) != std::cmp::Ordering::Less) {
                best_owned = Some((d, m));
            }
        }
        if best_any.map_or(true, |(bd, _)| d.total_cmp(&bd) != std::cmp::Ordering::Less) {
            best_any = Some((d, m));
        }
    }
    best_owned.or(best_any).map(|(_, m)| m)
}

fn face_area(stock: &Value, selector: &str) -> f64 {
    let length = fin_num(stock.get("length")).unwrap_or(0.0);
    let width = fin_num(stock.get("width")).unwrap_or(0.0);
    let height = fin_num(stock.get("height"))
        .filter(|&v| v != 0.0)
        .or_else(|| fin_num(stock.get("thickness")))
        .unwrap_or(0.0);
    let axis = selector.chars().last().unwrap_or('z').to_ascii_lowercase();
    match axis {
        'x' => width * height,
        'y' => length * height,
        _ => length * width,
    }
}

fn stock_height(stock: &Value, selector: &str) -> f64 {
    if let Some(rest) = selector.strip_prefix('@') {
        let rot = rest.chars().next().unwrap_or('Z').to_ascii_lowercase();
        let l = fin_num(stock.get("length")).unwrap_or(0.0);
        let w = fin_num(stock.get("width")).unwrap_or(0.0);
        let h = fin_num(stock.get("height")).unwrap_or(0.0);
        return match rot {
            'z' => l.max(w),
            'y' => l.max(h),
            'x' => w.max(h),
            _ => h,
        };
    }
    let axis = selector.chars().last().unwrap_or('z').to_ascii_lowercase();
    let key = match axis {
        'x' => "length",
        'y' => "width",
        _ => "height",
    };
    fin_num(stock.get(key)).unwrap_or(0.0)
}

#[inline]
fn extract_point_xy(p: &Value) -> Option<(f64, f64)> {
    let arr = p.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    Some((fin_num(Some(&arr[0]))?, fin_num(Some(&arr[1]))?))
}

pub fn polygon_length(points: &[Value]) -> f64 {
    let mut first: Option<(f64, f64)> = None;
    let mut prev: Option<(f64, f64)> = None;
    let mut count = 0usize;
    let mut sum = 0.0;
    for p in points {
        let Some(cur) = extract_point_xy(p) else {
            continue;
        };
        if let Some(pr) = prev {
            // math.dist: the CPython correctly rounded hypot, not the C library hypot of f64::hypot.
            sum += sc_py::py_hypot(cur.0 - pr.0, cur.1 - pr.1);
        } else {
            first = Some(cur);
        }
        prev = Some(cur);
        count += 1;
    }
    if count <= 1 {
        return 0.0;
    }
    let (Some(f), Some(last)) = (first, prev) else {
        return 0.0;
    };
    sum + sc_py::py_hypot(f.0 - last.0, f.1 - last.1)
}

pub fn polygon_area(points: &[Value]) -> f64 {
    let mut first: Option<(f64, f64)> = None;
    let mut prev: Option<(f64, f64)> = None;
    let mut count = 0usize;
    let mut sum = 0.0;
    for p in points {
        let Some(cur) = extract_point_xy(p) else {
            continue;
        };
        if let Some(pr) = prev {
            sum += pr.0 * cur.1 - cur.0 * pr.1;
        } else {
            first = Some(cur);
        }
        prev = Some(cur);
        count += 1;
    }
    if count <= 2 {
        return 0.0;
    }
    let (Some(f), Some(last)) = (first, prev) else {
        return 0.0;
    };
    (sum + (last.0 * f.1 - f.0 * last.1)).abs() / 2.0
}

/// Time a pocket or slot (`milling_time._pocket_row`).
pub fn pocket_row(
    params: &Value,
    mills: &[Value],
    feeds: &mut FormulaFeeds,
) -> (f64, f64, Option<Value>, Option<String>) {
    let length = fin_num(params.get("length")).unwrap_or(0.0);
    let width = fin_num(params.get("width")).unwrap_or(0.0);
    let depth = fin_num(params.get("depth")).unwrap_or(0.0);
    let points = params
        .get("profile")
        .and_then(|p| p.get("points"))
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let poly_a = polygon_area(points);
    let area = if poly_a > 0.0 { poly_a } else { length * width };
    let narrow = match (length > 0.0, width > 0.0) {
        (true, true) => Some(length.min(width)),
        (true, false) => Some(length),
        (false, true) => Some(width),
        (false, false) => None,
    };
    if area <= 0.0 || depth <= 0.0 || narrow.is_none() {
        return (0.0, 0.0, None, Some("The pocket has no size.".to_string()));
    }
    let narrow_val = narrow.unwrap();
    let limit = fin_num(params.get("max_tool_diameter"));
    let Some(first_tool) = mill_for(mills, Some(narrow_val), depth, limit).cloned() else {
        return (
            0.0,
            0.0,
            None,
            Some(end_mill_reason(depth, Some(narrow_val), None, false)),
        );
    };
    if feeds.feed(&first_tool, None, None).is_none() {
        return (
            0.0,
            0.0,
            None,
            Some("No end mill with cutting data for the pocket.".to_string()),
        );
    }
    let poly_l = polygon_length(points);
    let outline = if poly_l > 0.0 {
        poly_l
    } else {
        2.0 * (length + width)
    };
    let volume = area * depth;
    let unheld_start = feeds.unheld.len();

    let mut ordered: Vec<&Value> = mills
        .iter()
        .filter(|m| pocket_fits(m, Some(narrow_val), depth, limit, false, None))
        .collect();
    ordered.sort_by(|a, b| {
        let ca = a.get("source").and_then(Value::as_str) == Some("catalogue");
        let cb = b.get("source").and_then(Value::as_str) == Some("catalogue");
        let da = fin_num(a.get("diameter_mm")).unwrap_or(0.0);
        let db = fin_num(b.get("diameter_mm")).unwrap_or(0.0);
        ca.cmp(&cb).then_with(|| (-da).total_cmp(&(-db)))
    });

    let is_rest = fin_num(params.get("rest_from_diameter")).map_or(false, |v| v != 0.0);

    let time_tool = |tool: &Value, feeds: &mut FormulaFeeds| -> Option<(f64, f64, Vec<Feeds>)> {
        feeds.feed(tool, None, None)?;
        let diameter = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
        let step = feeds.depth(tool).min(depth);
        let finish = feeds.finishing(tool, step, Some(depth))?;
        if !feeds.ok(Some(&finish)) {
            return None;
        }
        let fin_step = finish.ap_mm.filter(|&v| v != 0.0).unwrap_or(step).min(step);
        let finish_passes = ((depth / fin_step) - 1e-9).ceil().max(1.0);
        if is_rest {
            return Some((
                outline * finish_passes / finish.feed_mm_min * 60.0,
                0.0,
                vec![finish],
            ));
        }
        let engaged = if diameter >= narrow_val - 1e-6 {
            narrow_val.min(diameter)
        } else {
            feeds.width(tool)
        };
        let cut = feeds.resolved(tool, Some(engaged), Some(step), Some(depth), false);
        if let Some(ref c) = cut {
            if !feeds.ok(Some(c)) {
                return None;
            }
        }
        let (rough_feed, eff_step, eff_engaged) = match &cut {
            Some(c) => (
                c.feed_mm_min,
                c.ap_mm.filter(|&v| v != 0.0).unwrap_or(step),
                c.ae_mm.filter(|&v| v != 0.0).unwrap_or(engaged),
            ),
            None => (finish.feed_mm_min, step, engaged),
        };
        let passes = ((depth / eff_step) - 1e-9).ceil().max(1.0).max(finish_passes);
        let roughing = volume / (eff_engaged * eff_step * rough_feed) * 60.0;
        let finishing = outline * passes / finish.feed_mm_min * 60.0;
        let mut cuts = vec![finish];
        if let Some(c) = cut {
            cuts.push(c);
        }
        Some((roughing + finishing, volume, cuts))
    };

    for tool in ordered {
        if let Some((sec, vol, _)) = time_tool(tool, feeds) {
            return (sec, vol, Some(tool.clone()), None);
        }
    }

    if let Some(tool) = stiffest(&feeds.unheld[unheld_start..]).cloned() {
        feeds.relaxed = true;
        let found = time_tool(&tool, feeds);
        feeds.relaxed = false;
        if let Some((sec, vol, cuts)) = found {
            if let Some(worst) = cuts.iter().max_by(|a, b| {
                let ra = a.deflection_mm.unwrap_or(0.0) / a.deflection_limit_mm.unwrap_or(1.0);
                let rb = b.deflection_mm.unwrap_or(0.0) / b.deflection_limit_mm.unwrap_or(1.0);
                ra.total_cmp(&rb)
            }) {
                feeds.warnings.push(over_limit_warning(worst));
            }
            return (sec, vol, Some(tool), None);
        }
    }

    (
        0.0,
        0.0,
        None,
        Some("No end mill with cutting data for the pocket.".to_string()),
    )
}

/// Time a pocket step by levels (rough of a 3D cavity, `milling_time._level_pockets_row`).
pub fn level_pockets_row(
    params: &Value,
    mills: &[Value],
    feeds: &mut FormulaFeeds,
) -> (f64, f64, Option<Value>, Option<String>) {
    let pockets: Vec<&Value> = params
        .get("pockets")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter(|p| p.is_object()).collect())
        .unwrap_or_default();
    if pockets.is_empty() {
        return (0.0, 0.0, None, Some("The pocket has no size.".to_string()));
    }
    let narrow = pockets
        .iter()
        .map(|p| {
            let l = fin_num(p.get("length")).unwrap_or(0.0);
            let w = fin_num(p.get("width")).unwrap_or(0.0);
            l.min(w)
        })
        .fold(f64::INFINITY, f64::min);
    let deepest = pockets
        .iter()
        .map(|p| fin_num(p.get("depth")).unwrap_or(0.0))
        .fold(0.0_f64, f64::max);
    if narrow <= 0.0 || !narrow.is_finite() || deepest <= 0.0 {
        return (0.0, 0.0, None, Some("The pocket has no size.".to_string()));
    }
    let fitting: Vec<Value> = mills
        .iter()
        .filter(|m| pocket_fits(m, Some(narrow), deepest, None, false, None))
        .cloned()
        .collect();
    if fitting.is_empty() {
        return (
            0.0,
            0.0,
            None,
            Some(end_mill_reason(deepest, Some(narrow), None, false)),
        );
    }
    let mut seconds = 0.0;
    let mut volume = 0.0;
    let mut used: Option<Value> = None;
    for pocket in pockets {
        let depth = fin_num(pocket.get("depth")).unwrap_or(0.0);
        let band = fin_num(pocket.get("band_mm"))
            .filter(|&v| v != 0.0)
            .unwrap_or(depth)
            .min(depth);
        let mut p_copy = pocket.clone();
        if let Some(obj) = p_copy.as_object_mut() {
            obj.insert("depth".to_string(), json!(depth));
        }
        let found = pocket_row(&p_copy, &fitting, feeds);
        if found.3.is_some() {
            return found;
        }
        let share = if depth > 0.0 { band / depth } else { 0.0 };
        seconds += found.0 * share;
        volume += found.1 * share;
        if used.is_none() {
            used = found.2;
        }
    }
    (seconds, volume, used, None)
}

fn tool_record(tool: Option<&Value>) -> Value {
    let empty = Value::Object(Map::new());
    let t = tool.unwrap_or(&empty);
    let cutter = owned_cutter_id(t);
    let asm_id = val_str(
        t.get("assembly_id")
            .filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty()))
            .or_else(|| t.get("id")),
    );
    let mut map = Map::new();
    map.insert("assembly_id".to_string(), json!(asm_id));
    map.insert(
        "tool_type".to_string(),
        t.get("category").cloned().unwrap_or(Value::Null),
    );
    if let Some(cid) = cutter {
        map.insert("cutter_id".to_string(), json!(cid));
    }
    map.insert(
        "diameter_mm".to_string(),
        fin_num(t.get("diameter_mm"))
            .map(|v| json!(v))
            .unwrap_or(Value::Null),
    );
    if let Some(cat_id) = t.get("catalogue_id").filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty())) {
        map.insert("catalogue_id".to_string(), cat_id.clone());
    }
    if let Some(name) = t.get("name").filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty())) {
        map.insert("name".to_string(), name.clone());
    }
    if let Some(r) = fin_num(t.get("reach_mm")).filter(|&v| v != 0.0) {
        map.insert("reach_mm".to_string(), json!(r));
    }
    map.insert(
        "source".to_string(),
        json!(if t.get("source").and_then(Value::as_str) == Some("catalogue") {
            "catalogue"
        } else {
            "owned"
        }),
    );
    Value::Object(map)
}

fn side_allowance(stock: &Value, part: &Value, selector: &str) -> f64 {
    let axis = selector.chars().last().unwrap_or('z').to_ascii_lowercase();
    let extent_key = match axis {
        'x' => "length",
        'y' => "width",
        _ => return 0.0,
    };
    let box_obj = part.get("bounding_box").and_then(Value::as_object);
    let low = box_obj.and_then(|b| fin_num(b.get(&format!("{axis}_min"))));
    let high = box_obj.and_then(|b| fin_num(b.get(&format!("{axis}_max"))));
    let stock_ext = fin_num(stock.get(extent_key));
    match (stock_ext, low, high) {
        (Some(s), Some(lo), Some(hi)) => ((s - (hi - lo)) / 2.0).max(0.0),
        _ => 0.0,
    }
}

/// Narrowest width of a level region closed by walls on both sides (`milling_time._closed_width`).
///
/// Pre-indexes planar faces per transverse axis sorted by coordinate so each level wall lookup
/// runs in O(log P) via binary search instead of O(L × P) linear face scans.
pub fn closed_width(params: &Value, part: &Value, selector: &str) -> Option<f64> {
    let tool_axis = selector.chars().last().unwrap_or('z').to_ascii_lowercase();
    let (first, second) = match tool_axis {
        'x' => ("y", "z"),
        'y' => ("x", "z"),
        _ => ("x", "y"),
    };
    let mut axis_planes: [Vec<(f64, bool, bool)>; 2] = [Vec::new(), Vec::new()];
    if let Some(arr) = part.get("faces").and_then(Value::as_array) {
        for f in arr {
            if !f.is_object() || f.get("type").and_then(Value::as_str) != Some("plane") {
                continue;
            }
            let axis_idx = match f.get("axis").and_then(Value::as_str) {
                Some(a) if a == first => 0,
                Some(a) if a == second => 1,
                _ => continue,
            };
            let Some(coord) = fin_num(f.get("coordinate")) else {
                continue;
            };
            let outward = f
                .get("outward_side")
                .and_then(Value::as_str)
                .unwrap_or("");
            let is_plus = outward.starts_with('+');
            let is_minus = outward.starts_with('-');
            if is_plus || is_minus {
                axis_planes[axis_idx].push((coord, is_plus, is_minus));
            }
        }
    }
    for bucket in &mut axis_planes {
        bucket.sort_by(|a, b| a.0.total_cmp(&b.0));
    }

    let has_wall = |axis_idx: usize, at: f64, want_plus: bool| -> bool {
        let bucket = &axis_planes[axis_idx];
        let lo = at - 0.05 - 1e-12;
        let hi = at + 0.05 + 1e-12;
        let start = bucket.partition_point(|&(c, _, _)| c < lo);
        for &(coord, is_plus, is_minus) in &bucket[start..] {
            if coord > hi {
                break;
            }
            if (coord - at).abs() <= 0.05 && if want_plus { is_plus } else { is_minus } {
                return true;
            }
        }
        false
    };

    let mut min_width: Option<f64> = None;
    for level in params
        .get("levels")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[])
    {
        let Some(corners) = level.get("corners").and_then(Value::as_array) else {
            continue;
        };
        if corners.len() != 2 {
            continue;
        }
        let (Some(c0), Some(c1)) = (corners[0].as_array(), corners[1].as_array()) else {
            continue;
        };
        if c0.len() < 2 || c1.len() < 2 {
            continue;
        }
        for index in 0..2 {
            let (Some(v0), Some(v1)) = (fin_num(Some(&c0[index])), fin_num(Some(&c1[index])))
            else {
                continue;
            };
            let (low, high) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
            if has_wall(index, low, true) && has_wall(index, high, false) {
                let w = high - low;
                min_width = Some(match min_width {
                    None => w,
                    Some(cur) => cur.min(w),
                });
            }
        }
    }
    min_width
}

/// Finishing pass over milled inside faces (`milling_time._finish_row`).
pub fn finish_row(
    part: &Value,
    face_rows: Option<&[Value]>,
    mills: &[Value],
    feeds: &mut FormulaFeeds,
    rapid: f64,
) -> Option<Value> {
    let face_rows = face_rows?;
    let solid_mills: Vec<Value> = mills
        .iter()
        .filter(|m| is_solid_end_mill(m))
        .cloned()
        .collect();
    if face_rows.is_empty() || solid_mills.is_empty() {
        return None;
    }
    let bbox = part.get("bounding_box").and_then(Value::as_object);
    let mut faces_by_id: HashMap<String, &Value> = HashMap::new();
    if let Some(arr) = part.get("faces").and_then(Value::as_array) {
        for f in arr {
            if f.is_object() {
                faces_by_id.insert(val_str(f.get("id")), f);
            }
        }
    }
    let mut area = 0.0;
    for row in face_rows {
        if row.get("by").and_then(Value::as_str) != Some("milling")
            || row.get("status").and_then(Value::as_str) != Some("made")
        {
            continue;
        }
        let Some(face) = faces_by_id.get(&val_str(row.get("id"))) else {
            continue;
        };
        let axis = face.get("axis").and_then(Value::as_str);
        let coord = fin_num(face.get("coordinate"));
        let on_box = face.get("type").and_then(Value::as_str) == Some("plane")
            && matches!(axis, Some("x" | "y" | "z"))
            && coord.is_some()
            && ["min", "max"].iter().any(|side| {
                let bound = bbox
                    .and_then(|b| fin_num(b.get(&format!("{}_{side}", axis.unwrap()))))
                    .unwrap_or(0.0);
                (coord.unwrap() - bound).abs() <= 0.05
            });
        if on_box {
            continue;
        }
        area += fin_num(face.get("area")).unwrap_or(0.0);
    }
    let first_tool = mill_for(&solid_mills, None, 0.0, None)?.clone();
    if area <= 0.0 || feeds.feed(&first_tool, None, None).is_none() {
        return None;
    }

    let unheld_start = feeds.unheld.len();
    let rapid_seconds = 2.0 * APPROACH_MM / rapid * 60.0;
    let build_row = |tool: &Value, found: &Feeds, warnings: Vec<Value>| -> Value {
        let diam = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
        let step = (FINISH_STEP_RATIO * diam).min(found.ap_mm.unwrap_or(f64::INFINITY));
        let seconds = area / step / found.feed_mm_min * 60.0;
        let mut tr = tool_record(Some(tool));
        if let Some(obj) = tr.as_object_mut() {
            obj.insert("cutting_seconds".to_string(), json!(seconds));
            obj.insert("finishing".to_string(), json!(true));
        }
        let mut m = Map::new();
        m.insert("id".to_string(), json!("finish_faces"));
        m.insert("label".to_string(), json!("Finish the milled faces"));
        m.insert("kind".to_string(), json!("finish"));
        m.insert("cutting_seconds".to_string(), json!(seconds));
        m.insert("rapid_seconds".to_string(), json!(rapid_seconds));
        if !warnings.is_empty() {
            m.insert("warnings".to_string(), Value::Array(warnings));
        }
        m.insert("tools_used".to_string(), json!([tr]));
        Value::Object(m)
    };

    let mut ordered = solid_mills;
    ordered.sort_by(|a, b| {
        let ca = a.get("source").and_then(Value::as_str) == Some("catalogue");
        let cb = b.get("source").and_then(Value::as_str) == Some("catalogue");
        let da = fin_num(a.get("diameter_mm")).unwrap_or(0.0);
        let db = fin_num(b.get("diameter_mm")).unwrap_or(0.0);
        ca.cmp(&cb).then_with(|| (-da).total_cmp(&(-db)))
    });

    for tool in &ordered {
        let d = feeds.depth(tool);
        if let Some(found) = feeds.finishing(tool, d, None) {
            if found.held {
                return Some(build_row(tool, &found, Vec::new()));
            }
        }
    }

    let stiff_tool = stiffest(&feeds.unheld[unheld_start..])?.clone();
    let found = feeds
        .unheld
        .iter()
        .rev()
        .find(|(item, _)| item == &stiff_tool)?
        .1
        .clone();
    Some(build_row(&stiff_tool, &found, vec![over_limit_warning(&found)]))
}

fn merged_purchases(planned: &[Value], chosen: &[Value]) -> Vec<Value> {
    let mut keys: Vec<String> = Vec::new();
    let mut merged: HashMap<String, Value> = HashMap::new();
    for (idx, item) in planned.iter().chain(chosen.iter()).enumerate() {
        if !item.is_object() {
            continue;
        }
        let key = item
            .get("catalogue_id")
            .filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty()))
            .or_else(|| {
                item.get("tool_key")
                    .filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty()))
            })
            .map(|v| val_str(Some(v)))
            .unwrap_or_else(|| format!("__anon_{idx}"));
        if !merged.contains_key(&key) {
            keys.push(key.clone());
            merged.insert(key, item.clone());
        }
    }
    keys.into_iter().filter_map(|k| merged.remove(&k)).collect()
}

/// Input bundle for `formula_program`.
#[derive(Debug, Clone)]
pub struct FormulaInput<'a> {
    pub plan: &'a Value,
    pub part: &'a Value,
    pub cutters: Option<&'a [Value]>,
    pub context: Option<&'a Value>,
    pub cutting: Option<&'a Value>,
    pub rates: &'a Value,
    pub machine: Option<&'a Value>,
    pub removal_mm3: Option<f64>,
    pub face_rows: Option<&'a [Value]>,
    pub group: Option<&'a str>,
    pub iso: Option<&'a str>,
    pub quantity: i64,
    pub tolerance_mm: Option<f64>,
    pub level_walls: Option<&'a HashMap<String, f64>>,
}

struct StepRow {
    id: String,
    label: String,
    cutting_seconds: f64,
    rapid_seconds: f64,
    tools_used: Vec<Value>,
    reason: Option<String>,
    volume_mm3: Option<f64>,
    warnings: Vec<Value>,
    holder_to_buy: Option<String>,
}

/// Compute the full milling formula timing and `program_evidence`-compatible output
/// (`milling_time.formula_program`).
pub fn formula_program(input: &FormulaInput<'_>) -> Value {
    let values = machine_values(input.machine);
    let rapid = fin_num(values.get("rapid_rate_mm_min")).filter(|&v| v > 0.0);
    let change = fin_num(values.get("tool_change_seconds"));
    let (Some(rapid), Some(change)) = (rapid, change) else {
        return json!({
            "status": "unavailable",
            "basis": BASIS,
            "reason": "The milling machine has no rapid speed or tool change time in Setup → Machines."
        });
    };

    let mut feeds = FormulaFeeds::new(
        input.cutting,
        input.rates.clone(),
        Some(&values),
        input.group,
        input.tolerance_mm,
    );
    if !feeds.has_end_mill_data() {
        return json!({
            "status": "unavailable",
            "basis": BASIS,
            "reason": "The material has no end mill cutting data."
        });
    }

    let mills = end_mills(input.cutters);
    let (full_cutting, assumed_data) = cutting_for_group(input.cutting, input.group);
    let (limit, power_assumed) = power_limit(Some(&values), input.group);
    let mut rough = Cutters::new(
        input.cutters,
        full_cutting,
        input.rates.clone(),
        Some(&values),
        input.group,
    );
    let context = input.context;
    let payback = purchase_rule(context) == PAYBACK;
    let mut bought: Vec<Value> = Vec::new();
    let mut pending: Vec<(usize, CompareResult)> = Vec::new();

    let pick = |timed_raw: Vec<(Value, Option<f64>)>,
                row_idx: usize,
                bought: &mut Vec<Value>,
                pending: &mut Vec<(usize, CompareResult)>|
     -> Option<(Value, f64)> {
        let timed: Vec<(Value, f64)> = timed_raw
            .into_iter()
            .filter_map(|(t, s)| s.map(|v| (t, v)))
            .collect();
        let chosen = if payback {
            let found = compare(&timed, context, input.iso);
            let res = found.owned.clone().or_else(|| found.bought.clone());
            if found.owned.is_some()
                && found.bought.is_some()
                && found.saving.map_or(false, |s| s > 1e-9)
            {
                pending.push((row_idx, found));
            }
            res
        } else {
            choose(&timed, context, input.iso, input.quantity)
        };
        if let Some((ref tool, _)) = chosen {
            if tool.get("source").and_then(Value::as_str) == Some("catalogue") {
                bought.extend(purchases(tool, input.iso));
            }
        }
        chosen
    };

    let stock = input
        .plan
        .get("stock")
        .filter(|v| v.is_object())
        .cloned()
        .unwrap_or_else(|| Value::Object(Map::new()));
    let empty_ops = Vec::new();
    let plan_ops = input
        .plan
        .get("operations")
        .and_then(Value::as_array)
        .unwrap_or(&empty_ops);

    let mut rows: Vec<StepRow> = Vec::new();
    let mut other_volume = 0.0;
    let mut level_ops: Vec<(Value, usize)> = Vec::new();
    let mut assumed_scallop = false;
    let mut hole_assumed: HashSet<String> = HashSet::new();

    for operation in plan_ops {
        let kind = val_str(operation.get("operation_type"));
        let status = operation
            .get("status")
            .and_then(Value::as_str)
            .unwrap_or("ready");
        if kind.starts_with("turn_") || kind == "final_step_geometry" || status != "ready" {
            continue;
        }
        let params = operation
            .get("params")
            .filter(|v| v.is_object())
            .cloned()
            .unwrap_or_else(|| Value::Object(Map::new()));
        let selector = params
            .get("face_selector")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or(">Z")
            .to_string();

        let row_idx = rows.len();
        let mut row = StepRow {
            id: val_str(operation.get("id")),
            label: val_str(operation.get("label")),
            cutting_seconds: 0.0,
            rapid_seconds: 2.0 * (APPROACH_MM + stock_height(&stock, &selector)) / rapid * 60.0,
            tools_used: Vec::new(),
            reason: None,
            volume_mm3: None,
            warnings: Vec::new(),
            holder_to_buy: None,
        };

        if kind == "face_mill" {
            let depth = fin_num(params.get("depth")).unwrap_or(0.0);
            let area = face_area(&stock, &selector);
            let facing_fn = |rough: &mut Cutters, tool: &Value| -> Option<f64> {
                if depth <= 0.0 {
                    return None;
                }
                let ap = rough.depth(tool).min(depth);
                let w = rough.width(tool, true);
                let found = rough.resolved(tool, Some(w), Some(ap), None);
                if !rough.ok(found.as_ref()) {
                    return None;
                }
                let f = found.unwrap();
                let eff_ap = f.ap_mm.filter(|&v| v != 0.0).unwrap_or(ap);
                let eff_ae = f.ae_mm.filter(|&v| v != 0.0).unwrap_or(w);
                let passes = ((depth / eff_ap) - 1e-9).ceil().max(1.0);
                let diam = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
                let path = passes * (area / eff_ae + diam);
                let seconds = path / f.feed_mm_min * 60.0;
                Some(match limit {
                    Some(lim) => seconds.max(area * depth / lim * 60.0),
                    None => seconds,
                })
            };
            let unheld_start = rough.unheld.len();
            let cands = rough.of(FACING_KINDS, None, None, None);
            let timed_raw: Vec<(Value, Option<f64>)> = cands
                .into_iter()
                .map(|t| {
                    let s = facing_fn(&mut rough, &t);
                    (t, s)
                })
                .collect();
            let mut chosen = pick(timed_raw, row_idx, &mut bought, &mut pending);
            if chosen.is_none() {
                if let Some(stiff_tool) = stiffest(&rough.unheld[unheld_start..]).cloned() {
                    rough.relaxed = true;
                    let s = facing_fn(&mut rough, &stiff_tool);
                    rough.relaxed = false;
                    chosen = pick(vec![(stiff_tool.clone(), s)], row_idx, &mut bought, &mut pending);
                    if chosen.is_some() {
                        if let Some((_, f)) = rough.unheld.iter().rev().find(|(t, _)| t == &stiff_tool)
                        {
                            row.warnings.push(over_limit_warning(f));
                        }
                    }
                }
            }
            if let Some((tool, sec)) = chosen {
                row.cutting_seconds = sec;
                other_volume += area * depth;
                let mut tr = tool_record(Some(&tool));
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(sec));
                }
                row.tools_used = vec![tr];
            } else {
                row.reason = Some("No end mill with cutting data for facing.".to_string());
            }
        } else if kind == "level_rough" {
            level_ops.push((operation.clone(), row_idx));
        } else if kind == "finish_envelope" {
            let profile = params
                .get("profile")
                .filter(|v| v.is_object())
                .cloned()
                .unwrap_or_else(|| Value::Object(Map::new()));
            let pts = profile
                .get("points")
                .and_then(Value::as_array)
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            let mut outline = polygon_length(pts);
            if outline <= 0.0 && profile.get("type").and_then(Value::as_str) == Some("rect") {
                outline = 2.0
                    * (fin_num(profile.get("length")).unwrap_or(0.0)
                        + fin_num(profile.get("width")).unwrap_or(0.0));
            }
            let two_sided = params
                .get("two_sided")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let height = if two_sided {
                fin_num(params.get("depth")).filter(|&v| v != 0.0)
            } else {
                None
            }
            .unwrap_or_else(|| stock_height(&stock, &selector));
            let allowance = side_allowance(&stock, input.part, ">X")
                .max(side_allowance(&stock, input.part, ">Y"));

            let profiling_fn = |rough: &mut Cutters, tool: &Value| -> Option<f64> {
                if outline <= 0.0 {
                    return None;
                }
                let ap = if height > 0.0 {
                    rough.depth(tool).min(height)
                } else {
                    rough.depth(tool)
                };
                let diam = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
                let ae = if allowance > 0.0 {
                    Some(allowance.min(diam))
                } else {
                    None
                };
                let found = rough.resolved(tool, ae, Some(ap), Some(height));
                if !rough.ok(found.as_ref()) {
                    return None;
                }
                let f = found.unwrap();
                let eff_ap = f.ap_mm.filter(|&v| v != 0.0).unwrap_or(ap);
                let passes = ((height / eff_ap) - 1e-9).ceil().max(1.0);
                let radial = match (ae, f.ae_mm.filter(|&v| v != 0.0)) {
                    (Some(a), Some(fa)) => ((a / fa) - 1e-9).ceil().max(1.0),
                    _ => 1.0,
                };
                Some(outline * passes * radial / f.feed_mm_min * 60.0)
            };
            let unheld_start = rough.unheld.len();
            let cands = rough.of(
                ROUGHING_KINDS,
                fin_num(params.get("max_tool_diameter")),
                Some(height),
                Some(height),
            );
            let timed_raw: Vec<(Value, Option<f64>)> = cands
                .into_iter()
                .map(|t| {
                    let s = profiling_fn(&mut rough, &t);
                    (t, s)
                })
                .collect();
            let mut chosen = pick(timed_raw, row_idx, &mut bought, &mut pending);
            if chosen.is_none() {
                if let Some(stiff_tool) = stiffest(&rough.unheld[unheld_start..]).cloned() {
                    rough.relaxed = true;
                    let s = profiling_fn(&mut rough, &stiff_tool);
                    rough.relaxed = false;
                    chosen = pick(vec![(stiff_tool.clone(), s)], row_idx, &mut bought, &mut pending);
                    if chosen.is_some() {
                        if let Some((_, f)) = rough.unheld.iter().rev().find(|(t, _)| t == &stiff_tool)
                        {
                            row.warnings.push(over_limit_warning(f));
                        }
                    }
                }
            }
            if let Some((tool, sec)) = chosen {
                row.cutting_seconds = sec;
                let mut tr = tool_record(Some(&tool));
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(sec));
                }
                row.tools_used = vec![tr];
            } else if outline > 0.0 && !rough.of(ROUGHING_KINDS, None, None, None).is_empty() {
                row.reason = Some(end_mill_reason(height, None, None, false));
            } else {
                row.reason = Some(
                    "The outside profile has no outline or no end mill with cutting data."
                        .to_string(),
                );
            }
        } else if kind == "turned_profile" {
            let volume = fin_num(params.get("volume_mm3")).unwrap_or(0.0);
            let outline = fin_num(params.get("outline_mm")).unwrap_or(0.0);
            let depth = fin_num(params.get("depth")).unwrap_or(0.0);
            let length = fin_num(params.get("length"))
                .filter(|&v| v != 0.0)
                .unwrap_or(depth);
            let shaping_fn = |rough: &mut Cutters, tool: &Value| -> Option<f64> {
                let (rate, ap) = rough.rate(tool, Some(length), false, Some(depth));
                let rate = rate.filter(|&r| r > 0.0)?;
                let feed = rough.feed(tool, None, None)?;
                let eff_ap = if ap != 0.0 { ap } else { rough.depth(tool) };
                let passes = ((length / eff_ap) - 1e-9).ceil().max(1.0);
                Some((volume / rate + outline * passes / feed) * 60.0)
            };
            let unheld_start = rough.unheld.len();
            // Prefer the explicit planned cutter when a gap step (e.g. `op55_side_corner`, `op56_side_profile`,
            // or `op57_bull_nose_fillet`) already selected one, so the priced program tool matches the plan 1:1.
            let planned_tool = params
                .get("tool")
                .filter(|v| v.as_object().is_some_and(|m| !m.is_empty()))
                .cloned();
            let planned_is_form = planned_tool
                .as_ref()
                .and_then(|t| t.get("category"))
                .and_then(Value::as_str)
                == Some("corner_radius_end_mill");
            let mut chosen = if let Some(ref tool) = planned_tool {
                if let Some(s) = shaping_fn(&mut rough, tool) {
                    Some((tool.clone(), s))
                } else if planned_is_form {
                    rough.relaxed = true;
                    let s = shaping_fn(&mut rough, tool);
                    rough.relaxed = false;
                    let res = s.map(|sec| (tool.clone(), sec));
                    if res.is_some() {
                        if let Some((_, f)) = rough.unheld.iter().rev().find(|(t, _)| t == tool) {
                            row.warnings.push(over_limit_warning(f));
                        }
                    }
                    res
                } else {
                    None
                }
            } else {
                None
            };
            if chosen.is_none() && !planned_is_form {
                let cands = rough.of(
                    ROUGHING_KINDS,
                    fin_num(params.get("max_tool_diameter")),
                    Some(depth),
                    None,
                );
                let timed_raw: Vec<(Value, Option<f64>)> = cands
                    .into_iter()
                    .map(|t| {
                        let s = shaping_fn(&mut rough, &t);
                        (t, s)
                    })
                    .collect();
                chosen = pick(timed_raw, row_idx, &mut bought, &mut pending);
            }
            if chosen.is_none() {
                if let Some(stiff_tool) = stiffest(&rough.unheld[unheld_start..]).cloned() {
                    rough.relaxed = true;
                    let s = shaping_fn(&mut rough, &stiff_tool);
                    rough.relaxed = false;
                    chosen = pick(vec![(stiff_tool.clone(), s)], row_idx, &mut bought, &mut pending);
                    if chosen.is_some() {
                        if let Some((_, f)) = rough.unheld.iter().rev().find(|(t, _)| t == &stiff_tool)
                        {
                            row.warnings.push(over_limit_warning(f));
                        }
                    }
                }
            }
            if let Some((tool, sec)) = chosen {
                row.cutting_seconds = sec;
                other_volume += volume;
                let mut tr = tool_record(Some(&tool));
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(sec));
                }
                row.tools_used = vec![tr];
            } else {
                row.reason = Some(format!(
                    "No end mill with cutting data reaches {} mm for this shape.",
                    fmt_g(depth)
                ));
            }
        } else if kind == "axial_cone" {
            let tool = params.get("tool").filter(|v| v.is_object());
            let volume = fin_num(params.get("volume_mm3")).unwrap_or(0.0);
            let length = fin_num(params.get("length")).unwrap_or(0.0);
            let unheld_start = rough.unheld.len();
            let mut rate = tool.and_then(|t| rough.rate(t, Some(length), false, None).0);
            if let Some(t) = tool {
                if rate.is_none() && rough.unheld.len() > unheld_start {
                    rough.relaxed = true;
                    rate = rough.rate(t, Some(length), false, None).0;
                    rough.relaxed = false;
                    if rate.is_some() {
                        if let Some((_, f)) = rough.unheld.last() {
                            row.warnings.push(over_limit_warning(f));
                        }
                    }
                }
            }
            let feed = tool.and_then(|t| rough.feed(t, None, None));
            if let (Some(t), Some(r), Some(f)) = (tool, rate.filter(|&v| v > 0.0), feed) {
                let fstep = fin_num(params.get("finish_step_mm"))
                    .filter(|&v| v != 0.0)
                    .unwrap_or(0.2);
                let passes = ((length / fstep) - 1e-9).ceil().max(1.0);
                let outline = fin_num(params.get("outline_mm")).unwrap_or(0.0);
                row.cutting_seconds = (volume / r + outline * passes / f) * 60.0;
                other_volume += volume;
                let mut tr = tool_record(Some(t));
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(row.cutting_seconds));
                }
                row.tools_used = vec![tr];
            } else {
                row.reason = Some("The cone has no end mill with cutting data.".to_string());
            }
        } else if matches!(kind.as_str(), "profile_pocket_exact" | "profile_pocket") {
            let warned = feeds.warnings.len();
            let has_pockets = params
                .get("pockets")
                .and_then(Value::as_array)
                .map_or(false, |a| !a.is_empty());
            let (sec, vol, tool, reason) = if has_pockets {
                level_pockets_row(&params, &mills, &mut feeds)
            } else {
                pocket_row(&params, &mills, &mut feeds)
            };
            if feeds.warnings.len() > warned {
                row.warnings.extend(feeds.warnings[warned..].iter().cloned());
            }
            if let Some(r) = reason {
                row.reason = Some(r);
            } else {
                row.cutting_seconds = sec;
                other_volume += vol;
                let mut tr = tool_record(tool.as_ref());
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(sec));
                }
                row.tools_used = vec![tr];
            }
        } else if kind == "threading" {
            row.rapid_seconds = 0.0;
        } else if matches!(
            kind.as_str(),
            "drill"
                | "side_drill"
                | "bore"
                | "semi_cylindrical_groove"
                | "side_bore_rough"
                | "side_bore_finish"
        ) {
            let is_hole_type = matches!(kind.as_str(), "drill" | "side_drill" | "bore");
            let items: Vec<Value> = if is_hole_type {
                params
                    .get("holes")
                    .and_then(Value::as_array)
                    .cloned()
                    .unwrap_or_default()
            } else {
                let mut one = params.clone();
                if let Some(obj) = one.as_object_mut() {
                    obj.insert("id".to_string(), json!(row.id));
                }
                vec![one]
            };
            for hole in items {
                if !hole.is_object() {
                    continue;
                }
                let share = if kind == "semi_cylindrical_groove" {
                    fin_num(hole.get("angular_span_deg"))
                        .filter(|&v| v != 0.0)
                        .unwrap_or(360.0)
                        / 360.0
                } else {
                    1.0
                };
                let mut hole_in = hole.clone();
                if let Some(obj) = hole_in.as_object_mut() {
                    if obj.get("method").map_or(true, Value::is_null) {
                        if let Some(pm) = params.get("method") {
                            obj.insert("method".to_string(), pm.clone());
                        }
                    }
                    if obj.get("tool").map_or(true, Value::is_null) {
                        if let Some(pt) = params.get("tool") {
                            obj.insert("tool".to_string(), pt.clone());
                        }
                    }
                }
                let timed = milling_hole_seconds(
                    &hole_in,
                    input.cutting,
                    input.rates,
                    Some(&values),
                    input.group,
                );
                if let Some(arr) = timed.get("assumed").and_then(Value::as_array) {
                    for a in arr {
                        if let Some(s) = a.as_str() {
                            hole_assumed.insert(s.to_string());
                        }
                    }
                }
                let Some(sec) = fin_num(timed.get("seconds")) else {
                    row.reason = timed.get("reason").and_then(Value::as_str).map(str::to_string);
                    continue;
                };
                row.cutting_seconds += sec * share;
                let diameter = fin_num(hole.get("diameter")).unwrap_or(0.0);
                let depth = fin_num(hole.get("depth")).unwrap_or(0.0);
                other_volume += PI / 4.0 * diameter * diameter * depth * share;
                let used_tool = hole
                    .get("tool")
                    .filter(|v| !v.is_null())
                    .or_else(|| params.get("tool"));
                let mut tr = tool_record(used_tool);
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert(
                        "cutting_seconds".to_string(),
                        json!(fin_num(timed.get("cutting_seconds")).unwrap_or(0.0)),
                    );
                }
                row.tools_used.push(tr);
            }
        } else if kind == "countersink" {
            let tool = params.get("tool");
            for item in params
                .get("countersinks")
                .and_then(Value::as_array)
                .map(Vec::as_slice)
                .unwrap_or(&[])
            {
                let major = fin_num(item.get("countersink_diameter")).unwrap_or(0.0);
                let mut minor = fin_num(item.get("diameter")).unwrap_or(0.0);
                let angle = fin_num(item.get("countersink_angle"))
                    .filter(|&v| v != 0.0)
                    .unwrap_or(90.0);
                let mut depth = (major - minor).max(0.0) / 2.0 / (angle / 2.0).to_radians().tan();
                if item.get("spot").and_then(Value::as_bool).unwrap_or(false) {
                    minor = 0.0;
                    depth = major / 2.0 / (angle / 2.0).to_radians().tan();
                }
                let cs_hole = json!({
                    "method": "countersink",
                    "diameter": major,
                    "depth": depth,
                    "tool": tool.cloned().unwrap_or(Value::Null),
                    "hole_diameter": minor,
                });
                let timed = milling_hole_seconds(
                    &cs_hole,
                    input.cutting,
                    input.rates,
                    Some(&values),
                    input.group,
                );
                if let Some(arr) = timed.get("assumed").and_then(Value::as_array) {
                    for a in arr {
                        if let Some(s) = a.as_str() {
                            hole_assumed.insert(s.to_string());
                        }
                    }
                }
                let Some(sec) = fin_num(timed.get("seconds")) else {
                    row.reason = timed.get("reason").and_then(Value::as_str).map(str::to_string);
                    continue;
                };
                row.cutting_seconds += sec;
                let mut tr = tool_record(tool);
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert(
                        "cutting_seconds".to_string(),
                        json!(fin_num(timed.get("cutting_seconds")).unwrap_or(0.0)),
                    );
                }
                row.tools_used.push(tr);
            }
        } else if kind == "edge_break" {
            let tool = params.get("tool").filter(|v| v.is_object());
            let length = fin_num(params.get("length_mm")).unwrap_or(0.0);
            let feed = tool.and_then(|t| feeds.feed(t, None, None));
            let passes = fin_num(params.get("passes"))
                .filter(|&v| v != 0.0)
                .map(|v| (v as i64).max(1))
                .unwrap_or(1);
            if let (Some(t), Some(f)) = (tool, feed.filter(|&v| v > 0.0)) {
                if length > 0.0 {
                    row.cutting_seconds = (passes as f64) * length / f * 60.0;
                    let mut tr = tool_record(Some(t));
                    if let Some(obj) = tr.as_object_mut() {
                        obj.insert("cutting_seconds".to_string(), json!(row.cutting_seconds));
                    }
                    row.tools_used = vec![tr];
                } else {
                    row.reason = Some(
                        "The edge break has no mill with cutting data or no outline length."
                            .to_string(),
                    );
                }
            } else {
                row.reason = Some(
                    "The edge break has no mill with cutting data or no outline length."
                        .to_string(),
                );
            }
        } else if kind == "surface_finish" {
            let tool = params.get("tool").filter(|v| v.is_object());
            let area = fin_num(params.get("area_mm2")).unwrap_or(0.0);
            let feed = tool.and_then(|t| feeds.feed(t, None, None));
            let scallop = fin_num(input.rates.get("surface_scallop_mm"));
            if scallop.is_none() {
                assumed_scallop = true;
            }
            let step = tool
                .and_then(|t| fin_num(t.get("diameter_mm")))
                .map(|d| scallop_step(d / 2.0, scallop.unwrap_or(SCALLOP_MM)))
                .unwrap_or(0.0);
            if let (Some(t), Some(f)) = (tool, feed.filter(|&v| v > 0.0)) {
                if area > 0.0 && step > 0.0 {
                    row.cutting_seconds = area / step / f * 60.0;
                    let mut tr = tool_record(Some(t));
                    if let Some(obj) = tr.as_object_mut() {
                        obj.insert("cutting_seconds".to_string(), json!(row.cutting_seconds));
                        obj.insert("finishing".to_string(), json!(true));
                    }
                    row.tools_used = vec![tr];
                } else {
                    row.reason = Some(
                        "The 3D surface has no ball end mill with cutting data or no area."
                            .to_string(),
                    );
                }
            } else {
                row.reason = Some(
                    "The 3D surface has no ball end mill with cutting data or no area."
                        .to_string(),
                );
            }
        } else {
            row.reason = Some(format!("We have no time formula yet for the step {}.", row.label));
        }

        rows.push(row);
    }

    // Level roughing: waste left by the other steps, shared proportionally to box volume.
    if !level_ops.is_empty() {
        let waste = (input.removal_mm3.unwrap_or(0.0) - other_volume).max(0.0);
        let boxes: Vec<f64> = level_ops
            .iter()
            .map(|(op, _)| {
                let params = op.get("params").and_then(Value::as_object);
                let total: f64 = params
                    .and_then(|p| p.get("levels"))
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|lv| {
                                let corners = lv.get("corners")?.as_array()?;
                                if corners.len() != 2 {
                                    return None;
                                }
                                let c0 = corners[0].as_array()?;
                                let c1 = corners[1].as_array()?;
                                let dx = (fin_num(c1.first())? - fin_num(c0.first())?).abs();
                                let dy = (fin_num(c1.get(1))? - fin_num(c0.get(1))?).abs();
                                let d = fin_num(lv.get("depth")).unwrap_or(0.0);
                                Some(dx * dy * d)
                            })
                            .sum()
                    })
                    .unwrap_or(0.0);
                if total != 0.0 {
                    total
                } else {
                    1.0
                }
            })
            .collect();
        let box_sum: f64 = boxes.iter().sum();
        let multiplier = fin_num(input.rates.get("finishing_multiplier"))
            .filter(|&v| v != 0.0)
            .unwrap_or(1.0);

        for ((op, row_idx), box_vol) in level_ops.into_iter().zip(boxes.into_iter()) {
            let params = op
                .get("params")
                .filter(|v| v.is_object())
                .cloned()
                .unwrap_or_else(|| Value::Object(Map::new()));
            let volume = waste * box_vol / box_sum;
            let level_depth = fin_num(params.get("depth"));
            let selector = params
                .get("face_selector")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or(">Z");
            let width = closed_width(&params, input.part, selector);
            let reach = level_depth.map(|d| d + side_allowance(&stock, input.part, selector));
            let op_id = val_str(op.get("id"));
            let wall = input
                .level_walls
                .and_then(|m| m.get(&op_id).copied())
                .unwrap_or_else(|| level_depth.unwrap_or(0.0));

            let mut cands = rough.of(ROUGHING_KINDS, width, reach, Some(wall));
            if cands.is_empty() {
                cands = rough.of(ROUGHING_KINDS, width, None, Some(wall));
            }
            if cands.is_empty() {
                cands = rough.of(&["end_mill"], None, None, Some(wall));
            }

            let roughing_fn = |rough: &mut Cutters, tool: &Value| -> Option<f64> {
                let (rate, _) = rough.rate(tool, level_depth, false, reach);
                rate.filter(|&r| r > 0.0)
                    .map(|r| volume / r * 60.0 * multiplier)
            };
            let unheld_start = rough.unheld.len();
            let timed_raw: Vec<(Value, Option<f64>)> = cands
                .into_iter()
                .map(|t| {
                    let s = roughing_fn(&mut rough, &t);
                    (t, s)
                })
                .collect();
            let mut chosen = pick(timed_raw, row_idx, &mut bought, &mut pending);
            if chosen.is_none() {
                if let Some(stiff_tool) = stiffest(&rough.unheld[unheld_start..]).cloned() {
                    rough.relaxed = true;
                    let s = roughing_fn(&mut rough, &stiff_tool);
                    rough.relaxed = false;
                    chosen = pick(vec![(stiff_tool.clone(), s)], row_idx, &mut bought, &mut pending);
                    if chosen.is_some() {
                        if let Some((_, f)) = rough.unheld.iter().rev().find(|(t, _)| t == &stiff_tool)
                        {
                            rows[row_idx].warnings.push(over_limit_warning(f));
                        }
                    }
                }
            }
            if let Some((tool, sec)) = chosen {
                rows[row_idx].cutting_seconds = sec;
                rows[row_idx].volume_mm3 = Some(round_dp(volume, 3));
                let mut tr = tool_record(Some(&tool));
                if let Some(obj) = tr.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(sec));
                }
                rows[row_idx].tools_used = vec![tr];
            } else if wall > 0.0 && rough.of(ROUGHING_KINDS, None, None, Some(wall)).is_empty() {
                rows[row_idx].reason = Some(end_mill_reason(wall, None, None, false));
            } else {
                rows[row_idx].reason =
                    Some("No end mill with cutting data for level roughing.".to_string());
            }
        }
    }

    // Payback rule: aggregate savings per catalogue cutter across all steps.
    let mut by_tool_order: Vec<String> = Vec::new();
    let mut by_tool: HashMap<String, Vec<(usize, CompareResult)>> = HashMap::new();
    for (row_idx, found) in pending {
        if let Some((ref bt, _)) = found.bought {
            let key = val_str(
                bt.get("assembly_id")
                    .filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty()))
                    .or_else(|| bt.get("id")),
            );
            if !by_tool.contains_key(&key) {
                by_tool_order.push(key.clone());
            }
            by_tool.entry(key).or_default().push((row_idx, found));
        }
    }
    for key in by_tool_order {
        let Some(steps) = by_tool.get(&key) else {
            continue;
        };
        let tool = &steps[0].1.bought.as_ref().unwrap().0;
        let total_saving: f64 = steps
            .iter()
            .filter_map(|(_, f)| f.saving)
            .sum();
        if total_saving * (input.quantity.max(1) as f64) < purchase_price(tool, input.iso) {
            continue;
        }
        bought.extend(purchases(tool, input.iso));
        for (row_idx, found) in steps {
            let (_, sec) = found.bought.as_ref().unwrap();
            rows[*row_idx].cutting_seconds = *sec;
            let mut tr = tool_record(Some(tool));
            if let Some(obj) = tr.as_object_mut() {
                obj.insert("cutting_seconds".to_string(), json!(*sec));
            }
            rows[*row_idx].tools_used = vec![tr];
        }
    }

    // Finishing pass over milled inside faces.
    if let Some(fin) = finish_row(input.part, input.face_rows, &mills, &mut feeds, rapid) {
        rows.push(StepRow {
            id: val_str(fin.get("id")),
            label: val_str(fin.get("label")),
            cutting_seconds: fin_num(fin.get("cutting_seconds")).unwrap_or(0.0),
            rapid_seconds: fin_num(fin.get("rapid_seconds")).unwrap_or(0.0),
            tools_used: fin
                .get("tools_used")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default(),
            reason: None,
            volume_mm3: None,
            warnings: fin
                .get("warnings")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default(),
            holder_to_buy: None,
        });
    }

    let timed_rows: Vec<&StepRow> = rows.iter().filter(|r| r.reason.is_none()).collect();
    let sequence: Vec<String> = timed_rows
        .iter()
        .filter_map(|r| {
            r.tools_used
                .first()
                .and_then(|t| t.get("assembly_id"))
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .map(str::to_string)
        })
        .collect();
    let changes: usize = sequence
        .windows(2)
        .filter(|w| w[0] != w[1])
        .count();

    let mut tool_order: Vec<String> = Vec::new();
    let mut tools_map: HashMap<String, Value> = HashMap::new();
    for r in &timed_rows {
        for used in &r.tools_used {
            let mut key = used
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            if !key.is_empty()
                && used
                    .get("finishing")
                    .and_then(Value::as_bool)
                    .unwrap_or(false)
            {
                key.push_str(":finishing");
            }
            if !tools_map.contains_key(&key) {
                tool_order.push(key.clone());
                let mut entry = used.clone();
                if let Some(obj) = entry.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(0.0));
                }
                tools_map.insert(key.clone(), entry);
            }
            if let Some(entry) = tools_map.get_mut(&key) {
                let prev = fin_num(entry.get("cutting_seconds")).unwrap_or(0.0);
                let add = fin_num(used.get("cutting_seconds")).unwrap_or(0.0);
                if let Some(obj) = entry.as_object_mut() {
                    obj.insert("cutting_seconds".to_string(), json!(prev + add));
                }
            }
        }
    }

    let cutting_total: f64 = timed_rows.iter().map(|r| r.cutting_seconds).sum();
    let rapid_total: f64 = timed_rows.iter().map(|r| r.rapid_seconds).sum();
    let untooled: f64 = timed_rows
        .iter()
        .filter(|r| r.tools_used.is_empty())
        .map(|r| r.cutting_seconds)
        .sum();

    let operations_out: Vec<Value> = rows
        .iter()
        .map(|r| {
            let mut m = Map::new();
            m.insert("id".to_string(), json!(r.id));
            m.insert("label".to_string(), json!(r.label));
            m.insert(
                "status".to_string(),
                json!(if r.reason.is_some() { "failed" } else { "ready" }),
            );
            m.insert(
                "cutting_seconds".to_string(),
                json!(round_dp(r.cutting_seconds, 3)),
            );
            m.insert(
                "rapid_seconds".to_string(),
                json!(round_dp(r.rapid_seconds, 3)),
            );
            if let Some(ref reason) = r.reason {
                m.insert("reason".to_string(), json!(reason));
            }
            if let Some(first_tool) = r.tools_used.first() {
                m.insert("tool".to_string(), first_tool.clone());
            }
            if let Some(ref htb) = r.holder_to_buy {
                m.insert("tool_to_buy".to_string(), json!(htb));
            }
            if let Some(vol) = r.volume_mm3 {
                m.insert("volume_mm3".to_string(), json!(vol));
            }
            if !r.warnings.is_empty() {
                m.insert("warnings".to_string(), Value::Array(r.warnings.clone()));
            }
            Value::Object(m)
        })
        .collect();

    let mut warnings_out: Vec<Value> = Vec::new();
    for r in &rows {
        for w in &r.warnings {
            let mut w_copy = w.clone();
            if let Some(obj) = w_copy.as_object_mut() {
                obj.insert("operation_id".to_string(), json!(r.id));
            }
            warnings_out.push(w_copy);
        }
    }

    let tools_out: Vec<Value> = tool_order
        .into_iter()
        .filter(|k| !k.is_empty())
        .filter_map(|k| {
            let mut t = tools_map.remove(&k)?;
            let sec = fin_num(t.get("cutting_seconds")).unwrap_or(0.0);
            if let Some(obj) = t.as_object_mut() {
                obj.insert("cutting_seconds".to_string(), json!(round_dp(sec, 3)));
            }
            Some(t)
        })
        .collect();

    let planned_procure = input
        .plan
        .get("coverage")
        .and_then(|c| c.get("tools_to_procure"))
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);

    let mut assumed_set: BTreeSet<String> = BTreeSet::new();
    for a in assumed_data {
        assumed_set.insert(a);
    }
    if power_assumed {
        assumed_set.insert("spindle_power_kw".to_string());
    }
    if assumed_scallop {
        assumed_set.insert("surface_scallop_mm".to_string());
    }
    for a in feeds.assumed {
        assumed_set.insert(a);
    }
    for a in rough.assumed {
        assumed_set.insert(a);
    }
    for a in hole_assumed {
        assumed_set.insert(a);
    }
    let assumed_vec: Vec<String> = assumed_set.into_iter().collect();

    let machine_code = input
        .machine
        .and_then(|m| {
            m.get("code")
                .filter(|v| !v.is_null())
                .or_else(|| m.get("machine_code"))
        })
        .cloned()
        .unwrap_or(Value::Null);

    let tool_change_s = (changes as f64) * change;
    let mut out = Map::new();
    out.insert(
        "status".to_string(),
        json!(if !rows.is_empty() && timed_rows.len() == rows.len() {
            "complete"
        } else {
            "incomplete"
        }),
    );
    out.insert("basis".to_string(), json!(BASIS));
    out.insert("machine_code".to_string(), machine_code);
    out.insert("operations".to_string(), Value::Array(operations_out));
    out.insert(
        "cutting_seconds".to_string(),
        json!(round_dp(cutting_total, 3)),
    );
    out.insert("rapid_seconds".to_string(), json!(round_dp(rapid_total, 3)));
    out.insert("tool_changes".to_string(), json!(changes));
    out.insert(
        "tool_change_seconds".to_string(),
        json!(round_dp(tool_change_s, 3)),
    );
    out.insert(
        "total_seconds".to_string(),
        json!(round_dp(cutting_total + rapid_total + tool_change_s, 3)),
    );
    out.insert("tools".to_string(), Value::Array(tools_out));
    out.insert(
        "untooled_cutting_seconds".to_string(),
        json!(round_dp(untooled, 3)),
    );
    if !warnings_out.is_empty() {
        out.insert("warnings".to_string(), Value::Array(warnings_out));
    }
    out.insert(
        "tools_to_procure".to_string(),
        Value::Array(merged_purchases(planned_procure, &bought)),
    );
    if !assumed_vec.is_empty() {
        out.insert("assumed".to_string(), json!(assumed_vec));
    }
    Value::Object(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_width_indexed_matches_dense_planar_faces() {
        let mut faces = Vec::with_capacity(5000);
        for i in 0..2500 {
            let c = (i as f64) * 2.0;
            faces.push(json!({
                "type": "plane",
                "axis": "x",
                "coordinate": c,
                "outward_side": if i % 2 == 0 { "+X" } else { "-X" },
            }));
            faces.push(json!({
                "type": "plane",
                "axis": "y",
                "coordinate": c,
                "outward_side": if i % 2 == 0 { "+Y" } else { "-Y" },
            }));
        }
        let part = json!({"faces": faces});
        let params = json!({
            "levels": [
                {"corners": [[200.0, 100.0], [222.0, 140.0]]}, // x: 200(+X) to 222(+X) -> not closed
                {"corners": [[200.0, 100.0], [222.0, 114.0]]}, // y: 100(+Y) to 114(+Y) -> not closed
                {"corners": [[200.0, 100.0], [218.0, 118.0]]}, // both + -> not closed
                {"corners": [[200.0, 100.0], [214.0, 106.0]]}, // 106 is i=53 (-Y) -> closed width 6.0!
                {"corners": [[400.0, 300.0], [410.0, 320.0]]}, // 410 is i=205 (-X) -> closed width 10.0
            ]
        });
        let w = closed_width(&params, &part, ">Z");
        assert_eq!(w, Some(6.0));
    }

    #[test]
    fn streaming_polygon_area_and_length_exact_on_dense_circle() {
        let n = 2000usize;
        let r = 25.0_f64;
        let pts: Vec<Value> = (0..n)
            .map(|i| {
                let theta = 2.0 * PI * (i as f64) / (n as f64);
                json!([r * theta.cos(), r * theta.sin()])
            })
            .collect();
        let area = polygon_area(&pts);
        let len = polygon_length(&pts);
        let expected_area = PI * r * r;
        let expected_len = 2.0 * PI * r;
        assert!((area - expected_area).abs() < 1e-2);
        assert!((len - expected_len).abs() < 1e-2);
    }
}
