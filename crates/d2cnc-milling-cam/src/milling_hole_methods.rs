//! 1:1 Rust port of `backend/app/services/milling_hole_methods.py` (583 lines, 20 functions in the scope): the method
//! of each milled hole from its geometry and the cutters D2O owns (#670 step 2).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! - The Python functions first try the compiled `d2o_native.milling_math` module; this port is the Python fallback
//!   path. `owned_milling_cutters` is an `async def` (database): it stays Python and gives its `OwnedCutters` as input.
//! - A Python `reach` argument is a number, None or a function of the cutter: `Reach`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_cutting_data::{empty_dict, text_or_empty, with_key};
use crate::shared::prelude::*;

pub const DRILL: &str = "drill";
pub const INTERPOLATION: &str = "circular_interpolation";
pub const MISSING: &str = "missing_tool";
pub const DRILL_MATCH_MM: f64 = 0.01;
/// A drill can be this much under its own size.
pub const DRILL_UNDER_SIZE_MM: f64 = 0.03;
pub const INTERPOLATION_MAX_TOOL_RATIO: f64 = 0.8;
/// Tight-clearance helical interpolation fallback ratio used only when no exact drill and no
/// standard `<= 0.8 * D` end mill exist in the shop crib (e.g. Ø6.0 mm end mill helically
/// boring an ISO M6 Ø6.6 mm clearance hole with R0.30 mm radial orbit).
pub const INTERPOLATION_TIGHT_MAX_TOOL_RATIO: f64 = 0.93;
pub const INTERPOLATION_MIN_DIAMETRAL_CLEARANCE_MM: f64 = 0.35;
/// Minimum diametral clearance for non-crib circular-milling fallback with an owned end mill
/// (`tool_dia <= hole_dia - 0.5 mm`, e.g. Ø16 mm end mill in a Ø16.6 mm bore when Ø12 mm is too short).
pub const INTERPOLATION_NON_CRIB_CLEARANCE_MM: f64 = 0.5;
pub const CUTTER_CATEGORIES: &[&str] = &["drill_bit", "end_mill", "indexable_end_mill"];
pub const NOT_HOLE_DRILLS: &[&str] = &["centre", "center", "spot"];
pub const REACH_KEYS: &[&str] = &["length_of_cut_mm", "flute_length_mm", "reach_mm", "max_depth_mm"];
pub const PROJECTION_KEYS: &[&str] = &["stickout_mm", "projection_mm"];
pub const HOLDER_CLEARANCE_MM: f64 = 2.0;
pub const ASSUMED_HOLDERS_MM: &[(f64, f64)] = &[(7.0, 19.0), (10.0, 28.0), (13.0, 34.0), (16.0, 42.0), (20.0, 50.0)];
/// `ASSEMBLY_HOLE_CATEGORIES`.
pub const ASSEMBLY_HOLE_CATEGORIES: &[(&str, &str)] = &[
    ("flat_endmill", "end_mill"),
    ("bull_nose", "corner_radius_end_mill"),
    ("drill", "drill_bit"),
    ("chamfer", "chamfer_mill"),
    ("corner_round", "corner_rounding_mill"),
    ("ball_endmill", "ball_end_mill"),
    ("tap", "tap"),
    ("thread_mill", "thread_mill"),
];
pub const TAP_FIELDS: &[&str] = &["thread", "pitch_mm", "tap_type", "hand", "tap_drill_mm", "lead_length_mm", "tolerance", "assumed"];
pub const THREAD_MILL_FIELDS: &[&str] = &[
    "single_tooth", "teeth", "pitch_mm", "pitch_min_mm", "pitch_max_mm", "profile", "min_hole_mm",
    "cutting_length_mm", "neck_dia_mm", "neck_diameter_mm", "comp_mode", "thread_mill_specs",
];
pub const FORM_KINDS: &[&str] = &["chamfer", "corner_round", "ball_endmill"];
pub const FLOOR_ALLOWANCE_MM: f64 = 0.2;
pub const ASSUMED_DRILL_POINT_DEG: f64 = 118.0;
pub const SHANK_CLEARANCE_MM: f64 = 1.0;

/// Normalize cutter category aliases (e.g. `flat_endmill`, `flat_end_mill`, `drill`, `twist_drill`)
/// into the canonical planning categories (`end_mill`, `drill_bit`, etc.).
pub fn canonical_category(cutter: &Value) -> Option<&str> {
    let raw = get_str(cutter, "category").or_else(|| get_str(cutter, "tool_type"))?;
    for &(alias, canon) in ASSEMBLY_HOLE_CATEGORIES {
        if raw.eq_ignore_ascii_case(alias) {
            return Some(canon);
        }
    }
    match raw {
        "flat_end_mill" | "endmill" | "square_end_mill" => Some("end_mill"),
        "twist_drill" | "carbide_drill" | "hss_drill" => Some("drill_bit"),
        "bull_nose_end_mill" => Some("corner_radius_end_mill"),
        "ball_nose" | "ball_nose_end_mill" => Some("ball_end_mill"),
        other => Some(other),
    }
}

/// The Python `reach` argument: a number (or None), or a function of the cutter.
#[derive(Clone, Copy)]
pub enum Reach<'a> {
    Num(Option<f64>),
    Func(&'a dyn Fn(&Value) -> Option<f64>),
}

impl<'a> Reach<'a> {
    /// `reach(cutter) if callable(reach) else reach`.
    pub fn of(&self, cutter: &Value) -> Option<f64> {
        match self {
            Reach::Num(value) => *value,
            Reach::Func(f) => f(cutter),
        }
    }
    /// `reach is None`.
    pub fn is_none(&self) -> bool {
        matches!(self, Reach::Num(None))
    }
}

// py: backend/app/services/milling_hole_methods.py::assumed_holder_diameter @ 6f9669b1e416 // py-suspect-ok: the Rust bridge branch is not ported
/// The holder diameter of a cutter with no recorded holder.
pub fn assumed_holder_diameter(cutter_diameter: f64) -> f64 {
    let holder = ASSUMED_HOLDERS_MM.iter().find(|(shank, _)| cutter_diameter <= shank + 1e-9).map(|(_, size)| *size).unwrap_or(63.0);
    py_max2(holder, cutter_diameter)
}

// py: backend/app/services/milling_hole_methods.py::_number @ 17b3ea4d0015
pub fn _number(value: &Value) -> Option<f64> {
    crate::milling_cutting_data::_number(value) // py-suspect-ok: the same function as milling_cutting_data._number
}

// py: backend/app/services/milling_hole_methods.py::cutter_record @ 7550ef10957d
/// One owned cutter, or None when it cannot make a hole (no diameter, centre or spot drill, not flat).
pub fn cutter_record(item_id: &str, category: &str, name: Option<&str>, specs: &Value, tool_type_name: Option<&str>) -> Option<Value> {
    let diameter = _number(get(specs, "diameter_mm"));
    if !CUTTER_CATEGORIES.contains(&category) {
        return None;
    }
    let diameter = diameter?;
    let words = sc_py::py_lower(&format!("{} {}", name.unwrap_or(""), tool_type_name.unwrap_or("")));
    if category == "drill_bit" && NOT_HOLE_DRILLS.iter().any(|word| words.contains(word)) {
        return None;
    }
    if category == "end_mill" && sc_py::py_lower(&text_or_empty(get(specs, "end_type"))) != "flat" {
        return None;
    }
    let mut flute = REACH_KEYS.iter().find_map(|key| _number(get(specs, key)));
    let projection = PROJECTION_KEYS.iter().find_map(|key| _number(get(specs, key)));
    let explicit_reach = _number(get(specs, "reach_mm")).or_else(|| _number(get(specs, "usable_length_mm")));
    // A holder that grips part of the flute leaves the projection as the flute length.
    if let (Some(f), Some(p)) = (flute, projection) {
        flute = Some(py_min2(f, p));
    }
    let reach = match (projection, explicit_reach) {
        (Some(p), Some(r)) => Some(py_max2(py_min2(p, r), flute.unwrap_or(0.0))),
        (Some(p), None) => Some(py_max2(p, flute.unwrap_or(0.0))),
        (None, Some(r)) => Some(py_max2(r, flute.unwrap_or(0.0))),
        (None, None) => flute,
    };
    // An indexable cutter records its teeth as insert pockets.
    let raw = or(or(get(specs, "flutes"), get(specs, "num_flutes")), get(specs, "insert_pockets"));
    let flutes = _number(raw);
    let category = if category == "indexable_end_mill" { "end_mill" } else { category };
    let holder = _number(get(specs, "holder_diameter_mm"));
    let neck_dia = _number(get(specs, "neck_diameter_mm")).or_else(|| _number(get(specs, "neck_dia_mm")));
    let neck_len = _number(get(specs, "neck_length_mm")).or_else(|| _number(get(specs, "neck_len_mm")));
    let shank_dia = _number(get(specs, "shank_diameter_mm")).or_else(|| _number(get(specs, "shank_dia_mm")));
    let max_depth = _number(get(specs, "max_depth_mm"));
    let tip_angle = _number(get(specs, "tip_angle_deg"))
        .or_else(|| _number(get(specs, "point_angle_deg")))
        .or_else(|| _number(get(specs, "angle_deg")));
    let name = match name {
        Some(n) if !n.is_empty() => n,
        _ => match tool_type_name {
            Some(t) if !t.is_empty() => t,
            _ => category,
        },
    };
    let mut out = Dict::new();
    out.insert("id".into(), json!(item_id));
    out.insert("category".into(), json!(category));
    out.insert("name".into(), json!(name));
    out.insert("diameter_mm".into(), num_f(py_round(diameter, 4)));
    out.insert("flute_mm".into(), flute.map(num_f).unwrap_or(Value::Null));
    out.insert("reach_mm".into(), reach.map(num_f).unwrap_or(Value::Null));
    out.insert("flutes".into(), match flutes {
        Some(f) => num_i(py_int(f).ok()?),
        None => Value::Null,
    });
    if let Some(p) = projection {
        out.insert("stickout_mm".into(), num_f(p));
    }
    if let Some(h) = holder {
        out.insert("holder_diameter_mm".into(), num_f(h));
    }
    if let Some(nd) = neck_dia {
        out.insert("neck_diameter_mm".into(), num_f(nd));
    }
    if let Some(nl) = neck_len {
        out.insert("neck_length_mm".into(), num_f(nl));
    }
    if let Some(sd) = shank_dia {
        out.insert("shank_diameter_mm".into(), num_f(sd));
    }
    if let Some(md) = max_depth {
        out.insert("max_depth_mm".into(), num_f(md));
    }
    if let Some(ta) = tip_angle {
        out.insert("tip_angle_deg".into(), num_f(ta));
    }
    Some(Value::Object(out))
}

/// The cutters a job can use, and in `not_assembled` the store cutters D2O has but cannot assemble now (the Python
/// `list` subclass `OwnedCutters`). A plain Python list of cutters is an `OwnedCutters` with no context.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OwnedCutters {
    pub items: Vec<Value>,
    pub not_assembled: Vec<Value>,
    pub context: Option<Value>,
}

impl OwnedCutters {
    // py: backend/app/services/milling_hole_methods.py::OwnedCutters.__init__ @ 3e8f5ad3d9fe
    pub fn __init__(items: Vec<Value>, not_assembled: Option<Vec<Value>>, context: Option<Value>) -> Self {
        OwnedCutters { items, not_assembled: not_assembled.unwrap_or_default(), context } // py-suspect-ok
    }

    /// `getattr(cutters, "context", None)` as a reference (None also for a JSON null).
    pub fn context(&self) -> Option<&Value> {
        self.context.as_ref().filter(|c| !c.is_null())
    }

    /// `bool(getattr(cutters, "context", None))`.
    pub fn has_context(&self) -> bool {
        self.context.as_ref().map_or(false, truthy)
    }

    /// The same context and not-assembled list with other items.
    pub fn with_items(&self, items: Vec<Value>) -> Self {
        OwnedCutters { items, not_assembled: self.not_assembled.clone(), context: self.context.clone() }
    }
}

/// A borrowed `OwnedCutters`: the same cutters, not-assembled list and context, with no copy of the cutter dicts.
/// A catalogue cutter for a material holds the whole cost context (`cutters_for_material`), about 0.2 MB, so a copy
/// of a filtered cutter list costs much time; Python shares the dicts.
#[derive(Clone, Debug)]
pub struct CutterView<'a> {
    pub items: Vec<&'a Value>,
    pub not_assembled: &'a [Value],
    pub context: Option<&'a Value>,
}

impl OwnedCutters {
    /// The cutters as a borrowed view.
    pub fn view(&self) -> CutterView<'_> {
        CutterView { items: self.items.iter().collect(), not_assembled: &self.not_assembled, context: self.context.as_ref() }
    }
}

impl<'a> CutterView<'a> {
    /// `getattr(cutters, "context", None)` as a reference (None also for a JSON null).
    pub fn context(&self) -> Option<&'a Value> {
        self.context.filter(|c| !c.is_null())
    }

    /// `bool(getattr(cutters, "context", None))`.
    pub fn has_context(&self) -> bool {
        self.context.map_or(false, truthy)
    }

    /// The same context and not-assembled list with other items.
    pub fn with_items<'b>(&self, items: Vec<&'b Value>) -> CutterView<'b>
    where
        'a: 'b,
    {
        CutterView { items, not_assembled: self.not_assembled, context: self.context }
    }
}

/// A cutter list argument as Python passes it: a plain list of cutter dicts, or an `OwnedCutters` (a list with its
/// not-assembled cutters and its cost context). A function that reads `getattr(cutters, "context", None)` takes it.
#[derive(Clone, Copy, Debug)]
pub enum CutterList<'a> {
    Plain(&'a [Value]),
    Owned(&'a OwnedCutters),
}

impl<'a> CutterList<'a> {
    /// The cutter dicts (the list itself).
    pub fn items(&self) -> &'a [Value] {
        match self {
            CutterList::Plain(items) => items,
            CutterList::Owned(cutters) => cutters.items.as_slice(),
        }
    }

    /// The `OwnedCutters` of the argument: a plain list has no not-assembled cutters and no context.
    pub fn owned(&self) -> OwnedCutters {
        match self {
            CutterList::Plain(items) => OwnedCutters::__init__(items.to_vec(), None, None),
            CutterList::Owned(cutters) => (*cutters).clone(),
        }
    }
}

impl<'a> From<&'a [Value]> for CutterList<'a> {
    fn from(items: &'a [Value]) -> Self {
        CutterList::Plain(items)
    }
}

impl<'a> From<&'a Vec<Value>> for CutterList<'a> {
    fn from(items: &'a Vec<Value>) -> Self {
        CutterList::Plain(items.as_slice())
    }
}

impl<'a> From<&'a OwnedCutters> for CutterList<'a> {
    fn from(cutters: &'a OwnedCutters) -> Self {
        CutterList::Owned(cutters)
    }
}

// py: backend/app/services/milling_hole_methods.py::material_key @ cd6cef443ef3
/// The engine material key of a part (`aluminum_6061`), as the milling material catalog names it.
pub fn material_key(family: &Value, grade: &Value) -> Option<String> {
    let family = sc_py::py_lower(&text_or_empty(family).replace(' ', "_"));
    let grade = sc_py::py_lower(&text_or_empty(grade).replace(' ', "_"));
    if !family.is_empty() && !grade.is_empty() {
        return Some(if grade.starts_with(&format!("{}_", family)) { grade } else { format!("{}_{}", family, grade) });
    }
    if grade.is_empty() {
        None
    } else {
        Some(grade)
    }
}

/// Python `key in container` for a list, a dict (its keys) or a str (a substring).
pub fn py_contains(container: &Value, key: &str) -> bool {
    match container {
        Value::Array(items) => items.iter().any(|item| item.as_str() == Some(key)),
        Value::Object(map) => map.contains_key(key),
        Value::String(text) => text.contains(key),
        _ => false,
    }
}

// py: backend/app/services/milling_hole_methods.py::cutters_for_material @ f260cd2706a7
/// The cutters whose assembly is for this material. A record without `materials` and an unknown material keep
/// every cutter.
pub fn cutters_for_material(cutters: Option<&OwnedCutters>, key: Option<&str>) -> Option<OwnedCutters> {
    let cutters = cutters?;
    let key = match key {
        Some(k) if !k.is_empty() => k,
        _ => return Some(cutters.clone()),
    };
    let mut kept = Vec::new();
    // One shared context for all the catalogue cutters (Python shares one dict), not one copy for each.
    let shared = if cutters.has_context() { Some(crate::milling_catalogue::share_cost_context(cutters.context.as_ref().unwrap())) } else { None };
    for cutter in &cutters.items {
        let materials = get(cutter, "materials");
        let listed = as_dict(cutter).map_or(false, |map| map.contains_key("materials"));
        if listed && !py_contains(materials, key) {
            continue;
        }
        if get_str(cutter, "source") == Some("catalogue") {
            let mut copy = with_key(cutter, "selected_material", json!(key));
            if let Some(shared) = &shared {
                copy = with_key(&copy, "cost_context", shared.clone());
            }
            kept.push(copy);
        } else {
            kept.push(cutter.clone());
        }
    }
    Some(cutters.with_items(kept))
}

// py: backend/app/services/milling_hole_methods.py::hole_length @ 7cd2ca1b6b42
pub fn hole_length(hole: &Value, axial_range: Option<&[Value]>) -> ScResult<Option<f64>> {
    if let Some(range) = axial_range {
        if range.len() == 2 {
            return Ok(Some((py_float(&range[1])? - py_float(&range[0])?).abs()));
        }
    }
    Ok(_number(get(hole, "depth")))
}

// py: backend/app/services/milling_hole_methods.py::local_reach_region @ 543c9f121c50
/// The radius round the hole axis of the region that the cutter and its holder take above the hole.
pub fn local_reach_region(cutter: &Value, hole_diameter: f64) -> f64 {
    let diameter = _number(get(cutter, "diameter_mm")).unwrap_or(0.0);
    let holder = py_max2(_number(get(cutter, "holder_diameter_mm")).unwrap_or_else(|| assumed_holder_diameter(diameter)), diameter) / 2.0;
    if canonical_category(cutter) == Some("end_mill") {
        return py_max2(hole_diameter / 2.0 - diameter / 2.0, 0.0) + holder + HOLDER_CLEARANCE_MM;
    }
    py_max2(hole_diameter / 2.0, holder) + HOLDER_CLEARANCE_MM
}

// py: backend/app/services/milling_hole_methods.py::cutter_flute @ 1656ecafb321
/// The material height that the flutes of a cutter record cut.
pub fn cutter_flute(cutter: &Value) -> Option<f64> {
    let flute = _number(get(cutter, "flute_mm"))
        .or_else(|| _number(get(cutter, "flute_length_mm")))
        .or_else(|| _number(get(cutter, "flute_len_mm")))
        .or_else(|| _number(get(cutter, "flute_len")))
        .or_else(|| _number(get(cutter, "length_of_cut_mm")));
    or_num(flute, _number(get(cutter, "reach_mm"))) // py-suspect-ok
}

/// Whether an end mill has a physically relieved neck or reduced shank (`neck_dia` or `shank_dia`
/// smaller than cutting diameter by at least `NECK_RELIEF_MM`).
pub fn cutter_has_relieved_neck(cutter: &Value) -> bool {
    let dia = match _number(get(cutter, "diameter_mm")) {
        Some(d) if d > 0.0 => d,
        _ => return false,
    };
    let narrow = dia - crate::milling_end_mill_rule::NECK_RELIEF_MM + 1e-9;
    let neck = _number(get(cutter, "neck_diameter_mm")).or_else(|| _number(get(cutter, "neck_dia_mm")));
    if neck.map_or(false, |n| n <= narrow) {
        return true;
    }
    let shank = _number(get(cutter, "shank_diameter_mm")).or_else(|| _number(get(cutter, "shank_dia_mm")));
    shank.map_or(false, |s| s <= narrow)
}

/// Effective axial hole-making cut depth of a cutter:
/// - Twist drills (`drill_bit`) are strictly limited by `min(flute_mm, max_depth_mm)` because chips
///   cannot evacuate past the flutes (`CNC-M05`).
/// - Relieved-neck (`neck_dia <= dia - NECK_RELIEF_MM`) or reduced-shank (`shank_dia <= dia - NECK_RELIEF_MM`)
///   end mills honor `reach_mm` (bounded by `neck_length_mm` when recorded) during helical circular
///   interpolation because the non-cutting neck/shank clears the bore wall (`CNC-SIM03`).
/// - Straight-shank / non-relieved end mills (`shank_dia >= dia`, no neck relief) remain strictly
///   bounded by `flute_mm` for solid wall height (matching `milling_end_mill_rule::hole_reach` and
///   ClearNC `CNC-SIM03`), while still honoring `reach_mm` for total immersion through cleared upper air.
pub fn cutter_effective_hole_cut_mm(cutter: &Value) -> Option<f64> {
    let flute = cutter_flute(cutter)?;
    let reach_val = _number(get(cutter, "reach_mm")).unwrap_or(flute);
    match canonical_category(cutter) {
        Some("drill_bit") => {
            let max_depth = _number(get(cutter, "max_depth_mm")).map_or(flute, |md| py_min2(flute, md));
            Some(max_depth)
        }
        Some("end_mill") => {
            let dia = _number(get(cutter, "diameter_mm")).unwrap_or(0.0);
            let narrow = dia - crate::milling_end_mill_rule::NECK_RELIEF_MM + 1e-9;
            let shank = _number(get(cutter, "shank_diameter_mm")).or_else(|| _number(get(cutter, "shank_dia_mm")));
            let stepped_up_shank = dia > 0.0 && shank.map_or(false, |s| s > dia + 1e-6);
            let neck = _number(get(cutter, "neck_diameter_mm")).or_else(|| _number(get(cutter, "neck_dia_mm")));
            let neck_len = _number(get(cutter, "neck_length_mm")).or_else(|| _number(get(cutter, "neck_len_mm")));
            if dia > 0.0 && neck.map_or(false, |n| n <= narrow) {
                if let Some(nl) = neck_len {
                    return Some(py_max2(flute, py_min2(nl, reach_val)));
                }
                if !stepped_up_shank {
                    return Some(py_max2(flute, reach_val));
                }
            }
            if dia > 0.0 && shank.map_or(false, |s| s <= narrow) {
                return Some(py_max2(flute, reach_val));
            }
            Some(flute)
        }
        _ => Some(flute),
    }
}

// py: backend/app/services/milling_hole_methods.py::_reach_status @ 6580cbec7556
/// `length`: the material height that the flutes cut; `reach`: the depth of the deepest cut below the highest
/// material near the hole.
pub fn _reach_status(cutter: &Value, length: Option<f64>, reach: Reach) -> &'static str {
    let (flute, length) = match (cutter_flute(cutter), length) {
        (Some(f), Some(l)) => (f, l),
        _ => return "not_recorded",
    };
    let reach = reach.of(cutter);
    let deepest = py_max2(or_num(reach, Some(length)).unwrap(), length);
    let cutter_reach = _number(get(cutter, "reach_mm")).unwrap_or(flute);
    if canonical_category(cutter) == Some("drill_bit") {
        // Twist drills must clear full programmed immersion + drill point cone within `min(flute_mm, max_depth_mm)`
        // and `reach_mm` so we never emit a `CNC-M05`-violating drill op.
        let drill_limit = cutter_effective_hole_cut_mm(cutter).unwrap_or(flute);
        let dia = _number(get(cutter, "diameter_mm")).unwrap_or(0.0);
        let tip_cone = if dia > 0.0 { floor_cone_mm(dia, Some(cutter)) } else { 0.0 };
        let total_drill_depth = deepest + tip_cone;
        if drill_limit >= total_drill_depth - 1e-6 && cutter_reach >= total_drill_depth - 1e-6 {
            "ok"
        } else {
            "short"
        }
    } else {
        let eff_cut = cutter_effective_hole_cut_mm(cutter).unwrap_or(flute);
        if eff_cut >= length - 1e-6 && cutter_reach >= deepest - 1e-6 {
            "ok"
        } else {
            "short"
        }
    }
}

// py: backend/app/services/milling_hole_methods.py::cut_of @ 64e0f2d55677
/// The two numbers of the reach check of a hole for its cutter (d2o#2060).
pub fn cut_of(cutter: &Value, length: Option<f64>, reach: Reach) -> Option<Value> {
    let length = length?;
    let reach = reach.of(cutter);
    Some(json!({"flute_mm": num_f(py_round(length, 4)),
                "reach_mm": num_f(py_round(py_max2(or_num(reach, Some(length)).unwrap(), length), 4))}))
}

// py: backend/app/services/milling_hole_methods.py::_cut_field @ 77c98737ca76
pub fn _cut_field(cutter: &Value, length: Option<f64>, reach: Reach) -> Dict {
    let mut out = Dict::new();
    if let Some(cut) = cut_of(cutter, length, reach).filter(truthy) {
        out.insert("cut".into(), cut);
    }
    out // py-suspect-ok
}

/// The keys of a planning tool that `_tool` keeps, in this order.
const TOOL_KEYS: &[&str] = &[
    "id", "category", "name", "diameter_mm", "corner_radius_mm", "flute_mm", "reach_mm", "flutes", "tip_angle_deg",
    "tip_diameter_mm", "radius_mm", "assembly_id", "catalogue_id", "source", "owned", "tier", "purchase_tools",
    "tool_material", "path", "spot_drill", "stickout_mm", "holder_diameter_mm", "shank_diameter_mm",
    "neck_diameter_mm", "neck_length_mm", "max_depth_mm",
];

// py: backend/app/services/milling_hole_methods.py::_tool @ 4fd3568345f9
pub fn _tool(cutter: &Value) -> Value {
    let mut out = Dict::new();
    if let Value::Object(map) = cutter {
        for key in TOOL_KEYS.iter().chain(TAP_FIELDS.iter()).chain(THREAD_MILL_FIELDS.iter()) {
            if let Some(value) = map.get(*key) {
                out.insert((*key).into(), value.clone());
            }
        }
    }
    Value::Object(out)
}

// py: backend/app/services/milling_hole_methods.py::_serialize_reach @ 8ec6d2cdf061
/// The `reach` argument as JSON (the payload of the compiled module).
pub fn _serialize_reach(reach: Reach, cutters: &[Value], diameter: f64) -> Value {
    match reach {
        Reach::Num(None) => Value::Null,
        Reach::Num(Some(value)) => crate::milling_cutting_data::_number_f(Some(value)).map(num_f).unwrap_or(Value::Null),
        Reach::Func(f) => {
            let by_key: Vec<Value> = cutters
                .iter()
                .filter(|c| is_dict(c))
                .map(|c| {
                    json!([text_or_empty(get(c, "id")), text_or_empty(get(c, "assembly_id")),
                           crate::milling_cutting_data::_number_f(f(c)).map(num_f).unwrap_or(Value::Null)])
                })
                .collect();
            let probe = crate::milling_cutting_data::_number_f(f(&json!({"category": "drill_bit", "diameter_mm": num_f(diameter)})));
            json!({"by_cutter_key": by_key, "drill_probe": probe.map(num_f).unwrap_or(Value::Null)})
        }
    }
}

fn diameter_of(cutter: &Value) -> ScResult<f64> {
    match cutter {
        Value::Object(map) => match map.get("diameter_mm") {
            Some(v) => py_float(v),
            None => Err(ScError::key_error("'diameter_mm'")),
        },
        _ => Err(ScError::type_error("object is not subscriptable")),
    }
}

/// `{key: value for key, value in d.items() if key != skip}`.
fn without(d: &Value, skip: &str) -> Value {
    match d {
        Value::Object(map) => Value::Object(map.iter().filter(|(k, _)| k.as_str() != skip).map(|(k, v)| (k.clone(), v.clone())).collect()),
        other => other.clone(),
    }
}

// py: backend/app/services/milling_hole_methods.py::hole_method @ 470e105264ea
/// The method, the cutter and the reach check of one hole. Python defaults: `reach=None`, `mill_first=False`.
pub fn hole_method(diameter: f64, length: Option<f64>, cutters: &OwnedCutters, reach: Reach, mill_first: bool) -> ScResult<Value> {
    // py-suspect-ok: the body is the borrowed-list form below (a13, PT-004132 profile).
    hole_method_view(diameter, length, &cutters.view(), reach, mill_first)
}

/// Guard stepped-up-shank micro end mills (e.g. D3 / shank D6) during helical interpolation
/// when the stepped shank does not clear the bore wall past the cutter's effective relieved cut length.
fn stepped_shank_blocks_hole(cutter: &Value, hole_diameter: f64, length: Option<f64>) -> bool {
    if canonical_category(cutter) != Some("end_mill") {
        return false;
    }
    let Some(dia) = _number(get(cutter, "diameter_mm")).filter(|&d| d > 0.0) else {
        return false;
    };
    let Some(shank) = _number(get(cutter, "shank_diameter_mm"))
        .or_else(|| _number(get(cutter, "shank_dia_mm")))
    else {
        return false;
    };
    if shank > dia + 1e-6 && shank > hole_diameter - crate::milling_end_mill_rule::NECK_RELIEF_MM + 1e-9 {
        let eff_cut = cutter_effective_hole_cut_mm(cutter).unwrap_or(0.0);
        if let Some(len) = length {
            return len > eff_cut + crate::milling_end_mill_rule::TOLERANCE_MM;
        }
    }
    false
}

/// Stub-first L/D ratio of a cutter (`reach_mm / diameter_mm`), used to prefer stiffer tools.
fn cutter_ld_ratio(cutter: &Value) -> f64 {
    let dia = _number(get(cutter, "diameter_mm")).unwrap_or(1.0).max(1e-6);
    let reach = _number(get(cutter, "reach_mm"))
        .or_else(|| _number(get(cutter, "stickout_mm")))
        .or_else(|| cutter_flute(cutter))
        .unwrap_or(dia * 3.0);
    reach / dia
}

/// `hole_method` on a borrowed cutter list.
pub fn hole_method_view(diameter: f64, length: Option<f64>, cutters: &CutterView<'_>, reach: Reach, mill_first: bool) -> ScResult<Value> {
    use crate::milling_catalogue::{best_cutter_refs, choose_purchase, is_catalogue, purchase_rule, WHEN_NEEDED};
    let tight_max_dia = py_max2(
        py_min2(
            diameter * INTERPOLATION_TIGHT_MAX_TOOL_RATIO,
            diameter - INTERPOLATION_MIN_DIAMETRAL_CLEARANCE_MM,
        ),
        diameter - INTERPOLATION_NON_CRIB_CLEARANCE_MM,
    );
    // Each tier completes both methods before the next tier can be considered.
    let owned: Vec<&Value> = cutters.items.iter().copied().filter(|c| !is_catalogue(c)).collect();
    let market: Vec<&Value> = cutters.items.iter().copied().filter(|c| is_catalogue(c)).collect();
    if !market.is_empty() {
        let method = hole_method_view(diameter, length, &cutters.with_items(owned.clone()), reach, mill_first)?;
        let missing = get_str(&method, "method") == Some(MISSING);
        // When an owned tool only succeeded via a tight-clearance (>0.8*D) end mill whose flutes are
        // shorter than the hole without a relieved neck, still allow a qualified catalogue exact drill
        // (when present in `market`) to win instead of forcing a tight-clearance non-relieved bore.
        let tight_unrelieved = get_str(&method, "method") == Some(INTERPOLATION) && {
            let mt = get(&method, "tool");
            let td = _number(get(mt, "diameter_mm")).unwrap_or(0.0);
            let tf = cutter_flute(mt).unwrap_or(f64::INFINITY);
            td > diameter * INTERPOLATION_MAX_TOOL_RATIO + 1e-9
                && !cutter_has_relieved_neck(mt)
                && length.map_or(false, |l| tf < l - 1e-6)
        };
        if !missing && !tight_unrelieved && purchase_rule(cutters.context()) == WHEN_NEEDED {
            return Ok(method);
        }
        let routes = [("drill_bit", DRILL), ("end_mill", INTERPOLATION)];
        let order: Vec<(&str, &str)> = if mill_first { routes.iter().rev().cloned().collect() } else { routes.to_vec() };
        let material = get_str(market[0], "selected_material");
        let depth = or_num(length, Some(1.0)).unwrap();
        let mut bought: Option<(Value, &Value)> = None;
        for (category, route) in order {
            let mut fitting = Vec::new();
            let mut tight_fitting = Vec::new();
            for cutter in market.iter().copied() {
                if canonical_category(cutter) != Some(category) {
                    continue;
                }
                let d = diameter_of(cutter)?;
                if category == "drill_bit" {
                    if (d - diameter).abs() <= DRILL_MATCH_MM && _reach_status(cutter, length, reach) == "ok" {
                        fitting.push(cutter);
                    }
                } else if !stepped_shank_blocks_hole(cutter, diameter, length)
                    && _reach_status(cutter, length, reach) == "ok"
                {
                    if d <= diameter * INTERPOLATION_MAX_TOOL_RATIO + 1e-9 {
                        fitting.push(cutter);
                    } else if d > 0.0 && d <= tight_max_dia + 1e-9 {
                        tight_fitting.push(cutter);
                    }
                }
            }
            // For non-standard / fractional deep holes where no exact twist drill exists (e.g.
            // D14.3–D14.8 mm x 87–90 mm), fall back to tight-clearance helical interpolation
            // (<= tight_max_dia, e.g. D12 8D with R1.15–1.4 mm orbit) when no standard <= 0.8*D
            // end mill reaches — or when every <= 0.8*D candidate is ultra-slender (> 8D) while a
            // stiffer <= 8D tight-clearance end mill fits with healthy orbit clearance.
            if category == "end_mill" && !tight_fitting.is_empty() {
                if fitting.is_empty() {
                    fitting = tight_fitting;
                } else {
                    let best_std_ld = fitting
                        .iter()
                        .map(|c| cutter_ld_ratio(c))
                        .fold(f64::INFINITY, py_min2);
                    if best_std_ld > 8.05 {
                        let stiffer_tight: Vec<&Value> = tight_fitting
                            .into_iter()
                            .filter(|c| cutter_ld_ratio(c) < best_std_ld - 0.5)
                            .collect();
                        if !stiffer_tight.is_empty() {
                            fitting.extend(stiffer_tight);
                        }
                    }
                }
            }
            let chosen = best_cutter_refs(&fitting, material, depth, Some(diameter), true, 1.0, None)?;
            if let Some(chosen) = chosen.filter(|c| truthy(c)) {
                let mut record = Dict::new();
                record.insert("method".into(), json!(route));
                record.insert("tool".into(), _tool(chosen));
                record.insert("reach".into(), json!("ok"));
                record.extend(_cut_field(chosen, length, reach));
                bought = Some((Value::Object(record), chosen));
                break;
            }
        }
        if missing || tight_unrelieved {
            return Ok(match bought {
                Some((record, _)) => record,
                None => method,
            });
        }
        let (record, bought_cutter) = match bought {
            Some(found) => found,
            None => return Ok(method),
        };
        // An owned tool makes the hole: the purchase rule decides whether a catalogue tool is worth buying (#1404).
        let method_tool = or(get(&method, "tool"), empty_dict());
        let owned_tool = owned.iter().copied().find(|c| py_eq(get(c, "id"), get(method_tool, "id")));
        if let Some(owned_tool) = owned_tool.filter(|t| truthy(t)) {
            let context = match cutters.context().filter(|c| truthy(c)) {
                Some(c) => Some(c),
                None => Some(crate::milling_catalogue::cost_context_of(bought_cutter)).filter(|c| !c.is_null()),
            };
            let chosen = choose_purchase(Some(owned_tool), Some(bought_cutter), context, material, depth, Some(diameter), 1.0)?;
            if chosen.map_or(false, |c| std::ptr::eq(c, bought_cutter)) {
                return Ok(record);
            }
        }
        return Ok(method);
    }
    let mut drills: Vec<&Value> = Vec::new();
    for cutter in cutters.items.iter().copied() {
        if canonical_category(cutter) == Some("drill_bit") && (diameter_of(cutter)? - diameter).abs() <= DRILL_MATCH_MM {
            drills.push(cutter);
        }
    }
    let drills = py_sorted_by_key(
        drills,
        |c| {
            let is_short = _reach_status(c, length, reach) == "short";
            let r = py_float(or(get(c, "reach_mm"), &json!(0))).unwrap_or(0.0);
            // Stub-first among drills that reach the hole; keep longest failed drill when all are short.
            (is_short, PyFloat(if is_short { -r } else { r }))
        },
        false,
    );
    let mut short: Vec<&Value> = Vec::new();
    let mut mills: Vec<&Value> = Vec::new();
    let mut tight_mills: Vec<&Value> = Vec::new();
    for cutter in cutters.items.iter().copied() {
        if canonical_category(cutter) == Some("end_mill") && !stepped_shank_blocks_hole(cutter, diameter, length) {
            let cd = diameter_of(cutter)?;
            if cd <= diameter * INTERPOLATION_MAX_TOOL_RATIO + 1e-9 {
                mills.push(cutter);
            } else if cd > 0.0 && cd <= tight_max_dia + 1e-9 {
                tight_mills.push(cutter);
            }
        }
    }
    let mill_sort_key = |c: &&Value| {
        let d = diameter_of(c).unwrap_or(0.0);
        let r = _number(get(c, "reach_mm")).or_else(|| cutter_flute(c)).unwrap_or(0.0);
        // Largest fitting diameter first; among equal diameters prefer stub/non-relieved & shorter reach.
        (PyFloat(-d), cutter_has_relieved_neck(c), PyFloat(r))
    };
    let mills = py_sorted_by_key(mills, mill_sort_key, false);
    let tight_mills = py_sorted_by_key(tight_mills, mill_sort_key, false);
    let kinds = if mill_first { ["mill", "drill"] } else { ["drill", "mill"] };
    for kind in kinds {
        if kind == "drill" && !drills.is_empty() {
            let status = _reach_status(drills[0], length, reach);
            if status != "short" {
                let mut out = Dict::new();
                out.insert("method".into(), json!(DRILL));
                out.insert("tool".into(), _tool(drills[0]));
                out.insert("reach".into(), json!(status));
                out.extend(_cut_field(drills[0], length, reach));
                return Ok(Value::Object(out));
            }
            short.push(drills[0]);
        }
        if kind == "mill" {
            for mill in &mills {
                let status = _reach_status(mill, length, reach);
                if status != "short" {
                    let mut out = Dict::new();
                    out.insert("method".into(), json!(INTERPOLATION));
                    out.insert("tool".into(), _tool(mill));
                    out.insert("reach".into(), json!(status));
                    out.extend(_cut_field(mill, length, reach));
                    return Ok(Value::Object(out));
                }
                short.push(mill);
            }
        }
    }
    // Tight-clearance helical interpolation fallback when no exact drill and no <= 0.8*D end mill fits
    // (e.g. Ø6.0 mm shop end mill helically interpolating an ISO M6 Ø6.6 mm clearance hole).
    for mill in &tight_mills {
        let status = _reach_status(mill, length, reach);
        if status != "short" {
            let mut out = Dict::new();
            out.insert("method".into(), json!(INTERPOLATION));
            out.insert("tool".into(), _tool(mill));
            out.insert("reach".into(), json!(status));
            out.extend(_cut_field(mill, length, reach));
            return Ok(Value::Object(out));
        }
        short.push(mill);
    }
    // The tool to buy: a drill of the hole size with the assumed holder.
    let reach_value = reach.of(&json!({"category": "drill_bit", "diameter_mm": num_f(diameter)}));
    let deepest = Some(py_max2(reach_value.filter(|v| *v != 0.0).unwrap_or(0.0), length.filter(|v| *v != 0.0).unwrap_or(0.0)))
        .filter(|v| *v != 0.0);
    let mut needed = Dict::new();
    needed.insert("category".into(), json!("drill_bit"));
    needed.insert("diameter_mm".into(), num_f(py_round(diameter, 4)));
    needed.insert("reach_mm".into(), deepest.map(|d| num_f(py_round(d, 3))).unwrap_or(Value::Null));
    if let (Some(l), Some(d)) = (length.filter(|v| *v != 0.0), deepest) {
        if d > l + 1e-6 {
            needed.insert("flute_mm".into(), num_f(py_round(l, 3)));
        }
    }
    if cutters.has_context() {
        needed.insert("catalogue_checked".into(), json!(true));
        needed.insert("profile_incomplete".into(), json!(truthy(get(cutters.context.unwrap(), "profile_incomplete"))));
    }
    // A drill of the size that D2O has in the store but cannot assemble now says so (#1088).
    let mut stored = None;
    for item in cutters.not_assembled {
        if get_str(item, "category") == Some("drill_bit")
            && (py_float(or(get(item, "diameter_mm"), &json!(0)))? - diameter).abs() <= DRILL_MATCH_MM
        {
            stored = Some(item);
            break;
        }
    }
    let source = if needed.contains_key("catalogue_checked") { "that we have or can buy" } else { "that we have" };
    let length_t = length.filter(|v| *v != 0.0);
    let reason = if !short.is_empty() && length_t.is_some() && deepest.is_some() && deepest.unwrap() > length_t.unwrap() + 1e-6 {
        format!(
            "The hole floor is {} mm below the material above it. No Ø{} mm drill or end mill {} reaches it with {} mm of flute.",
            fmt_g(deepest.unwrap()),
            fmt_g(diameter),
            source,
            fmt_g(length_t.unwrap())
        )
    } else if !short.is_empty() && length_t.is_some() {
        format!("No Ø{} mm drill or end mill {} is as long as the hole ({} mm).", fmt_g(diameter), source, fmt_g(length_t.unwrap()))
    } else if let Some(stored) = stored.filter(|s| truthy(s)) {
        format!("We have a Ø{} mm drill in the store, but cannot use it now: {}", fmt_g(diameter), py_str(get(stored, "reason")))
    } else {
        format!(
            "We do not have a Ø{} mm drill or a flat end mill of Ø{} mm or less.",
            fmt_g(diameter),
            fmt_g(diameter * INTERPOLATION_MAX_TOOL_RATIO)
        )
    };
    Ok(json!({"method": MISSING, "tool": null, "needed_tool": Value::Object(needed),
              "reach": if short.is_empty() { Value::Null } else { json!("short") }, "reason": reason}))
}

// py: backend/app/services/milling_hole_methods.py::_record @ fee92509bf9d
pub fn _record(found: Option<&Value>, cutters: &[Value]) -> Option<Value> {
    let tool = or(get(found.unwrap_or(&NONE), "tool"), empty_dict());
    let hit = cutters
        .iter()
        .find(|c| py_eq(get(c, "id"), get(tool, "id")) && py_eq(get(c, "assembly_id"), get(tool, "assembly_id")))
        .filter(|c| truthy(c));
    match hit {
        Some(c) => Some(c.clone()),
        None => Some(tool.clone()).filter(truthy),
    }
}

// py: backend/app/services/milling_hole_methods.py::_buys @ d393e9ab9236
pub fn _buys(record: Option<&Value>) -> bool {
    matches!(record, Some(r) if truthy(r) && crate::milling_catalogue::is_catalogue(r)) // py-suspect-ok
}

/// Hole method selection for a customer-marked tapped hole (`feature_intents`):
/// uses the standard tap-drill diameter with a standard drill-point cone bottom (never requiring
/// an unreachable flat-bottom end mill at the floor of a blind tapped hole).
pub fn tap_drill_hole_method(
    tap_drill_diameter: f64,
    length: Option<f64>,
    cutters: &OwnedCutters,
    reach: Reach,
    through: bool,
    material: Option<&str>,
) -> ScResult<Value> {
    cheaper_hole_method(tap_drill_diameter, length, cutters, reach, false, None, through, material)
}

/// The owned drills that are smaller than the hole by less than its general tolerance (`class`: f, m, c or v), the
/// largest first, each with the cutter list of that size. A larger drill is never in the list: a drill cuts over its size.
pub fn drills_within_tolerance(diameter: f64, class: &str, cutters: &OwnedCutters) -> Vec<(f64, OwnedCutters)> {
    let Some(tolerance) = crate::feature_tolerances::iso_2768_linear_mm(Some(diameter), class) else {
        return Vec::new();
    };
    let mut sizes: IndexMap<i64, (f64, Vec<Value>)> = IndexMap::new();
    for cutter in &cutters.items {
        if canonical_category(cutter) != Some("drill_bit") || crate::milling_catalogue::is_catalogue(cutter) {
            continue;
        }
        let Ok(size) = diameter_of(cutter) else { continue };
        let under = diameter - size;
        if under > DRILL_MATCH_MM && under <= tolerance - DRILL_UNDER_SIZE_MM + 1e-9 {
            let row = sizes
                .entry((size * 1000.0).round() as i64)
                .or_insert_with(|| (size, Vec::new()));
            row.1.push(cutter.clone());
        }
    }
    let mut out: Vec<(f64, OwnedCutters)> = sizes
        .into_values()
        .map(|(size, items)| (size, OwnedCutters::__init__(items, None, None)))
        .collect();
    out.sort_by(|a, b| b.0.total_cmp(&a.0));
    out
}

// py: backend/app/services/milling_hole_methods.py::cheaper_hole_method @ c673d330b823
/// The method of a hole by the lower total cost (B6). Python defaults: `reach=None`, `floor=False`,
/// `floor_mills=None`, `through=False`, `material=None`.
pub fn cheaper_hole_method(
    diameter: f64,
    length: Option<f64>,
    cutters: &OwnedCutters,
    reach: Reach,
    floor: bool,
    floor_mills: Option<&OwnedCutters>,
    through: bool,
    material: Option<&str>,
) -> ScResult<Value> {
    use crate::milling_catalogue::{hole_cost, purchase_rule, tool_purchase_price, LOWEST_PRICE, WHEN_NEEDED};
    let context = cutters.context();
    let all = cutters.view();
    let drills = all.with_items(cutters.items.iter().filter(|c| canonical_category(c) == Some("drill_bit")).collect());
    let mills = all.with_items(cutters.items.iter().filter(|c| canonical_category(c) == Some("end_mill")).collect());
    let drill = hole_method_view(diameter, length, &drills, reach, false)?;
    let mut drill = if get_str(&drill, "method") == Some(MISSING) { None } else { Some(drill) };
    if let Some(found_drill) = drill.clone() {
        if floor {
            let floor_view = floor_mills.map(OwnedCutters::view);
            let found = floor_method_view(diameter, length, Some(get(&found_drill, "tool")).filter(|t| !t.is_null()), floor_view.as_ref().unwrap_or(&mills), reach)?;
            drill = Some(match found.filter(truthy) {
                Some(found) => {
                    let with_tool = with_key(&found_drill, "floor_tool", get(&found, "tool").clone());
                    with_key(&with_tool, "floor_mm", get(&found, "floor_mm").clone())
                }
                None => with_key(&found_drill, "drill_point", json!(true)),
            });
        }
    }
    let mill = hole_method_view(diameter, length, &mills, reach, true)?;
    let mill = if get_str(&mill, "method") == Some(MISSING) { None } else { Some(mill) };
    if drill.as_ref().map_or(false, |d| truthy(get(d, "drill_point"))) && mill.is_some() {
        drill = None; // the drill point would stay at the flat floor: the end mill makes the floor as drawn
    }
    let (drill, mill) = match (drill, mill) {
        (None, None) => return hole_method_view(diameter, length, &all, reach, false),
        (Some(d), None) => return Ok(d),
        (None, Some(m)) => return Ok(m),
        (Some(d), Some(m)) => (d, m),
    };
    let selected = cutters.items.iter().find_map(|c| Some(get(c, "selected_material")).filter(|m| truthy(m)).and_then(|m| m.as_str()));
    let material = match material {
        Some(m) if !m.is_empty() => Some(m),
        _ => selected,
    };
    let depth = or_num(length, Some(1.0)).unwrap();
    let mut details: IndexMap<String, Value> = IndexMap::new();
    let items = &cutters.items;
    let mut cost = |found: &Value, method: &str, name: &str| -> ScResult<Option<f64>> {
        let record = _record(Some(found), items);
        let tool_name = get(or(get(found, "tool"), empty_dict()), "name").clone();
        let detail = details.entry(name.to_string()).or_insert_with(|| json!({"tool": tool_name}));
        let mut value = match &record {
            Some(record) => hole_cost(record, diameter, depth, method, material, context, through, Some(&mut *detail))?,
            None => None,
        };
        if value.is_some() && truthy(get(found, "floor_tool")) {
            let floor_record = _record(Some(&json!({"tool": get(found, "floor_tool").clone()})), items);
            let mut extra_detail = json!({});
            let floor_depth = py_max2(py_float(or(get(found, "floor_mm"), &json!(0.5)))?, 0.1);
            let extra = match &floor_record {
                Some(r) => hole_cost(r, diameter, floor_depth, INTERPOLATION, material, context, false, Some(&mut extra_detail))?,
                None => None,
            };
            value = extra.map(|e| value.unwrap() + e);
            if extra.is_some() {
                if let Value::Object(map) = detail {
                    map.insert("floor_tool".into(), get(get(found, "floor_tool"), "name").clone());
                    map.insert("floor_seconds".into(), get(&extra_detail, "seconds").clone());
                    map.insert("floor_wear_inr".into(), get(&extra_detail, "wear_inr").clone());
                }
            }
        }
        if let Some(v) = value {
            if let Value::Object(map) = detail {
                map.insert("inr".into(), num_f(py_round(v, 4)));
            }
        }
        Ok(value)
    };
    let drill_cost = cost(&drill, DRILL, "drill")?;
    let mill_cost = cost(&mill, INTERPOLATION, "circular")?;
    let (drill_cost, mill_cost) = match (drill_cost, mill_cost) {
        (Some(d), Some(m)) => (d, m),
        _ => return Ok(if floor { mill } else { drill }),
    };
    let choice = [("drill", &drill), ("circular", &mill)];
    let (mut cheaper, mut other) = if drill_cost <= mill_cost { (0usize, 1usize) } else { (1, 0) };
    let costs = [drill_cost, mill_cost];
    let buy: Vec<bool> = choice
        .iter()
        .map(|(_, found)| {
            _buys(_record(Some(found), items).as_ref())
                || _buys(_record(Some(&json!({"tool": get(found, "floor_tool").clone()})), items).as_ref())
        })
        .collect();
    let rule = purchase_rule(context);
    if buy[cheaper] && !buy[other] && rule != LOWEST_PRICE {
        let price = tool_purchase_price(&_record(Some(choice[cheaper].1), items).filter(truthy).unwrap_or_else(|| json!({})));
        if rule == WHEN_NEEDED || (costs[other] - costs[cheaper]) < price {
            std::mem::swap(&mut cheaper, &mut other);
        }
    }
    for (index, (name, found)) in choice.iter().enumerate() {
        if buy[index] {
            let price = tool_purchase_price(&_record(Some(found), items).filter(truthy).unwrap_or_else(|| json!({})));
            if let Some(Value::Object(map)) = details.get_mut(*name) {
                map.insert("buy_inr".into(), num_f(py_round(price, 2)));
            }
        }
    }
    let mut out = with_key(choice[cheaper].1, "costs", Value::Object(details.into_iter().collect()));
    Ok(out)
}

// py: backend/app/services/milling_hole_methods.py::floor_cone_mm @ 0265efa5d1aa
/// The height of the cone that the drill point leaves at a flat floor of a hole of `diameter`.
pub fn floor_cone_mm(diameter: f64, drill: Option<&Value>) -> f64 {
    let drill = drill.filter(|d| truthy(d)).unwrap_or(empty_dict());
    let mut point = or_num(_number(get(drill, "tip_angle_deg")), _number(get(drill, "point_angle_deg"))).unwrap_or(ASSUMED_DRILL_POINT_DEG);
    // Flat-bottom / indexable U-drills declare a 180° point angle and produce zero tip cone.
    if (point - 180.0).abs() <= 1e-6 {
        return 0.0;
    }
    if !(point < 180.0) {
        point = ASSUMED_DRILL_POINT_DEG;
    }
    diameter / 2.0 / (point / 2.0).to_radians().tan()
}

// py: backend/app/services/milling_hole_methods.py::_in_hole @ b23a418aa0f3
/// The cutter in a drilled hole: a shank that passes the hole reaches the projection from the holder.
pub fn _in_hole(cutter: &Value, diameter: f64) -> Value {
    let (shank, projection) = (_number(get(cutter, "shank_diameter_mm")), _number(get(cutter, "stickout_mm")));
    if let (Some(shank), Some(projection)) = (shank, projection) {
        if shank <= diameter - SHANK_CLEARANCE_MM + 1e-9 && projection > _number(get(cutter, "reach_mm")).unwrap_or(0.0) {
            return with_key(cutter, "reach_mm", num_f(projection));
        }
    }
    cutter.clone()
}

// py: backend/app/services/milling_hole_methods.py::floor_method @ dd6b88c7061e
/// The end mill that flattens the floor of a drilled hole (d2o#1706), or None. Python default: `reach=None`.
pub fn floor_method(diameter: f64, depth: Option<f64>, drill: Option<&Value>, cutters: &OwnedCutters, reach: Reach) -> ScResult<Option<Value>> {
    // py-suspect-ok: the body is the borrowed-list form below (a13, PT-004132 profile).
    floor_method_view(diameter, depth, drill, &cutters.view(), reach)
}

/// `floor_method` on a borrowed cutter list.
pub fn floor_method_view(diameter: f64, depth: Option<f64>, drill: Option<&Value>, cutters: &CutterView<'_>, reach: Reach) -> ScResult<Option<Value>> {
    let cone = py_round(floor_cone_mm(diameter, drill) + FLOOR_ALLOWANCE_MM, 3);
    let mills: Vec<Value> = cutters
        .items
        .iter()
        .copied()
        .filter(|c| canonical_category(c) == Some("end_mill") && crate::milling_end_mill_rule::hole_floor_fits(c, diameter, depth))
        .map(|c| _in_hole(c, diameter))
        .collect();
    if mills.is_empty() {
        return Ok(None);
    }
    let mills = cutters.with_items(mills.iter().collect());
    let reach = if reach.is_none() { Reach::Num(depth) } else { reach };
    let found = hole_method_view(diameter, Some(cone), &mills, reach, true)?;
    if get_str(&found, "method") == Some(INTERPOLATION) {
        return Ok(Some(with_key(&found, "floor_mm", num_f(cone))));
    }
    Ok(None)
}

// py: backend/app/services/milling_hole_methods.py::missing_tool_summary @ 4a6cc4ad4f0e
/// The missing drills, one row for each size and reach, with their holes.
pub fn missing_tool_summary(methods: &[Value]) -> ScResult<Vec<Value>> {
    let item_of = |d: &Value, key: &str| -> ScResult<Value> {
        as_dict(d).and_then(|m| m.get(key)).cloned().ok_or_else(|| ScError::key_error(format!("'{}'", key)))
    };
    let mut rows: Vec<(Vec<Value>, Value)> = Vec::new();
    for item in methods {
        if get_str(item, "method") != Some(MISSING) {
            continue;
        }
        let needed = item_of(item, "needed_tool")?;
        let key = vec![item_of(&needed, "category")?, item_of(&needed, "diameter_mm")?, get(&needed, "reach_mm").clone(), get(&needed, "flute_mm").clone()];
        let hole_id = item_of(item, "hole_id")?;
        let position = rows.iter().position(|(k, _)| k.len() == key.len() && k.iter().zip(&key).all(|(a, b)| py_eq(a, b)));
        let index = match position {
            Some(index) => index,
            None => {
                let mut row = with_key(&needed, "hole_ids", json!([]));
                row = with_key(&row, "reason", get(item, "reason").clone());
                rows.push((key, row));
                rows.len() - 1
            }
        };
        if let Some(Value::Array(ids)) = rows[index].1.get_mut("hole_ids") {
            ids.push(hole_id);
        }
    }
    let mut keyed = Vec::new();
    for (_, row) in rows {
        let diameter = py_float(get(&row, "diameter_mm"))?;
        let reach = py_float(or(get(&row, "reach_mm"), &json!(0)))?;
        keyed.push(((PyFloat(diameter), PyFloat(reach)), row));
    }
    Ok(py_sorted_by_key(keyed, |(key, _)| *key, false).into_iter().map(|(_, row)| row).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fractional_deep_hole_falls_back_to_stiff_tight_clearance_helical_interpolation() {
        let cutters = OwnedCutters::__init__(
            vec![
                // Owned shop tools — too short for an 89.6 mm deep D14.8 mm hole.
                json!({
                    "id": "em10_owned", "category": "end_mill", "name": "10mm Flat End Mill",
                    "diameter_mm": 10.0, "flute_mm": 28.0, "reach_mm": 50.0,
                    "neck_diameter_mm": 9.4, "neck_length_mm": 50.0, "shank_diameter_mm": 10.0,
                    "flutes": 3, "source": "owned", "owned": true
                }),
                json!({
                    "id": "em12_owned", "category": "end_mill", "name": "12mm Flat End Mill",
                    "diameter_mm": 12.0, "flute_mm": 32.0, "reach_mm": 55.0,
                    "neck_diameter_mm": 11.4, "neck_length_mm": 55.0, "shank_diameter_mm": 12.0,
                    "flutes": 3, "source": "owned", "owned": true
                }),
                // Standard DIN340 drills step by 0.5 mm above 13 mm — no exact 14.8 / 14.3 drill.
                json!({
                    "id": "cat_drill_14_5", "category": "drill_bit", "name": "DIN340 HSS-Co 14.5",
                    "diameter_mm": 14.5, "flute_mm": 144.0, "reach_mm": 192.0, "max_depth_mm": 129.5,
                    "flutes": 2, "tip_angle_deg": 135.0, "source": "catalogue", "owned": false, "price_inr": 600.0
                }),
                // Market end mills: D10 8D (short), D10 10D (slender 10D), D12 8D (stiffer 8D, tight clearance).
                json!({
                    "id": "cat_ln_10_8d", "category": "end_mill", "name": "Long-neck end mill D10 reach 8D",
                    "diameter_mm": 10.0, "flute_mm": 15.0, "reach_mm": 80.0,
                    "neck_diameter_mm": 9.2, "neck_length_mm": 80.0, "shank_diameter_mm": 10.0,
                    "flutes": 2, "source": "catalogue", "owned": false, "price_inr": 3400.0
                }),
                json!({
                    "id": "cat_ln_10_10d", "category": "end_mill", "name": "Long-neck end mill D10 reach 10D",
                    "diameter_mm": 10.0, "flute_mm": 15.0, "reach_mm": 100.0,
                    "neck_diameter_mm": 9.2, "neck_length_mm": 100.0, "shank_diameter_mm": 10.0,
                    "flutes": 2, "source": "catalogue", "owned": false, "price_inr": 4100.0
                }),
                json!({
                    "id": "cat_ln_12_8d", "category": "end_mill", "name": "Long-neck end mill D12 reach 8D",
                    "diameter_mm": 12.0, "flute_mm": 18.0, "reach_mm": 96.0,
                    "neck_diameter_mm": 11.04, "neck_length_mm": 96.0, "shank_diameter_mm": 12.0,
                    "flutes": 2, "source": "catalogue", "owned": false, "price_inr": 4600.0
                }),
            ],
            None,
            None,
        );

        for (dia, depth) in [(14.8, 89.6), (14.3, 87.3)] {
            let res = cheaper_hole_method(dia, Some(depth), &cutters, Reach::Num(Some(depth)), false, None, false, None)
                .expect("cheaper_hole_method");
            assert_eq!(get_str(&res, "method"), Some(INTERPOLATION), "D{dia} x {depth} must route to helical interpolation");
            assert_eq!(
                get_str(get(&res, "tool"), "id"),
                Some("cat_ln_12_8d"),
                "D{dia} x {depth} must pick stiffer D12 8D over slender D10 10D"
            );
        }
    }

    #[test]
    fn owned_hole_selection_prefers_stub_over_long_reach() {
        let cutters = OwnedCutters::__init__(
            vec![
                json!({
                    "id": "drill_8_long", "category": "drill_bit", "name": "8mm Long Drill",
                    "diameter_mm": 8.0, "flute_mm": 100.0, "reach_mm": 120.0, "flutes": 2,
                    "tip_angle_deg": 118.0, "source": "owned", "owned": true
                }),
                json!({
                    "id": "drill_8_stub", "category": "drill_bit", "name": "8mm Stub Drill",
                    "diameter_mm": 8.0, "flute_mm": 35.0, "reach_mm": 45.0, "flutes": 2,
                    "tip_angle_deg": 118.0, "source": "owned", "owned": true
                }),
                json!({
                    "id": "em_10_long", "category": "end_mill", "name": "10mm Long-Neck End Mill",
                    "diameter_mm": 10.0, "flute_mm": 15.0, "reach_mm": 60.0,
                    "neck_diameter_mm": 9.2, "neck_length_mm": 60.0, "shank_diameter_mm": 10.0,
                    "flutes": 3, "source": "owned", "owned": true
                }),
                json!({
                    "id": "em_10_std", "category": "end_mill", "name": "10mm Standard End Mill",
                    "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 30.0,
                    "shank_diameter_mm": 10.0, "flutes": 3, "source": "owned", "owned": true
                }),
            ],
            None,
            None,
        );

        let drill_res = hole_method(8.0, Some(20.0), &cutters, Reach::Num(Some(20.0)), false).unwrap();
        assert_eq!(get_str(&drill_res, "method"), Some(DRILL));
        assert_eq!(get_str(get(&drill_res, "tool"), "id"), Some("drill_8_stub"));

        let bore_res = hole_method(14.0, Some(18.0), &cutters, Reach::Num(Some(18.0)), true).unwrap();
        assert_eq!(get_str(&bore_res, "method"), Some(INTERPOLATION));
        assert_eq!(get_str(get(&bore_res, "tool"), "id"), Some("em_10_std"));
    }

    #[test]
    fn stepped_shank_micro_end_mill_blocked_without_neck_relief() {
        let bad = json!({
            "id": "em3_stepped", "category": "end_mill", "name": "3mm Stepped Shank",
            "diameter_mm": 3.0, "flute_mm": 8.0, "reach_mm": 30.0, "shank_diameter_mm": 6.0,
            "flutes": 2, "source": "owned", "owned": true
        });
        let good = json!({
            "id": "em3_ln8d", "category": "end_mill", "name": "3mm Long-Neck 8D",
            "diameter_mm": 3.0, "flute_mm": 4.5, "reach_mm": 24.0,
            "neck_diameter_mm": 2.76, "neck_length_mm": 24.0, "shank_diameter_mm": 4.0,
            "flutes": 2, "source": "catalogue", "owned": false
        });
        assert!(stepped_shank_blocks_hole(&bad, 5.0, Some(20.0)));
        assert!(!stepped_shank_blocks_hole(&good, 5.0, Some(20.0)));
    }
}
