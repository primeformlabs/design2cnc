//! 1:1 Rust port of `backend/app/services/machining_math_review.py` (615 lines, 14 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - The plan is its dict (`MachiningGeometryPlan.to_dict`), and each plan step is its dict
//!   (`MachiningPlanOperation.to_dict`). The plan structs of `machining_plan` are stubs of another agent.
//! - The body is its dict (`id`, `geometry_data`).
//! - `inputs` is `MathReviewInputs` (Python: a dict with the keys `milling_cutters` and `lathe_handoffs`).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_hole_methods::OwnedCutters;
use crate::shared::prelude::*;

pub const MATERIAL_MODEL: &str = "none";
pub const HOLE_TYPES: &[&str] = &["drill", "side_drill", "bore", "side_bore_rough", "side_bore_finish", "semi_cylindrical_groove"];
pub const POCKET_STEP_TYPES: &[&str] = &["pocket", "profile_pocket", "profile_pocket_exact", "slot_mill"];
// "profile_pocket" (the raised housing profile of machining_plan) too: without the end mill rule its step was ready with
// no tool, and the release program then found no end mill for its 58 mm wall (route C UI run, PT-003633).
pub const END_MILL_TYPES: &[&str] = &[
    "face_mill",
    "level_rough",
    "finish_envelope",
    "slot_mill",
    "pocket",
    "profile_pocket",
    "profile_pocket_exact",
    "keyway_milling",
    "dome_mill",
    "turned_profile",
];

/// Current machining review version shared with the price input key.
pub use d2cnc_milling_math::DEFAULT_MACHINING_PLAN_VERSION as MACHINING_PLAN_VERSION;

/// `d[key]` (KeyError when the key is missing, TypeError when `d` is no dict).
fn _item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    match d {
        Value::Object(map) => map.get(key).ok_or_else(|| ScError::key_error(py_repr(&Value::from(key)))),
        _ => Err(ScError::type_error(format!("'{}' object is not subscriptable", py_repr(d)))),
    }
}

/// `str(value or default)`.
fn _str_or(value: &Value, default: &str) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        default.to_string()
    }
}

/// `a or b` on values.
fn _or_value(a: &Value, b: Value) -> Value {
    if truthy(a) {
        a.clone()
    } else {
        b
    }
}

/// The dict of a value, or an empty dict (Python: `value or {}` read as a dict).
fn _dict_of(value: &Value) -> Dict {
    as_dict(value).cloned().unwrap_or_default()
}

// py: backend/app/services/machining_math_review.py::_number @ 60ab426c34bf
pub fn _number(value: &Value) -> Option<f64> {
    let number = match py_float(value) {
        Ok(number) => number,
        Err(_) => return None,
    };
    if number == number && number.abs() != f64::INFINITY {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/machining_math_review.py::tool_source @ 9eaeed4ae3f6
/// The source of a planned tool on the Milling card and in `d2o process milling`: `catalogue` (a tool to buy)
/// or `owned`, as the plan chose it (d2o#2128: a tool to buy had no source).
pub fn tool_source(tool: &Value) -> &'static str {
    let catalogue = get_str(tool, "source") == Some("catalogue")
        || *get(tool, "owned") == Value::Bool(false)
        || ["assembly_id", "catalog_id"].iter().any(|key| _str_or(get(tool, key), "").starts_with("CAT-"));
    if catalogue {
        "catalogue"
    } else {
        "owned"
    }
}

// py: backend/app/services/machining_math_review.py::_tool @ e3ecc93c2553
pub fn _tool(tool: &Value) -> Option<Value> {
    if !is_dict(tool) || !(truthy(get(tool, "id")) || truthy(get(tool, "assembly_id"))) {
        return None;
    }
    use crate::milling_plan_match::owned_cutter_id;
    let cutter = owned_cutter_id(tool);
    let mut result = Dict::new();
    result.insert("catalog_id".into(), Value::from(py_str(or(get(tool, "assembly_id"), get(tool, "id")))));
    result.insert("tool_type".into(), get(tool, "category").clone());
    result.insert("diameter_mm".into(), _number(get(tool, "diameter_mm")).map(num_f).unwrap_or(Value::Null));
    result.insert("label".into(), get(tool, "name").clone());
    result.insert("source".into(), Value::from(tool_source(tool)));
    if let Some(cutter) = cutter.filter(|cutter| !cutter.is_empty()) {
        result.insert("cutter_id".into(), Value::from(cutter));
    }
    if truthy(get(tool, "catalogue_id")) {
        result.insert("catalogue_id".into(), get(tool, "catalogue_id").clone());
    }
    Some(Value::Object(result))
}

// py: backend/app/services/machining_math_review.py::_tool_record @ cf2bf8fd5670
pub fn _tool_record<'a>(tool: &Value, by_key: &IndexMap<String, &'a Value>) -> Option<&'a Value> {
    let first = by_key.get(&_str_or(get(tool, "cutter_id"), "")).copied();
    if first.map_or(false, truthy) {
        return first;
    }
    by_key.get(&_str_or(get(tool, "catalog_id"), "")).copied()
}

// py: backend/app/services/machining_math_review.py::_dominates @ 4f326ad568fe
/// `first` does every cut of `second`: the same kind and cutting diameter, at least its flute and its reach.
pub fn _dominates(first: &Value, second: &Value) -> bool {
    use crate::milling_hole_methods::cutter_flute;
    fn size(record: &Value, key: &str) -> f64 {
        let flute = if key == "flute_mm" { cutter_flute(record) } else { None };
        or_num(or_num(_number(get(record, key)), flute), Some(0.0)).unwrap()
    }
    size(first, "flute_mm") >= size(second, "flute_mm") - 1e-6 && size(first, "reach_mm") >= size(second, "reach_mm") - 1e-6
}

/// The group key of `consolidate_tools`: (kind, round(diameter, 2), radius, tip angle, pitch). The floats are
/// compared as Python compares them (-0.0 == 0.0).
#[derive(Clone, PartialEq, Eq, Hash)]
struct _ToolKey(String, u64, Option<u64>, Option<u64>, String);

fn _float_key(x: f64) -> u64 {
    (x + 0.0).to_bits()
}

// py: backend/app/services/machining_math_review.py::consolidate_tools @ f72f6613a31b
/// One tool for one cut in a plan (B6, route C: two Ø4 end mills and two D25 end mills in one part). After the tool
/// of each step is chosen, the steps whose tools have the same kind and the same cutting diameter take one tool that
/// does every cut of the others (`_dominates`: at least their flute and reach): an owned tool first, then the tool
/// that the most steps use, then the lower piece price. An owned tool is never replaced by a tool to buy. The price
/// program and the release take the tools of the steps (`milling_plan_match.plan_tools`). Returns the number of
/// steps whose tool changed.
pub fn consolidate_tools(operations: &mut [Value], cutters: Option<&OwnedCutters>) -> ScResult<i64> {
    let mut by_key: IndexMap<String, &Value> = IndexMap::new();
    let cutter_items: &[Value] = cutters.map(|cutters| cutters.items.as_slice()).unwrap_or(&[]);
    for cutter in cutter_items {
        for key in [get(cutter, "id"), get(cutter, "assembly_id")] {
            if truthy(key) {
                by_key.entry(py_str(key)).or_insert(cutter);
            }
        }
    }
    // Each member: (the tool, its cutter record).
    let mut groups: IndexMap<_ToolKey, IndexMap<String, (Value, &Value)>> = IndexMap::new();
    let mut uses: IndexMap<String, i64> = IndexMap::new();
    for row in operations.iter() {
        if get_str(row, "status") != Some("ready") {
            continue;
        }
        for native in items_if_list(get(row, "native_operations")) {
            let tool = if is_dict(native) { get(native, "tool") } else { &NONE };
            let record = if is_dict(tool) { _tool_record(tool, &by_key) } else { None };
            let diameter = _number(get(tool, "diameter_mm"));
            let (record, diameter) = match (record, diameter) {
                (Some(record), Some(diameter)) if diameter != 0.0 => (record, diameter),
                _ => continue,
            };
            let key = _ToolKey(
                py_str(or(get(tool, "tool_type"), get(record, "category"))),
                _float_key(py_round(diameter, 2)),
                _number(get(record, "radius_mm")).map(_float_key),
                _number(get(record, "tip_angle_deg")).map(_float_key),
                _str_or(get(record, "pitch_mm"), ""),
            );
            let identifier = py_str(get(tool, "catalog_id"));
            groups.entry(key).or_default().insert(identifier.clone(), (tool.clone(), record));
            *uses.entry(identifier).or_insert(0) += 1;
        }
    }
    let mut replace: IndexMap<String, Value> = IndexMap::new();
    for members in groups.values() {
        if members.len() < 2 {
            continue;
        }
        // rank(identifier): (not owned, -uses, piece price, identifier).
        let mut ranked: Vec<(bool, i64, f64, String)> = Vec::new();
        for (identifier, (tool, record)) in members {
            let price = py_float(&_or_value(get(record, "price_inr"), json!(0)))?;
            let pack = py_max2(py_float(&_or_value(get(record, "pack_qty"), json!(1)))?, 1.0);
            ranked.push((
                get_str(tool, "source") != Some("owned"),
                -uses.get(identifier).copied().unwrap_or(0),
                price / pack,
                identifier.clone(),
            ));
        }
        ranked.sort_by(|a, b| {
            a.0.cmp(&b.0)
                .then(a.1.cmp(&b.1))
                .then(a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal))
                .then(a.3.cmp(&b.3))
        });
        for (_, _, _, identifier) in ranked {
            let (keeper_tool, keeper_record) = &members[&identifier];
            for (other, (item_tool, item_record)) in members {
                if *other == identifier || replace.contains_key(other) || replace.contains_key(&identifier) {
                    continue;
                }
                if get_str(keeper_tool, "source") != Some("owned") && get_str(item_tool, "source") == Some("owned") {
                    continue;
                }
                if _dominates(keeper_record, item_record) {
                    replace.insert(other.clone(), keeper_tool.clone());
                }
            }
        }
    }
    let mut changed = 0;
    for row in operations.iter_mut() {
        let natives = match row.get_mut("native_operations").and_then(Value::as_array_mut) {
            Some(natives) => natives,
            None => continue,
        };
        for native in natives.iter_mut() {
            let tool = match native.get("tool") {
                Some(tool) if is_dict(native) && is_dict(tool) => tool,
                _ => continue,
            };
            let identifier = py_str(get(tool, "catalog_id"));
            let keeper = match replace.get(&identifier) {
                Some(keeper) => keeper,
                None => continue,
            };
            let mut merged = _dict_of(keeper);
            if truthy(get(tool, "assumed")) {
                merged.insert("assumed".into(), _item(tool, "assumed")?.clone());
            }
            merged.insert("consolidated_from".into(), get(tool, "label").clone());
            native["tool"] = Value::Object(merged);
            changed += 1;
        }
    }
    Ok(changed)
}

pub const ROUGHING_STEP_TYPES: &[&str] = &["face_mill", "level_rough", "finish_envelope"];
pub const CUTTER_WORDS: &[(&str, &str)] = &[
    ("end_mill", "end mill"),
    ("roughing_end_mill", "roughing end mill"),
    ("indexable_end_mill", "indexable end mill"),
    ("face_mill", "face mill"),
    ("high_feed_mill", "high-feed mill"),
    ("ball_end_mill", "ball end mill"),
    ("corner_radius_end_mill", "corner-radius end mill"),
    ("bull_nose", "corner-radius end mill"),
];

fn _cutter_word(kind: &str) -> &'static str {
    CUTTER_WORDS.iter().find(|(key, _)| *key == kind).map(|(_, word)| *word).unwrap_or("cutter")
}

// py: backend/app/services/machining_math_review.py::roughing_cutters @ 06fa380c5893
/// The facing, roughing and outside profile cutter of each step, as the price chooses them (#1404,
/// `milling_time.formula_program` with the cutter context of the plan; one part, as the plan is for one part).
/// `timed`: gets `total_seconds`, the formula time of the part, when the formula times every step (the time check
/// of the program, `milling_program.time_check`). Python default: `timed=None`.
pub fn roughing_cutters(
    body: &Value,
    node_id: Option<&str>,
    plan: &Value,
    part: &Value,
    cutters: Option<&OwnedCutters>,
    face_rows: &[Value],
    timed: Option<&mut Dict>,
) -> ScResult<Dict> {
    let empty = Value::Object(Dict::new());
    let context = match cutters {
        Some(cutters) if cutters.context.as_ref().map_or(false, truthy) => cutters.context.as_ref().unwrap(),
        _ => &empty,
    };
    let rates = or(get(context, "rates"), &empty);
    let machine = get(context, "machine");
    if !truthy(machine) || !truthy(rates) {
        return Ok(Dict::new());
    }
    use crate::cutting_data_model::milling_cutting_group;
    use crate::face_check::stock_volume;
    use crate::milling_cutting_data::tightest_tolerance_mm;
    use crate::milling_time::formula_program;
    use crate::hooks::selected_configuration;
    use crate::tool_wear::iso_group;
    let cfg = selected_configuration(body, node_id);
    // The cutters for the part's material only, as the holes of the plan and the price (#878): an assembly for steel
    // is no program tool for an aluminium part.
    use crate::milling_hole_methods::material_key;
    let key = material_key(get(&cfg, "material_family"), get(&cfg, "material_grade"));
    let cutters = crate::machining_plan::cutters_for_material_aliased(cutters, key.as_deref());
    let group = milling_cutting_group(&cfg);
    let cutting = get(get(get(rates, "cutting_data"), "groups"), group);
    let cutting = if cutting.is_null() { None } else { Some(cutting) };
    let removal = py_max2(
        or_num(stock_volume(get(plan, "stock")), Some(0.0)).unwrap() - or_num(_number(get(part, "volume")), Some(0.0)).unwrap(),
        0.0,
    );
    let iso = iso_group(&json!({"material_family": get(&cfg, "material_family")}), None);
    let result = match formula_program(
        plan,
        part,
        cutters.as_ref(),
        cutting,
        rates,
        Some(&json!({"values": machine})),
        Some(removal),
        Some(face_rows),
        Some(group),
        iso.as_deref(),
        1,
        tightest_tolerance_mm(Some(&cfg))?,
    ) {
        Ok(result) => result,
        // The review keeps the end mill of its own check.
        Err(_) => return Ok(Dict::new()),
    };
    if let Some(timed) = timed {
        if get_str(&result, "status") == Some("complete") && num_truthy(_number(get(&result, "total_seconds"))) {
            timed.insert("total_seconds".into(), num_f(py_float(_item(&result, "total_seconds")?)?));
        }
    }
    let mut chosen = Dict::new();
    for item in as_list(get(&result, "operations")) {
        if truthy(get(item, "tool")) {
            chosen.insert(py_str(_item(item, "id")?), _item(item, "tool")?.clone());
        }
    }
    Ok(chosen)
}

// py: backend/app/services/machining_math_review.py::rest_tools @ 4c71ab7dbc71
/// The end mills of a level roughing or outside profile rest pass (d2o#1632, #2231): each size smaller than the
/// step's cutter, with its reach (`wall_reach` for a vertical wall such as the outside profile, else reach/flute),
/// largest first. Owned tools come before catalogue tools of the same diameter; a catalogue tool of the same diameter
/// is included after an owned one only when it reaches deeper, so owned cutters are never displaced by catalogue tools
/// when they already reach. Python default: `wall_limited=False`.
pub fn rest_tools(end_mills: &[Value], larger_than: f64, wall_limited: Option<bool>) -> Vec<Value> {
    let wall_limited = wall_limited.unwrap_or(false);
    use crate::milling_end_mill_rule::wall_reach;
    use crate::milling_hole_methods::cutter_flute;
    // Each bucket entry: (diameter, its "_reach", the tool dict without "_reach").
    let mut owned_best: Vec<(f64, f64, Dict)> = Vec::new();
    let mut cat_best: Vec<(f64, f64, Dict)> = Vec::new();
    for mill in end_mills {
        let diameter = or_num(_number(get(mill, "diameter_mm")), Some(0.0)).unwrap();
        if diameter <= 0.0 || diameter >= larger_than - 1e-6 {
            continue;
        }
        let reach = if wall_limited {
            wall_reach(mill)
        } else {
            or_num(or_num(_number(get(mill, "reach_mm")), cutter_flute(mill)), Some(0.0)).unwrap()
        };
        if reach <= 0.0 {
            continue;
        }
        let is_cat = get_str(mill, "source") == Some("catalogue") || *get(mill, "owned") == Value::Bool(false);
        let bucket = if is_cat { &mut cat_best } else { &mut owned_best };
        let position = bucket.iter().position(|entry| entry.0 == diameter);
        if position.map_or(true, |index| reach > bucket[index].1 + 1e-6) {
            let review_tool = _tool(mill);
            let mut entry = Dict::new();
            entry.insert("diameter_mm".into(), num_f(diameter));
            entry.insert("reach_mm".into(), num_f(py_round(reach, 3)));
            entry.insert("label".into(), get(mill, "name").clone());
            entry.insert("source".into(), get(mill, "source").clone());
            if let Some(review_tool) = review_tool {
                entry.insert("tool".into(), review_tool);
            }
            match position {
                // A dict assignment keeps the place of the key.
                Some(index) => bucket[index] = (diameter, reach, entry),
                None => bucket.push((diameter, reach, entry)),
            }
        }
    }
    let mut diameters: Vec<f64> = Vec::new();
    for (diameter, _, _) in owned_best.iter().chain(cat_best.iter()) {
        if !diameters.contains(diameter) {
            diameters.push(*diameter);
        }
    }
    diameters.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    let mut ordered: Vec<Value> = Vec::new();
    for diameter in diameters {
        let owned = owned_best.iter().find(|entry| entry.0 == diameter);
        let cat = cat_best.iter().find(|entry| entry.0 == diameter);
        if let Some(owned) = owned {
            ordered.push(Value::Object(owned.2.clone()));
        }
        if let Some(cat) = cat {
            if owned.map_or(true, |owned| cat.1 > owned.1 + 1e-6) {
                ordered.push(Value::Object(cat.2.clone()));
            }
        }
    }
    ordered
}

// py: backend/app/services/machining_math_review.py::_level_rough_missed_rest_tools @ 743311a8d37d
/// Rest-pass end mills needed by `MathematicalProgram.rough_levels` for unentered or partially-missed
/// non-corner bands (e.g. PT-006693 Ø32 mm vs 28 mm open U-slots, #2243) that `step_document._split_rest`
/// may classify inside `CORNER_ZONE`. Keeps Milling card, `plan_tools`, and `plan_match` synchronized.
/// `stock` and `finished_envelope`: None is `Value::Null`. A band is its index in `bands` (Python: `id(prism)` and
/// `is`).
pub fn _level_rough_missed_rest_tools(
    row: &Value,
    part: &Value,
    stock: &Value,
    finished_envelope: &Value,
    end_mills: &[Value],
) -> ScResult<Vec<Value>> {
    use crate::milling_end_mill_rule::fits;
    use crate::milling_math_program::{level_non_corner_missed, offset, polygons, CHORD_MM, LEVEL_CLEARANCE_MM};
    use crate::milling_setup_frame::face_axes;
    use crate::milling_step_document::geo::{rc, unary_union, Shape};
    use crate::milling_step_document::{_free_space, band_wall, level_faces, level_rough_bands, Frame, PartFaces, Prism};

    let params = get(row, "params");
    let rest_entries = as_list(get(params, "rest_tools"));
    let primary = items_if_list(get(row, "native_operations"))
        .iter()
        .find(|item| is_dict(item) && is_dict(get(item, "tool")))
        .map(|item| get(item, "tool"))
        .unwrap_or(&NONE);
    let primary_d = _number(get(primary, "diameter_mm"));
    let primary_d = match primary_d {
        Some(primary_d) if !rest_entries.is_empty() && primary_d != 0.0 && primary_d > 0.0 && truthy(stock) => primary_d,
        _ => return Ok(Vec::new()),
    };
    // try: ... except Exception: return [] (best-effort sync; review stands without it).
    let setup = (|| -> ScResult<(i64, Frame, PartFaces, Vec<Prism>)> {
        let selector = _str_or(get(params, "face_selector"), ">Z");
        let (_, _, axis, sign) = face_axes(&selector)?;
        let (frame, faces) = level_faces(part, stock, finished_envelope)?;
        let mut bands: Vec<Prism> =
            level_rough_bands(params, &faces, &frame, &axis, sign)?.into_iter().map(|(prism, _)| prism).collect();
        let key = |prism: &Prism| if sign > 0 { -prism.high } else { prism.low };
        bands.sort_by(|a, b| key(a).partial_cmp(&key(b)).unwrap_or(std::cmp::Ordering::Equal));
        Ok((sign, frame, faces, bands))
    })();
    let (sign, frame, faces, bands) = match setup {
        Ok(setup) => setup,
        Err(_) => return Ok(Vec::new()),
    };
    if bands.is_empty() {
        return Ok(Vec::new());
    }

    let centre_part = |band: usize, radius: f64| -> ScResult<Shape> {
        let prism = &bands[band];
        let free = _free_space(prism, radius, sign, &faces, &frame, None, &[])?;
        let allowed = offset(&rc(prism.shape.union(&free)?), -radius - CHORD_MM)?;
        Ok(rc(allowed.intersection(&*offset(&prism.shape, radius)?)?))
    };
    let missed_of = |shape: &Shape, centre: &Shape, radius: f64| level_non_corner_missed(Some(shape), Some(centre), radius);

    // Parallelize independent per-band offset + non-corner-missed checks across CPU cores on native targets.
    let eval_band_parallel = |band_indices: &[usize], radius: f64, with_missed: bool| -> ScResult<Vec<(usize, Shape, Option<Shape>)>> {
        let mut inputs = Vec::with_capacity(band_indices.len());
        for &band in band_indices {
            let prism = &bands[band];
            let free = _free_space(prism, radius, sign, &faces, &frame, None, &[])?;
            inputs.push((band, (*prism.shape).clone(), (*free).clone()));
        }
        let compute = |(band, shape_g, free_g): (usize, crate::shared::shapely::Geometry, crate::shared::shapely::Geometry)| -> ScResult<(usize, crate::shared::shapely::Geometry, Option<crate::shared::shapely::Geometry>)> {
            let room = rc(shape_g.union(&free_g)?);
            let allowed = offset(&room, -radius - CHORD_MM)?;
            let shape_rc = rc(shape_g);
            let grown = offset(&shape_rc, radius)?;
            let centre_rc = rc(allowed.intersection(&grown)?);
            if centre_rc.is_empty()? || !with_missed {
                return Ok((band, (*centre_rc).clone(), None));
            }
            let missed_rc = level_non_corner_missed(Some(&shape_rc), Some(&centre_rc), radius)?;
            Ok((band, (*centre_rc).clone(), Some((*missed_rc).clone())))
        };
        #[cfg(not(target_arch = "wasm32"))]
        let raw: Vec<_> = {
            use rayon::prelude::*;
            if inputs.len() >= 2 {
                inputs.into_par_iter().map(compute).collect::<ScResult<Vec<_>>>()?
            } else {
                inputs.into_iter().map(compute).collect::<ScResult<Vec<_>>>()?
            }
        };
        #[cfg(target_arch = "wasm32")]
        let raw: Vec<_> = inputs.into_iter().map(compute).collect::<ScResult<Vec<_>>>()?;
        Ok(raw
            .into_iter()
            .map(|(band, c, m)| (band, rc(c), m.map(rc)))
            .collect())
    };

    let depth = or_num(_number(get(params, "depth")), Some(1.0)).unwrap();
    let mut left: Vec<usize> = Vec::new();
    let mut partial: Vec<(usize, Shape)> = Vec::new();
    let all_bands: Vec<usize> = (0..bands.len()).collect();
    for (band, centre, missed_opt) in eval_band_parallel(&all_bands, primary_d / 2.0, true)? {
        if centre.is_empty()? {
            left.push(band);
            continue;
        }
        if let Some(missed) = missed_opt {
            if !missed.is_empty()? {
                partial.push((band, missed));
            }
        }
    }
    if left.is_empty() && partial.is_empty() {
        return Ok(Vec::new());
    }

    let mut chosen: Vec<Value> = Vec::new();
    let mut seen_diameters: Vec<f64> = Vec::new();
    for rest in rest_entries {
        if left.is_empty() && partial.is_empty() {
            break;
        }
        let diameter = match _number(get(rest, "diameter_mm")) {
            Some(diameter) if diameter != 0.0 => diameter,
            _ => continue,
        };
        if diameter <= 0.0 || diameter >= primary_d - 1e-6 || seen_diameters.contains(&py_round(diameter, 3)) {
            continue;
        }
        let mut entered_full: Vec<(usize, Shape)> = Vec::new();
        for (band, centre, _) in eval_band_parallel(&left, diameter / 2.0, false)? {
            if !centre.is_empty()? {
                entered_full.push((band, centre));
            }
        }
        let partial_bands: Vec<usize> = partial.iter().map(|(b, _)| *b).collect();
        let partial_centres = eval_band_parallel(&partial_bands, diameter / 2.0, false)?;
        let mut entered_partial: Vec<(usize, Shape)> = Vec::new();
        for ((band, missed), (_, full_centre, _)) in partial.iter().zip(partial_centres.into_iter()) {
            if full_centre.is_empty()? {
                continue;
            }
            let mut selected: Vec<(Shape, Shape, Shape)> = Vec::new();
            let mut kept: Vec<Shape> = Vec::new();
            for piece in polygons(missed)? {
                let near = offset(&piece, diameter / 2.0 + LEVEL_CLEARANCE_MM)?;
                let piece_centre = unary_union(&polygons(&rc(full_centre.intersection(&near)?))?)?;
                if piece_centre.is_empty()? {
                    kept.push(piece);
                    continue;
                }
                let rem = missed_of(&piece, &piece_centre, diameter / 2.0)?;
                if rem.is_empty()? || rem.area()? <= piece.area()? * 0.75 {
                    selected.push((piece, piece_centre, rem));
                } else {
                    kept.push(piece);
                }
            }
            if !selected.is_empty() {
                let mut pieces = kept.clone();
                for item in &selected {
                    if !item.2.is_empty()? {
                        pieces.push(item.2.clone());
                    }
                }
                let rem_all = unary_union(&pieces)?;
                entered_partial.push((*band, rem_all));
            }
        }
        if entered_full.is_empty() && entered_partial.is_empty() {
            continue;
        }
        let touched: Vec<usize> =
            entered_full.iter().map(|item| item.0).chain(entered_partial.iter().map(|item| item.0)).collect();
        let mut walls: IndexMap<usize, f64> = IndexMap::new();
        for band in touched {
            walls.insert(band, band_wall(&bands[band], &faces, sign)?);
        }
        // Match an actual fitting end mill at this diameter (same rule as MathematicalProgram.tool): the deepest wall
        // first, else the bands of the lower walls that one cuts (the program's rule, ``rough_levels``).
        let mut wall_values: Vec<f64> = Vec::new();
        for value in walls.values() {
            if !wall_values.contains(value) {
                wall_values.push(*value);
            }
        }
        wall_values.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
        let mut fitting: Vec<&Value> = Vec::new();
        let mut band_wall_value = f64::NAN;
        for band in wall_values {
            band_wall_value = band;
            fitting = end_mills
                .iter()
                .filter(|mill| {
                    (or_num(_number(get(mill, "diameter_mm")), Some(0.0)).unwrap() - diameter).abs() <= 0.01
                        && fits(mill, band, Some(depth), None)
                })
                .collect();
            if !fitting.is_empty() {
                break;
            }
        }
        if fitting.is_empty() {
            continue;
        }
        let band = band_wall_value;
        entered_full.retain(|item| walls[&item.0] <= band + 1e-6);
        entered_partial.retain(|item| walls[&item.0] <= band + 1e-6);
        // Prefer owned over catalogue, matching rest_tools ordering.
        let sort_key = |mill: &&Value| {
            (
                get_str(mill, "source") == Some("catalogue") || *get(mill, "owned") == Value::Bool(false),
                -or_num(_number(get(mill, "reach_mm")), Some(0.0)).unwrap(),
            )
        };
        fitting.sort_by(|a, b| {
            let (ka, kb) = (sort_key(a), sort_key(b));
            ka.0.cmp(&kb.0).then(ka.1.partial_cmp(&kb.1).unwrap_or(std::cmp::Ordering::Equal))
        });
        let review_tool = _tool(fitting[0]).or_else(|| {
            let tool = get(rest, "tool");
            if is_dict(tool) {
                Some(tool.clone())
            } else {
                None
            }
        });
        if let Some(review_tool) = review_tool {
            if is_dict(&review_tool) && truthy(get(&review_tool, "catalog_id")) {
                chosen.push(review_tool);
            }
        }
        seen_diameters.push(py_round(diameter, 3));
        let mut next_partial: Vec<(usize, Shape)> = Vec::new();
        for (band, centre) in &entered_full {
            let rem = missed_of(&bands[*band].shape, centre, diameter / 2.0)?;
            if !rem.is_empty()? {
                next_partial.push((*band, rem));
            }
        }
        let touched_partial: IndexMap<usize, Shape> = entered_partial.into_iter().collect();
        for (band, missed) in partial {
            if let Some(rem_all) = touched_partial.get(&band) {
                if !rem_all.is_empty()? {
                    next_partial.push((band, rem_all.clone()));
                }
            } else {
                next_partial.push((band, missed));
            }
        }
        left.retain(|band| entered_full.iter().all(|item| item.0 != *band));
        partial = next_partial;
    }
    Ok(chosen)
}

// py: backend/app/services/machining_math_review.py::_cutter_tool @ 075db81dec09
/// The review tool of a cutter record of the time formula.
pub fn _cutter_tool(record: &Value) -> ScResult<Value> {
    let mut tool = Dict::new();
    tool.insert("catalog_id".into(), get(record, "assembly_id").clone());
    tool.insert("tool_type".into(), get(record, "tool_type").clone());
    tool.insert("category".into(), get(record, "tool_type").clone());
    if truthy(get(record, "cutter_id")) {
        tool.insert("cutter_id".into(), _item(record, "cutter_id")?.clone());
    }
    tool.insert("diameter_mm".into(), _number(get(record, "diameter_mm")).map(num_f).unwrap_or(Value::Null));
    tool.insert("label".into(), get(record, "name").clone());
    tool.insert("name".into(), get(record, "name").clone());
    tool.insert("reach_mm".into(), _number(get(record, "reach_mm")).map(num_f).unwrap_or(Value::Null));
    tool.insert("source".into(), Value::from(tool_source(record)));
    if truthy(get(record, "catalogue_id")) {
        tool.insert("catalogue_id".into(), _item(record, "catalogue_id")?.clone());
    }
    Ok(Value::Object(tool))
}

// py: backend/app/services/machining_math_review.py::_stock_depth @ e9bbabbc7c57
pub fn _stock_depth(stock: &Value, selector: &str) -> f64 {
    let last: String = selector.chars().last().map(|c| c.to_string()).unwrap_or_default();
    let axis = sc_py::py_lower(&last);
    let key = match axis.as_str() {
        "z" => "height",
        "x" => "length",
        "y" => "width",
        _ => "height",
    };
    or_num(_number(get(stock, key)), Some(0.0)).unwrap()
}

/// The reach function of `pocket_reach`.
pub type PocketReach<'a> = Box<dyn Fn(&Value) -> ScResult<f64> + 'a>;

// py: backend/app/services/machining_math_review.py::pocket_reach @ cee3d9a01cfd
/// The reach that each cutter needs for a pocket with a known floor (#878, as SubCAD `PocketLocalReach`): from the
/// highest part face near the pocket (its outline and the holder band of the cutter, including external cylinders on
/// turned shafts, #2231) down to the floor. None: the pocket depth decides (no floor, or no part faces).
/// Python default: `faces=None`.
pub fn pocket_reach<'a>(
    params: &'a Value,
    planes: Option<&'a [&'a Value]>,
    dims: Option<&'a Value>,
    faces: Option<&'a [Value]>,
) -> Option<PocketReach<'a>> {
    let floor = _number(get(params, "reach_floor_depth"));
    let center = get(params, "reach_center");
    let radius = _number(get(params, "reach_radius"));
    let no_planes = planes.map_or(true, |planes| planes.is_empty());
    let no_faces = faces.map_or(true, |faces| faces.is_empty());
    let (floor, radius, dims) = match (floor, radius, dims) {
        (Some(floor), Some(radius), Some(dims)) if is_dict(center) && !(no_planes && no_faces) && truthy(dims) => {
            (floor, radius, dims)
        }
        _ => return None,
    };
    use crate::milling_hole_methods::assumed_holder_diameter;
    use crate::milling_setup_plan::local_top_depth;
    let face = _str_or(get(params, "face_selector"), ">Z");

    let pocket_depth = or_num(or_num(_number(get(params, "max_depth")), _number(get(params, "depth"))), Some(0.0)).unwrap();
    let recessed_mouth = py_max2(floor - pocket_depth, 0.0);
    let reach = move |cutter: &Value| -> ScResult<f64> {
        let diameter = or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap();
        let holder_diameter = match _number(get(cutter, "holder_diameter_mm")) {
            Some(value) if value != 0.0 => value,
            _ => assumed_holder_diameter(diameter),
        };
        // When a pocket entrance sits deeply recessed behind protruding flanges/walls (> 30 mm from the
        // setup face), the collet-chuck body (≥ Ø50 mm) / BT40 spindle nose (≥ Ø90 mm past 60 mm) must
        // clear surrounding obstacles along the approach path (e.g. PT-008767 >X vs <X).
        let min_body_radius = if recessed_mouth > 60.0 {
            45.0
        } else if recessed_mouth > 30.0 {
            25.0
        } else {
            0.0
        };
        let holder = py_max2(py_max2(holder_diameter, diameter) / 2.0, min_body_radius);
        let top = local_top_depth(
            planes.unwrap_or(&[]),
            &face,
            dims,
            center,
            radius + py_max2(holder - diameter / 2.0, 0.0) + 2.0,
            faces,
        )?;
        Ok(py_max2(floor - or_num(top, Some(0.0)).unwrap(), 0.0))
    };
    Some(Box::new(reach))
}

// py: backend/app/services/machining_math_review.py::step_check @ fd433f50b168
/// (status, the reason in the customer's words, the tools of the step) of one plan step, by formula. `planes`,
/// `dims`: the part faces and box, for the local reach of a pocket (`pocket_reach`). `operation` is the step dict
/// (`MachiningPlanOperation.to_dict`); the reason is `Value::Null` for None. Python defaults: `planes=None`,
/// `dims=None`, `faces=None`.
pub fn step_check(
    operation: &Value,
    end_mills: &[Value],
    stock: &Value,
    planes: Option<&[&Value]>,
    dims: Option<&Value>,
    faces: Option<&[Value]>,
) -> ScResult<(&'static str, Value, Vec<Value>)> {
    let empty = Value::Object(Dict::new());
    let params = or(get(operation, "params"), &empty);
    let kind = get_str(operation, "operation_type").unwrap_or("");
    if get_str(operation, "status") != Some("ready") {
        let reason = _or_value(
            get(operation, "coverage_note"),
            _or_value(get(operation, "description"), json!("This step is not planned.")),
        );
        return Ok(("unavailable", reason, vec![]));
    }
    if kind == "threading" && truthy(or(get(params, "tool"), get(params, "tool_reason"))) {
        // The machine tap of the step (``milling_catalogue.tap_cutter``, d2o#2056), as a countersink names its mill. A
        // plan made without the cutters has neither: the step stays ready with no tool, as before.
        let tool = match _tool(get(params, "tool")) {
            Some(tool) => tool,
            None => {
                let reason =
                    _or_value(get(params, "tool_reason"), json!("No machine tap for these threads that we have or can buy."));
                return Ok(("unavailable", reason, vec![]));
            }
        };
        let assumed = _or_value(get(or(get(params, "tool"), &empty), "assumed"), json!([]));
        let mut tool = _dict_of(&tool);
        if truthy(&assumed) {
            tool.insert("assumed".into(), assumed);
        }
        return Ok(("ready", Value::Null, vec![Value::Object(tool)]));
    }
    if kind.starts_with("turn_") || kind == "threading" || kind == "final_step_geometry" {
        return Ok(("ready", Value::Null, vec![]));
    }
    if HOLE_TYPES.contains(&kind) {
        let single = [params.clone()];
        let items: &[Value] =
            if ["drill", "side_drill", "bore"].contains(&kind) { as_list(get(params, "holes")) } else { &single };
        let mut tools: Vec<Option<Value>> = Vec::new();
        for item in items {
            if !is_dict(item) {
                continue;
            }
            let tool = or(get(item, "tool"), get(params, "tool"));
            if or(get(item, "method"), get(params, "method")).as_str() == Some("missing_tool") || !is_dict(tool) {
                let diameter = _number(get(item, "diameter"));
                let fallback = if num_truthy(diameter) {
                    format!("No drill or end mill for the Ø{} mm hole that we have or can buy.", fmt_g(diameter.unwrap()))
                } else {
                    "No tool for this hole that we have or can buy.".to_string()
                };
                return Ok(("unavailable", _or_value(get(item, "reason"), Value::from(fallback)), vec![]));
            }
            tools.push(_tool(tool));
            // The end mill that flattens the floor after the drill (d2o#1706).
            tools.push(_tool(get(item, "floor_tool")));
        }
        return Ok(("ready", Value::Null, tools.into_iter().flatten().filter(truthy).collect()));
    }
    // A step whose one tool the plan chose: (ready with the tool, else unavailable with the reason).
    let planned = |reason: Value| -> (&'static str, Value, Vec<Value>) {
        match _tool(get(params, "tool")) {
            Some(tool) => ("ready", Value::Null, vec![tool]),
            None => ("unavailable", reason, vec![]),
        }
    };
    if kind == "axial_cone" {
        // The cone that the lathe hands to milling (d2o#1417) keeps the end mill that passes its small end.
        return Ok(planned(json!("No end mill for this cone that we have or can buy.")));
    }
    if kind == "countersink" {
        return Ok(planned(json!("No chamfer mill for these countersinks that we have or can buy.")));
    }
    if kind == "edge_break" {
        use crate::milling_edge_breaks::missing_reason;
        if let Some(tool) = _tool(get(params, "tool")) {
            return Ok(("ready", Value::Null, vec![tool]));
        }
        let group = json!({"kind": get(params, "kind"), "size_mm": _or_value(get(params, "size_mm"), json!(0))});
        return Ok(("unavailable", Value::from(missing_reason(&group)?), vec![]));
    }
    if kind == "turned_profile" && truthy(get(params, "gap_step")) {
        // A boss from its end (milling_face_gaps, d2o#1934): the plan chose the end mill by its flute and reach.
        return Ok(planned(json!("No end mill for this boss that we have or can buy.")));
    }
    if kind == "surface_finish" {
        // The plan checked each face of the step by its samples (milling_surface_finish, d2o#1440).
        return Ok(planned(json!("No ball end mill for these faces that we have or can buy.")));
    }
    if END_MILL_TYPES.contains(&kind) {
        if end_mills.is_empty() {
            return Ok(("unavailable", json!("No end mill that we have or can buy."), vec![]));
        }
        let selector = _str_or(get(params, "face_selector"), ">Z");
        // An outside profile cuts the full stock height, unless the planner split it into two halves (one from each Z
        // face, machining_plan "Two-sided outside profile", #1398): then each half reaches its own depth.
        let depth = if kind == "finish_envelope" && !truthy(get(params, "two_sided")) {
            _stock_depth(stock, &selector)
        } else {
            or_num(or_num(_number(get(params, "max_depth")), _number(get(params, "depth"))), Some(0.0)).unwrap()
        };
        // One rule with the price, the plan and SubCAD (milling_end_mill_rule): the flutes cut the whole wall of a pocket,
        // a slot or the outside profile, the reach covers the depth, a pocket takes 80 % of its narrow side.
        use crate::milling_end_mill_rule::{fits, pocket_fits, reach_reason, reason};
        let wall = if kind == "face_mill" || kind == "level_rough" { 0.0 } else { depth };
        // The cutter that the plan chose for the corners (``max_tool_diameter``: the first cutter of the rest ladder, or
        // a rest pass, #748, #1493); a pocket or a slot takes no end mill wider than its rule allows.
        let limit = _number(get(params, "max_tool_diameter"));
        let sizes: Vec<f64> = [_number(get(params, "length")), _number(get(params, "width"))]
            .into_iter()
            .flatten()
            .filter(|value| *value != 0.0 && *value > 0.0)
            .collect();
        let narrow = if POCKET_STEP_TYPES.contains(&kind) && !sizes.is_empty() {
            Some(sizes.iter().skip(1).fold(sizes[0], |best, value| py_min2(best, *value)))
        } else {
            None
        };
        let local = if narrow.is_some() { pocket_reach(params, planes, dims, faces) } else { None };
        let slot = kind == "slot_mill";
        let mut fitting: Vec<&Value> = Vec::new();
        for mill in end_mills {
            let fit = if narrow.is_some() {
                let local_depth = match &local {
                    Some(local) => Some(local(mill)?),
                    None => None,
                };
                pocket_fits(mill, narrow, wall, limit, slot, local_depth)
            } else {
                fits(mill, wall, Some(depth), limit)
            };
            if fit {
                fitting.push(mill);
            }
        }
        if fitting.is_empty() {
            if let Some(local) = &local {
                // End mills fit the width and the wall, but none reaches past the material next to the feature: the reason
                // names the reach, not the width (ST-09 PT-003099: a 66 mm bar 2.4 mm from the pocket, 2026-11-05).
                let wide: Vec<&Value> =
                    end_mills.iter().filter(|mill| pocket_fits(mill, narrow, wall, limit, slot, None)).collect();
                let mut needed: Vec<f64> = Vec::new();
                for mill in &wide {
                    if let Some(value) = _number(&num_f(local(mill)?)) {
                        if value != 0.0 {
                            needed.push(value);
                        }
                    }
                }
                if !wide.is_empty() && !needed.is_empty() {
                    let sizes: Vec<f64> =
                        wide.iter().map(|mill| or_num(_number(get(mill, "diameter_mm")), Some(0.0)).unwrap()).collect();
                    let largest = sizes.iter().skip(1).fold(sizes[0], |best, value| py_max2(best, *value));
                    let smallest = needed.iter().skip(1).fold(needed[0], |best, value| py_min2(best, *value));
                    return Ok(("unavailable", Value::from(reach_reason(py_round(largest, 3), py_round(smallest, 1))), vec![]));
                }
            }
        }
        if fitting.is_empty() {
            let wall_or_depth = if wall != 0.0 { wall } else { depth };
            return Ok(("unavailable", Value::from(reason(wall_or_depth, narrow, limit, slot)), vec![]));
        }
        // max(fitting, key=diameter): the first of the largest.
        let mut mill = fitting[0];
        let mut best = or_num(_number(get(mill, "diameter_mm")), Some(0.0)).unwrap();
        for item in &fitting[1..] {
            let size = or_num(_number(get(item, "diameter_mm")), Some(0.0)).unwrap();
            if size > best {
                best = size;
                mill = *item;
            }
        }
        return Ok(("ready", Value::Null, _tool(mill).into_iter().filter(truthy).collect()));
    }
    Ok(("ready", Value::Null, vec![]))
}

/// The inputs of `build_math_review` (Python: a dict with the keys `milling_cutters` and `lathe_handoffs`).
#[derive(Default, Clone, Copy)]
pub struct MathReviewInputs<'a> {
    pub milling_cutters: Option<&'a OwnedCutters>,
    pub lathe_handoffs: Option<&'a [Value]>,
}

/// `MachiningGeometryPlan.signature()` of the plan dict: `json.dumps(to_dict, sort_keys=True, default=str)`.
fn _plan_signature(plan: &Value) -> String {
    let encoded = sc_py::py_json_dumps(plan, true, None, true);
    sc_py::py_sha256_hex(encoded.as_bytes())[..16].to_string()
}

/// The catalog ids of the step tools of a row (the `existing` set of `build_math_review`).
fn _existing_tool_ids(row: &Value) -> IndexSet<String> {
    let mut existing = IndexSet::new();
    for item in items_if_list(get(row, "native_operations")) {
        let tool = get(item, "tool");
        if is_dict(item) && is_dict(tool) && truthy(get(tool, "catalog_id")) {
            existing.insert(py_str(get(tool, "catalog_id")));
        }
    }
    existing
}

/// `row.setdefault("native_operations", []).append(item)`.
fn _append_native(row: &mut Value, item: Value) -> ScResult<()> {
    let map = match row.as_object_mut() {
        Some(map) => map,
        None => return Err(ScError::AttributeError(format!("'{}' object has no attribute 'setdefault'", py_repr(row)))),
    };
    match map.entry("native_operations").or_insert_with(|| Value::Array(vec![])) {
        Value::Array(list) => {
            list.push(item);
            Ok(())
        }
        other => Err(ScError::AttributeError(format!("'{}' object has no attribute 'append'", py_repr(other)))),
    }
}

// py: backend/app/services/machining_math_review.py::build_math_review @ 6a040bf38848
/// The review of a milled or turned part by formula, in the shape of the 3D review. `body` is the body dict (`id`,
/// `geometry_data`). Python default: `progress=None`.
pub fn build_math_review(
    body: &Value,
    node_id: Option<&str>,
    inputs: &MathReviewInputs,
    progress: Option<&dyn Fn(&Value)>,
) -> ScResult<Value> {
    build_math_review_impl(body, node_id, inputs, progress, false)
}

/// Fast-quote variant of [`build_math_review`]: skips heavy `build_step_document` animation synthesis
/// and `_level_rough_missed_rest_tools` while preserving full `face_check`, `step_check`, tool
/// consolidation, lightweight 2D outer-profile/pocket staying checks (`fast_staying_steps`), and
/// rotation/part-origin metadata (`step_document_meta`) for lazy `step_document` generation.
pub fn build_math_review_fast_quote(
    body: &Value,
    node_id: Option<&str>,
    inputs: &MathReviewInputs,
    progress: Option<&dyn Fn(&Value)>,
) -> ScResult<Value> {
    build_math_review_impl(body, node_id, inputs, progress, true)
}

fn build_math_review_impl(
    body: &Value,
    node_id: Option<&str>,
    inputs: &MathReviewInputs,
    progress: Option<&dyn Fn(&Value)>,
    fast_quote: bool,
) -> ScResult<Value> {
    use crate::face_check::{apply_face_check, face_check, stock_volume};
    use crate::machining_route_plan::build_machining_route_plan;
    use crate::machining_source_analysis::machining_geometry_for_node;
    use crate::hooks::digest as _digest;

    let empty = Value::Object(Dict::new());
    let cutters = inputs.milling_cutters;
    if let Some(progress) = progress {
        progress(&json!({"stage": "planning", "message": "D2O is planning the steps of this part."}));
    }
    let plan = build_machining_route_plan(body, node_id, cutters, inputs.lathe_handoffs)?;
    let mut base = Dict::new();
    base.insert("body_id".into(), Value::from(py_str(get(body, "id"))));
    base.insert("node_id".into(), node_id.map(Value::from).unwrap_or(Value::Null));
    base.insert("material_model".into(), json!(MATERIAL_MODEL));
    base.insert("units".into(), json!("mm"));
    base.insert("engine".into(), json!({"name": "d2o-math-review", "plan_version": MACHINING_PLAN_VERSION}));
    if get_str(&plan, "status") != Some("ready") {
        let mut result = base;
        result.insert("status".into(), json!("unavailable"));
        result.insert("message".into(), get(&plan, "message").clone());
        result.insert("operations".into(), json!([]));
        result.insert("limitations".into(), Value::Array(as_list(get(&plan, "limitations")).to_vec()));
        result.insert("geometry_plan".into(), plan.clone());
        return Ok(Value::Object(result));
    }
    let geometry = or(get(body, "geometry_data"), &empty);
    let part = machining_geometry_for_node(geometry, node_id, Some(true))?;
    let part = if truthy(&part) { part } else { json!({}) };
    let stock = get(&plan, "stock");
    // The OwnedCutters of the material with its cost context (Python passes `cutters` itself).
    let report = face_check(&part, &plan, cutters, stock_volume(stock))?;
    let report_rows = as_list(_item(&report, "rows")?);
    let mut not_made: IndexMap<String, Value> = IndexMap::new();
    for row in report_rows {
        if *_item(row, "status")? != json!("made") && truthy(get(row, "operation_id")) {
            not_made
                .entry(py_str(get(row, "operation_id")))
                .or_insert_with(|| _or_value(get(row, "reason"), json!("We cannot make these faces.")));
        }
    }
    use crate::milling_hole_methods::material_key;
    use crate::hooks::selected_configuration;
    let cfg = selected_configuration(body, node_id);
    let key = material_key(get(&cfg, "material_family"), get(&cfg, "material_grade"));
    let material_cutters: Vec<Value> = crate::machining_plan::cutters_for_material_aliased(cutters, key.as_deref())
        .map(|cutters| cutters.items)
        .unwrap_or_default();
    let end_mills: Vec<Value> = material_cutters
        .iter()
        .filter(|cutter| {
            get_str(cutter, "category") == Some("end_mill") && or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap() > 0.0
        })
        .cloned()
        .collect();
    let profile_mills: Vec<Value> = material_cutters
        .iter()
        .filter(|cutter| {
            str_in(get(cutter, "category"), &["end_mill", "indexable_end_mill"])
                && or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap() > 0.0
        })
        .cloned()
        .collect();
    let mut operations: Vec<Value> = Vec::new();
    let mut timed = Dict::new();
    let chosen = roughing_cutters(body, node_id, &plan, &part, cutters, report_rows, Some(&mut timed))?;
    use crate::machining_plan::_bbox_dims;
    use crate::milling_setup_plan::_planes;
    let bounding_box = get(&part, "bounding_box");
    let has_box = is_dict(bounding_box) && truthy(bounding_box);
    let part_faces = as_list(get(&part, "faces"));
    let (planes, dims): (Option<Vec<&Value>>, Option<Value>) =
        if has_box { (Some(_planes(part_faces)), _bbox_dims(bounding_box)) } else { (None, None) };
    let step_stock = or(stock, &empty);
    for operation in as_list(get(&plan, "operations")) {
        let (status, reason, tools) = step_check(
            operation,
            &end_mills,
            step_stock,
            planes.as_deref(),
            dims.as_ref(),
            if has_box { Some(part_faces) } else { None },
        )?;
        let (mut status, mut reason, mut tools) = (status, reason, tools);
        let operation_id = py_str(get(operation, "id"));
        let operation_type = get_str(operation, "operation_type").unwrap_or("");
        // The cutter of the price, also of a pocket or a slot (#1493): the card, the time and the step player agree.
        let record = if (ROUGHING_STEP_TYPES.contains(&operation_type) || POCKET_STEP_TYPES.contains(&operation_type))
            && status == "ready"
        {
            chosen.get(&operation_id)
        } else {
            None
        };
        let priced_record = record.filter(|record| truthy(record) && num_truthy(_number(get(record, "diameter_mm"))));
        if let Some(record) = priced_record {
            // The cutter of the price, named as a hole step names its cutter (#1404).
            tools = vec![_cutter_tool(record)?];
        }
        if status == "ready" {
            if let Some(not_made_reason) = not_made.get(&operation_id) {
                status = "unavailable";
                reason = not_made_reason.clone();
            }
        }
        let mut row = _dict_of(operation);
        row.insert("status".into(), json!(status));
        row.insert("validation_status".into(), json!("not_run"));
        row.insert("preview_mode".into(), json!("formula"));
        row.insert(
            "native_operations".into(),
            Value::Array(tools.iter().map(|tool| json!({"tool": tool})).collect()),
        );
        if let Some(record) = priced_record {
            // A rest step names its cutter already ("Clean the corners with the 6 mm end mill"): the price cutter
            // replaces that name, not a second one after it (TP-0127, #1511).
            let label = py_str(or(row.get("label").unwrap_or(&NONE), get(operation, "label")));
            let named = label.split(" with the ").next().unwrap_or("").to_string();
            let kind = if truthy(get(record, "tool_type")) { get_str(record, "tool_type").unwrap_or("") } else { "" };
            row.insert(
                "label".into(),
                Value::from(format!(
                    "{} with the Ø{} mm {}",
                    named,
                    fmt_g(_number(_item(record, "diameter_mm")?).unwrap()),
                    _cutter_word(kind)
                )),
            );
        }
        if truthy(&reason) {
            row.insert("coverage_note".into(), reason.clone());
        }
        let mut assumed: Vec<Value> = Vec::new();
        for tool in &tools {
            assumed.extend(as_list(get(tool, "assumed")).iter().cloned());
        }
        let threads = items_if_list(get(or(get(operation, "params"), &empty), "threads"));
        if threads.iter().any(|thread| is_dict(thread) && truthy(get(thread, "depth_assumed"))) {
            // A thread with no depth of its own: the assumed depth of the tap rule (d2o#2061, milling_tapping.made_thread).
            assumed.push(json!("thread_depth"));
        }
        if !assumed.is_empty() {
            // The values of the tap that D2O assumed (d2o#2056), named on the step.
            use crate::milling_tapping::assumed_words;
            row.insert("assumed_values".into(), json!(assumed_words(&assumed)));
        }
        if operation_type == "level_rough" && status == "ready" && !tools.is_empty() {
            let mut params = _dict_of(row.get("params").unwrap_or(&NONE));
            let larger_than = or_num(_number(get(&tools[0], "diameter_mm")), Some(0.0)).unwrap();
            params.insert("rest_tools".into(), Value::Array(rest_tools(&end_mills, larger_than, None)));
            row.insert("params".into(), Value::Object(params));
        }
        operations.push(Value::Object(row));
    }
    // Attach wall-limited rest end mills to the last ready outside-profile step on each face (#2231) so narrower
    // perimeter notches/recesses are cleared with smaller reaching end mills in both the step document and program.
    let mut last_envelope: IndexMap<String, usize> = IndexMap::new();
    for (index, row) in operations.iter().enumerate() {
        if get_str(row, "operation_type") == Some("finish_envelope") && get_str(row, "status") == Some("ready") {
            let selector = _str_or(get(get(row, "params"), "face_selector"), ">Z");
            last_envelope.insert(selector, index);
        }
    }
    for index in last_envelope.values().copied() {
        let row = &operations[index];
        let primary = items_if_list(get(row, "native_operations"))
            .iter()
            .find(|item| is_dict(item) && is_dict(get(item, "tool")))
            .map(|item| get(item, "tool"))
            .unwrap_or(&NONE);
        let diameter = _number(get(primary, "diameter_mm"));
        if num_truthy(diameter) {
            let mut params = _dict_of(get(row, "params"));
            params.insert("rest_tools".into(), Value::Array(rest_tools(&profile_mills, diameter.unwrap(), Some(true))));
            operations[index]["params"] = Value::Object(params);
        }
    }
    consolidate_tools(&mut operations, cutters)?;
    let verification = apply_face_check(&json!({"status": "partial"}), &report)?;
    if let Some(progress) = progress {
        progress(&json!({"stage": "checking", "message": "D2O checked each face of the part.",
                         "completed_operations": operations.len(), "total_operations": operations.len()}));
    }
    let result_operations = json!({"stock": stock, "finished_envelope": get(&plan, "finished_envelope"),
                                   "coverage": get(&plan, "coverage"),
                                   "operations": operations.clone()});
    let mut added_rest = false;
    let mut fast_staying_steps: Vec<Value> = Vec::new();
    let mut volume_balance: Option<Value> = None;
    let mut step_document = if fast_quote {
        let edm_features = crate::milling_step_document::document_edm_features(geometry, node_id);
        if let Ok(checked) = crate::milling_step_document::fast_review_check(&result_operations, &part, Some(&edm_features)) {
            fast_staying_steps = checked.staying_steps;
            volume_balance = Some(checked.volume_balance);
            let rest_by_step = checked.rest_by_step;
            if !rest_by_step.is_empty() {
                let ids: Vec<(Value, usize)> = operations
                    .iter()
                    .enumerate()
                    .filter(|(_, row)| truthy(get(row, "id")))
                    .map(|(index, row)| (get(row, "id").clone(), index))
                    .collect();
                for (step_id, step_rest_tools) in &rest_by_step {
                    let index = match ids.iter().rev().find(|(id, _)| py_eq(id, step_id)) {
                        Some((_, index)) => *index,
                        None => continue,
                    };
                    let mut existing = _existing_tool_ids(&operations[index]);
                    let param_tools: Vec<Value> = items_if_list(get(get(&operations[index], "params"), "rest_tools")).to_vec();
                    for rest in step_rest_tools {
                        let mut review_tool = if is_dict(get(rest, "tool")) { Some(get(rest, "tool").clone()) } else { None };
                        if review_tool.is_none() {
                            let diameter = _number(get(rest, "diameter_mm"));
                            let found = param_tools.iter().find(|item| {
                                is_dict(item)
                                    && is_dict(get(item, "tool"))
                                    && num_truthy(diameter)
                                    && (or_num(_number(get(item, "diameter_mm")), Some(0.0)).unwrap() - diameter.unwrap()).abs() <= 0.01
                            });
                            review_tool = found.map(|item| get(item, "tool").clone());
                        }
                        if let Some(review_tool) = review_tool {
                            let identifier = py_str(get(&review_tool, "catalog_id"));
                            if is_dict(&review_tool) && truthy(get(&review_tool, "catalog_id")) && !existing.contains(&identifier) {
                                _append_native(&mut operations[index], json!({"tool": review_tool, "rest_pass": true}))?;
                                existing.insert(identifier);
                                added_rest = true;
                            }
                        }
                    }
                }
            }
        }
        Value::Null
    } else {
        let built = (|| -> ScResult<Value> {
            use crate::milling_step_document::{build_step_document, document_edm_features};
            // The regions of each step, the material left and the volume balance, for the Milling card player.
            let edm_features = document_edm_features(geometry, node_id);
            build_step_document(&result_operations, &part, Some(&edm_features))
        })();
        match built {
            Ok(document) => {
                volume_balance = Some(crate::milling_step_document::volume_balance_from_document(&document));
                document
            }
            Err(error) => {
                // The document is for display; the review stands without it (Python: logging.exception).
                eprintln!("The milling step document could not be built for body {}: {}", py_str(get(body, "id")), error);
                Value::Null
            }
        }
    };
    // Record every rest-pass end mill that the step document or level-rough non-corner check actually cuts with onto
    // the step's native_operations so plan_tools, plan_match, tool purchases, and the release/price program all use
    // the exact same cutters (#2231, #2243).
    if truthy(&step_document) {
        // rows_by_id: {row.get("id"): row for row in operations if row.get("id")} (the last row of an id wins).
        let ids: Vec<(Value, usize)> = operations
            .iter()
            .enumerate()
            .filter(|(_, row)| truthy(get(row, "id")))
            .map(|(index, row)| (get(row, "id").clone(), index))
            .collect();
        for step in as_list(get(&step_document, "steps")) {
            let step_id = get(step, "id");
            let index = match ids.iter().rev().find(|(id, _)| py_eq(id, step_id)) {
                Some((_, index)) => *index,
                None => continue,
            };
            if !truthy(&operations[index]) || !truthy(get(step, "rest_tools")) {
                continue;
            }
            let mut existing = _existing_tool_ids(&operations[index]);
            let param_tools: Vec<Value> = items_if_list(get(get(&operations[index], "params"), "rest_tools")).to_vec();
            for rest in items_if_list(_item(step, "rest_tools")?) {
                let mut review_tool = if is_dict(get(rest, "tool")) { Some(get(rest, "tool").clone()) } else { None };
                if review_tool.is_none() {
                    let diameter = _number(get(rest, "diameter_mm"));
                    let found = param_tools.iter().find(|item| {
                        is_dict(item)
                            && is_dict(get(item, "tool"))
                            && num_truthy(diameter)
                            && (or_num(_number(get(item, "diameter_mm")), Some(0.0)).unwrap() - diameter.unwrap()).abs() <= 0.01
                    });
                    review_tool = found.map(|item| get(item, "tool").clone());
                }
                if let Some(review_tool) = review_tool {
                    let identifier = py_str(get(&review_tool, "catalog_id"));
                    if is_dict(&review_tool) && truthy(get(&review_tool, "catalog_id")) && !existing.contains(&identifier) {
                        _append_native(&mut operations[index], json!({"tool": review_tool, "rest_pass": true}))?;
                        existing.insert(identifier);
                        added_rest = true;
                    }
                }
            }
        }
    }
    let finished_envelope = get(&plan, "finished_envelope");
    if !fast_quote {
        for index in 0..operations.len() {
            let row = &operations[index];
            if get_str(row, "operation_type") != Some("level_rough") || get_str(row, "status") != Some("ready") {
                continue;
            }
            let mut existing = _existing_tool_ids(row);
            let missed = _level_rough_missed_rest_tools(row, &part, stock, finished_envelope, &end_mills)?;
            for review_tool in missed {
                let identifier = py_str(_item(&review_tool, "catalog_id")?);
                if !existing.contains(&identifier) {
                    _append_native(&mut operations[index], json!({"tool": review_tool, "rest_pass": true}))?;
                    existing.insert(identifier);
                    added_rest = true;
                }
            }
        }
    }
    if added_rest {
        consolidate_tools(&mut operations, cutters)?;
    }
    let signature = _digest(&json!({"plan": _plan_signature(&plan), "operations": operations, "face_check": report_rows,
                                    "version": MACHINING_PLAN_VERSION}))?;
    let rotation = get(or(stock, &empty), "machining_frame");
    let mut step_document_meta: Option<Value> = None;
    if (truthy(&step_document) || fast_quote) && truthy(rotation) {
        // A part turned in its file (#683): the player turns the steps back onto the part, whose box centre the
        // 3D view puts at the origin.
        let node = machining_geometry_for_node(geometry, node_id, None)?;
        if !is_dict(&node) {
            return Err(ScError::AttributeError(format!("'{}' object has no attribute 'get'", py_repr(&node))));
        }
        let part_box = _or_value(get(&node, "bounding_box"), json!({}));
        let centre = (|| -> ScResult<Vec<Value>> {
            let mut centre = Vec::new();
            for key in ["x", "y", "z"] {
                let low = py_float(_item(&part_box, &format!("{key}_min"))?)?;
                let high = py_float(_item(&part_box, &format!("{key}_max"))?)?;
                centre.push(num_f(py_round((low + high) / 2.0, 3)));
            }
            Ok(centre)
        })();
        // except (KeyError, TypeError, ValueError): centre = None.
        if let Ok(centre) = centre {
            if truthy(&step_document) {
                let mut document = _dict_of(&step_document);
                document.insert("rotation".into(), rotation.clone());
                document.insert("part_origin".into(), Value::Array(centre.clone()));
                step_document = Value::Object(document);
            }
            step_document_meta = Some(json!({
                "rotation": rotation.clone(),
                "part_origin": Value::Array(centre),
            }));
        }
    }
    let mut result = base;
    result.insert("status".into(), json!("ready"));
    result.insert("message".into(), json!("Machining review by formula: each step and each face of the part."));
    result.insert("step_document".into(), step_document);
    if let Some(meta) = step_document_meta {
        result.insert("step_document_meta".into(), meta);
    }
    if !fast_staying_steps.is_empty() {
        result.insert("fast_staying_steps".into(), Value::Array(fast_staying_steps));
    }
    if let Some(balance) = volume_balance {
        result.insert("volume_balance".into(), balance);
    }
    result.insert("signature".into(), Value::from(signature));
    result.insert("stock".into(), stock.clone());
    result.insert("finished_envelope".into(), finished_envelope.clone());
    result.insert("coverage".into(), get(&plan, "coverage").clone());
    result.insert("preview_verification".into(), verification);
    result.insert("operations".into(), Value::Array(operations));
    result.insert("limitations".into(), Value::Array(as_list(get(&plan, "limitations")).to_vec()));
    result.insert("geometry_plan".into(), plan.clone());
    result.insert("layer_player".into(), Value::Null);
    // The formula time of the part: the time check of the program (staff only, ``milling_program.time_check``).
    if truthy(timed.get("total_seconds").unwrap_or(&NONE)) {
        let seconds = py_float(&timed["total_seconds"])?;
        result.insert("formula_seconds".into(), num_f(py_round(seconds, 3)));
    }
    Ok(Value::Object(result))
}
