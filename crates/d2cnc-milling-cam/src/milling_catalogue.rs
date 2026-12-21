//! 1:1 Rust port of `backend/app/services/milling_catalogue.py` (29 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! A catalogue row (`ToolCatalogueItem`) is a dict of its columns (id, family, category_key, params, specs, machines,
//! active, material_groups, price_inr as a number, pack_qty, order_code, tool_material, coating, version).
//! The async functions (`planning_milling_cutters`, `cutter_sources_key`, `kept_planning_milling_cutters`,
//! `request_milling_cutters`, `_kept_cutters_for`, `keep_cutters_warm`) stay in Python: the caller gives their result.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_hole_methods::{cutter_flute, OwnedCutters, _number, TAP_FIELDS, THREAD_MILL_FIELDS};
use crate::shared::prelude::*;
use sha2::{Digest, Sha256};
use std::sync::Mutex;

/// The engine family of a corner-rounding mill (d2o#1604, `tool_catalogue.FAMILY_CATEGORIES`).
pub const ROUNDING_FAMILY: &str = "corner_rounding_end_mill";
/// The engine family of a corner-radius (bull-nose) end mill (floor-to-wall fillets & corner blends).
pub const CORNER_RADIUS_FAMILY: &str = "corner_radius_end_mill";
/// The catalogue family of a spot drill: a countersink cutter like a chamfer mill (route C UI run).
pub const SPOT_FAMILY: &str = "spot_drill";
/// The engine family of a ball end mill (3D surfaces, d2o#1440).
pub const BALL_FAMILY: &str = "ball_end_mill";
/// The engine family of a machine tap (d2o#2056): the tap of a threading step.
pub const TAP_FAMILY: &str = "tap";
/// The engine family of a helical thread mill (ClearNC v0.19 real-crib fallback).
pub const THREAD_MILL_FAMILY: &str = "thread_mill";

/// The first item of the smallest key (Python `min(items, key=...)`: the first of equal keys).
fn first_min<T, K: PartialOrd>(items: impl IntoIterator<Item = T>, mut key: impl FnMut(&T) -> K) -> Option<T> {
    let mut best: Option<(K, T)> = None;
    for item in items {
        let k = key(&item);
        match &best {
            Some((bk, _)) if !(k < *bk) => {}
            _ => best = Some((k, item)),
        }
    }
    best.map(|(_, item)| item)
}

/// The first item of the largest key (Python `max(items, key=...)`).
fn first_max<T, K: PartialOrd>(items: impl IntoIterator<Item = T>, mut key: impl FnMut(&T) -> K) -> Option<T> {
    let mut best: Option<(K, T)> = None;
    for item in items {
        let k = key(&item);
        match &best {
            Some((bk, _)) if !(k > *bk) => {}
            _ => best = Some((k, item)),
        }
    }
    best.map(|(_, item)| item)
}

fn dict_of(value: &Value) -> Dict {
    as_dict(value).cloned().unwrap_or_default()
}

fn merged(base: &Value, over: &Value) -> Dict {
    let mut out = dict_of(base);
    if let Some(over) = as_dict(over) {
        for (key, value) in over {
            out.insert(key.clone(), value.clone());
        }
    }
    out
}

fn opt_num(value: Option<f64>) -> Value {
    value.map(num_f).unwrap_or(Value::Null)
}

fn sha_hex(text: &str) -> String {
    hex::encode(Sha256::digest(text.as_bytes()))
}

fn has_vmc(row: &Value) -> bool {
    as_list(get(row, "machines")).iter().any(|m| m.as_str() == Some("vmc"))
}

// py: backend/app/services/milling_catalogue.py::is_catalogue @ 2b5b0a3d3884
pub fn is_catalogue(tool: &Value) -> bool {
    get(tool, "source").as_str() == Some("catalogue") || get(tool, "owned") == &Value::Bool(false)
}

// py: backend/app/services/milling_catalogue.py::row_price @ 862ed7a58f57
/// The row's price as a float: `price_inr` is a Numeric column (Decimal), and the plan is stored as JSON.
pub fn row_price(row: &Value) -> ScResult<Option<f64>> {
    let price = get(row, "price_inr");
    if price.is_null() { Ok(None) } else { Ok(Some(py_float(price)?)) }
}

// py: backend/app/services/milling_catalogue.py::purchase_record @ 659f6b0c6d4a
pub fn purchase_record(row: &Value) -> ScResult<Value> {
    use crate::tool_catalogue::{catalogue_specs, row_name};
    Ok(json!({"tool_key": get(row, "id"), "catalogue_id": get(row, "id"), "description": row_name(row),
              "category": get(row, "category_key"), "specs": catalogue_specs(row),
              "price_inr": opt_num(row_price(row)?), "pack_qty": get(row, "pack_qty"), "quantity": 1,
              "catalogue_version": get(row, "version")}))
}

/// The options of the last inputs (#1368): the same catalogue, store, machines and materials give the same options.
static _OPTIONS_CACHE: Mutex<Option<IndexMap<String, Vec<Value>>>> = Mutex::new(None);
pub const _OPTIONS_CACHE_SIZE: usize = 4;

// py: backend/app/services/milling_catalogue.py::_options_fingerprint @ 76d5638012a3
/// The row values are the values of the row dict in its key order (Python: the table columns in their order).
pub fn _options_fingerprint(rows: &[Value], store: &Value, machines: &Value, materials: &Value) -> String {
    let rows_v: Vec<Value> =
        rows.iter().map(|row| Value::Array(as_dict(row).map(|d| d.values().cloned().collect()).unwrap_or_default())).collect();
    let payload = json!({"rows": rows_v, "store": store, "machines": machines, "materials": materials});
    sha_hex(&py_json_dumps(&payload, true, None, true))
}

// py: backend/app/services/milling_catalogue.py::catalogue_options @ 346e21d7aaf4
/// Qualify solid drills/end mills and their holder chains using recorded machine/store facts.
///
/// Specialty operations are tracked separately in #1173. A missing dimension or machine limit
/// cannot qualify a catalogue tool. The job tooling planner also checks shared component counts
/// at release, after the purchased items become owned. The result of the same inputs comes from a cache.
pub fn catalogue_options(rows: &[Value], store: &Value, machines: &Value, materials: &Value) -> ScResult<Vec<Value>> {
    let key = _options_fingerprint(rows, store, machines, materials);
    let cached = {
        let guard = _OPTIONS_CACHE.lock().unwrap_or_else(|e| e.into_inner());
        guard.as_ref().and_then(|cache| cache.get(&key).cloned())
    };
    let options = match cached {
        Some(options) => options,
        None => {
            let options = _catalogue_options(rows, store, machines, materials)?;
            let mut guard = _OPTIONS_CACHE.lock().unwrap_or_else(|e| e.into_inner());
            let cache = guard.get_or_insert_with(IndexMap::new);
            if cache.len() >= _OPTIONS_CACHE_SIZE {
                cache.shift_remove_index(0);
            }
            cache.insert(key, options.clone());
            options
        }
    };
    // A caller can change the options it gets (the plan adds its cost context): never the cached ones.
    Ok(options)
}

// py: backend/app/services/milling_catalogue.py::catalogue_tool_group @ 244dbe679a03
/// The ISO group (P, M, K, N, S, H) whose catalogue tools cut a grade of this material family. A plastic is the
/// engine's group O, and no catalogue row has that group: its tools are those of group N.
pub fn catalogue_tool_group(family: &Value) -> Option<String> {
    use crate::setup_catalog::material_token;
    use crate::tool_wear::{iso_group, iso_groups};
    let group = iso_group(&json!({"material_family": family}), None);
    if group.is_none() && iso_groups(&material_token(family)) == Some("O") {
        return Some("N".to_string());
    }
    group
}

// py: backend/app/services/milling_catalogue.py::_catalogue_options @ 0b2ca68a24b1
pub fn _catalogue_options(rows: &[Value], store: &Value, machines: &Value, materials: &Value) -> ScResult<Vec<Value>> {
    use crate::milling_job_tooling::plan_job_tools;
    use crate::tool_catalogue::catalogue_specs;

    let active: Vec<&Value> = rows.iter().filter(|row| truthy(get(row, "active"))).collect();
    let family_of = |row: &Value| get(row, "family").as_str().map(str::to_string).unwrap_or_default();
    // The ER holders and collets, once: each tool and mill searched all rows for them (#1368).
    let er_holders: Vec<&Value> = active
        .iter()
        .copied()
        .filter(|row| family_of(row) == "bt40_holder" && get(or(get(row, "params"), &NONE), "type").as_str() == Some("er_chuck"))
        .collect();
    let er_collets: Vec<&Value> = active.iter().copied().filter(|row| family_of(row) == "er_collet").collect();
    let mut result: Vec<Value> = Vec::new();
    for row in active.iter().copied() {
        let family = family_of(row);
        let known = [
            "twist_drill",
            "end_mill",
            CORNER_RADIUS_FAMILY,
            "chamfer_mill",
            SPOT_FAMILY,
            ROUNDING_FAMILY,
            BALL_FAMILY,
            TAP_FAMILY,
            THREAD_MILL_FAMILY,
        ];
        if !has_vmc(row) || !get(row, "family").as_str().map_or(false, |f| known.contains(&f)) {
            continue;
        }
        let mut specs = Value::Object(merged(or(get(row, "params"), &NONE), &catalogue_specs(row)));
        // A machine tap (d2o#2056): its thread gives the diameter, its tapping depth the cut. A left-hand tap or a
        // tap with no metric thread is not planned.
        let mut tap: Option<Value> = None;
        if family == TAP_FAMILY {
            tap = crate::milling_tapping::tap_values(Some(&specs))?;
            let t = match &tap {
                Some(t) => t,
                None => continue,
            };
            if get(t, "hand").as_str() != Some("right") || get(t, "tap_type").is_null() || get(t, "tap_type").as_str() == Some("hand") {
                continue;
            }
            let mut next = dict_of(&specs);
            next.insert("diameter_mm".into(), get(t, "diameter_mm").clone());
            next.insert("length_of_cut_mm".into(), get(t, "depth_mm").clone());
            specs = Value::Object(next);
        }
        let tap_on = tap.as_ref().map_or(false, truthy);
        let thread_mill = family == THREAD_MILL_FAMILY;
        let mut tm_vals: Option<Value> = None;
        if thread_mill {
            tm_vals = crate::milling_thread_mill::thread_mill_values(Some(&specs))?;
            if tm_vals.is_none() {
                continue;
            }
        }
        let drill = family == "twist_drill";
        // A spot drill cuts the cone of its point angle from a zero tip, as a chamfer mill does.
        let chamfer = family == "chamfer_mill" || family == SPOT_FAMILY;
        // A corner-rounding mill (d2o#1604): its radius cuts the edge round; it cuts no deeper than its radius.
        let rounding = family == ROUNDING_FAMILY;
        let radius = if rounding { _number(get(&specs, "radius_mm")) } else { None };
        // A ball end mill cuts at its centre by its form.
        let ball = family == BALL_FAMILY;
        // A corner-radius (bull-nose) end mill cuts floor-to-wall internal fillets matching its corner radius.
        let bull_nose = family == CORNER_RADIUS_FAMILY;
        let corner_radius = if bull_nose { _number(get(&specs, "corner_radius_mm")) } else { None };
        let diameter = _number(get(&specs, "diameter_mm"));
        if bull_nose {
            match (corner_radius.filter(|v| *v > 0.0), diameter.filter(|v| *v > 0.0)) {
                (Some(r), Some(d)) if 2.0 * r < d => {}
                _ => continue,
            }
        }
        let shank = _number(get(&specs, "shank_diameter_mm"));
        let overall = _number(get(&specs, "overall_length_mm"));
        let mut flute = _number(or(
            or(get(&specs, "length_of_cut_mm"), get(&specs, "flute_length_mm")),
            if thread_mill { get(&specs, "cutting_length_mm") } else { &NONE },
        ));
        let mut point = if drill { _number(get(&specs, "point_angle_deg")) } else { None };
        let mut tip: Option<f64> = None;
        if chamfer {
            // A countersink cutter (#1323): its cone cuts from the tip to the body diameter.
            point = _number(or(get(&specs, "angle_deg"), get(&specs, "point_angle_deg")));
            let t = _number(get(&specs, "tip_diameter_mm")).filter(|v| *v != 0.0).unwrap_or(0.0);
            tip = Some(t);
            if let (Some(p), Some(d)) = (point.filter(|v| *v != 0.0), diameter.filter(|v| *v != 0.0)) {
                if 0.0 < p && p < 180.0 && t < d {
                    flute = Some((d - t) / 2.0 / (p / 2.0).to_radians().tan());
                }
            }
        }
        if rounding {
            let (r, d) = match (radius.filter(|v| *v != 0.0), diameter.filter(|v| *v != 0.0)) {
                (Some(r), Some(d)) if !(2.0 * r >= d) => (r, d),
                _ => continue,
            };
            flute = Some(flute.filter(|v| *v != 0.0).unwrap_or(r));
            tip = Some(_number(get(&specs, "tip_diameter_mm")).filter(|v| *v != 0.0).unwrap_or(d - 2.0 * r));
        }
        let all_set = [diameter, shank, overall, flute].iter().all(|v| num_truthy(*v));
        if !all_set || flute.unwrap() >= overall.unwrap() || ((drill || chamfer) && !num_truthy(point)) {
            continue;
        }
        let (diameter, shank, overall, flute) = (diameter.unwrap(), shank.unwrap(), overall.unwrap(), flute.unwrap());
        if drill
            && (point.unwrap() >= 180.0
                || sc_py::py_lower(&py_str(or(get(&specs, "shank"), &json!("straight")))) != "straight")
        {
            continue;
        }
        if !drill && !chamfer && !rounding && !ball && !tap_on && !thread_mill && get(&specs, "centre_cutting") != &Value::Bool(true) {
            continue;
        }
        // A catalogue chamfer or corner-rounding mill with no recorded flutes: 2, the usual solid carbide one (assumed).
        let recorded_flutes = _number(or(get(&specs, "flutes"), get(&specs, "num_flutes")));
        let mut flutes: Option<f64> = if drill {
            Some(2.0)
        } else if thread_mill {
            recorded_flutes.filter(|v| *v != 0.0).or(Some(crate::milling_thread_mill::ASSUMED_THREAD_MILL_FLUTES as f64))
        } else {
            recorded_flutes.filter(|v| *v != 0.0).or(if chamfer || rounding { Some(2.0) } else { None })
        };
        if tap_on {
            flutes = get(tap.as_ref().unwrap(), "flutes").as_f64();
        }
        if !num_truthy(flutes) || !num_truthy(_number(get(row, "price_inr"))) || !num_truthy(_number(get(row, "pack_qty"))) {
            continue;
        }
        let flutes_i = py_int(flutes.unwrap())?;
        // Every grade of the tool's ISO groups, also a grade that D2O does not offer now.
        let groups = as_list(get(row, "material_groups"));
        let mut keys: Vec<String> = Vec::new();
        for grade in as_list(get(materials, "grades")) {
            let group = catalogue_tool_group(get(grade, "family"));
            let group_v = group.map(Value::String).unwrap_or(Value::Null);
            if !groups.iter().any(|g| py_eq(g, &group_v)) {
                continue;
            }
            let hardness = get(or(get(grade, "properties"), &NONE), "hardness_hrc");
            let ok = !truthy(get(&specs, "max_hardness_hrc"))
                || !truthy(hardness)
                || py_float(hardness)? <= py_float(get(&specs, "max_hardness_hrc"))?;
            if ok {
                keys.push(py_str(get(grade, "engine_material_key")));
            }
        }
        if keys.is_empty() {
            continue;
        }
        let mut sorted_keys = keys.clone();
        sorted_keys.sort();
        let mut options: Vec<Value> = Vec::new();
        let mut already_owned = false;
        for item in as_list(get(store, "cutters")) {
            if !py_eq(get(item, "catalogue_id"), get(row, "id")) {
                continue;
            }
            let mut all = true;
            for (key, value) in [("diameter_mm", diameter), ("shank_diameter_mm", shank), ("overall_length_mm", overall)] {
                if _number(get(item, key)).is_none() || !((py_float(get(item, key))? - value).abs() <= 0.01) {
                    all = false;
                    break;
                }
            }
            if all {
                already_owned = true;
                break;
            }
        }
        let name_v = or(get(row, "order_code"), get(row, "id")).clone();
        for profile in as_list(get(machines, "profiles")) {
            let values = or(get(profile, "values"), &NONE);
            if get(profile, "status").as_str() != Some("ready")
                || !["max_tool_length_mm", "max_tool_diameter_mm"].iter().all(|key| num_truthy(_number(get(values, key))))
            {
                continue;
            }
            if diameter > py_float(get(values, "max_tool_diameter_mm"))?
                || (get(&specs, "coolant_through") == &Value::Bool(true)
                    && get(values, "through_spindle_coolant") != &Value::Bool(true))
            {
                continue;
            }
            // New lists, the same records: the job tooling planner only reads the store.
            let factory = get(profile, "factory_id");
            let in_factory = |item: &Value| !truthy(get(item, "factory_id")) || py_eq(get(item, "factory_id"), factory);
            let mut local = dict_of(store);
            local.insert("cutters".into(), Value::Array(as_list(get(store, "cutters")).to_vec()));
            local.insert(
                "holders".into(),
                Value::Array(as_list(get(store, "holders")).iter().filter(|i| in_factory(i)).cloned().collect()),
            );
            let squeeze = |v: &Value| -> String {
                sc_py::py_upper(&crate::milling_cutting_data::text_or_empty(v)).split_whitespace().collect::<String>()
            };
            let standard = squeeze(get(values, "pull_stud_standard"));
            local.insert(
                "studs".into(),
                Value::Array(
                    as_list(get(store, "studs"))
                        .iter()
                        .filter(|i| squeeze(get(i, "standard")) == standard && in_factory(i))
                        .cloned()
                        .collect(),
                ),
            );
            local.insert(
                "couplings".into(),
                Value::Array(as_list(get(store, "couplings")).iter().filter(|i| in_factory(i)).cloned().collect()),
            );
            let category = if drill {
                "drill_bit"
            } else if chamfer {
                "chamfer_mill"
            } else if rounding {
                "corner_rounding_mill"
            } else if ball {
                "ball_end_mill"
            } else if bull_nose {
                "corner_radius_end_mill"
            } else if tap_on {
                "tap"
            } else if thread_mill {
                "thread_mill"
            } else {
                "end_mill"
            };
            let end_type = if chamfer {
                "Chamfer"
            } else if rounding {
                "Corner rounding"
            } else if ball {
                "Ball"
            } else if bull_nose {
                "Corner radius"
            } else {
                "Flat"
            };
            let mut candidate = Dict::new();
            candidate.insert("id".into(), get(row, "id").clone());
            candidate.insert("category".into(), json!(category));
            candidate.insert("end_type".into(), json!(end_type));
            if chamfer {
                candidate.insert("tip_diameter_mm".into(), opt_num(tip));
                candidate.insert("angle_deg".into(), opt_num(point));
            }
            if rounding {
                candidate.insert("tip_diameter_mm".into(), opt_num(tip));
                candidate.insert("radius_mm".into(), opt_num(radius));
            }
            candidate.insert("name".into(), name_v.clone());
            candidate.insert("quantity".into(), json!(1));
            for (key, value) in as_dict(&specs).into_iter().flatten() {
                candidate.insert(key.clone(), value.clone());
            }
            candidate.insert("length_of_cut_mm".into(), num_f(flute));
            candidate.insert("point_angle_deg".into(), opt_num(point));
            candidate.insert("flutes".into(), json!(flutes_i));
            if let Some(Value::Array(cutters)) = local.get_mut("cutters") {
                cutters.push(Value::Object(candidate));
            }
            // Try owned holding first. Otherwise a catalogue ER holder/collet can join the purchase list.
            let mut holding: Vec<Vec<&Value>> = vec![vec![]];
            let interface = get(values, "spindle_interface").clone();
            if interface.as_str() == Some("BT40") {
                for holder in &er_holders {
                    let hp = or(get(holder, "params"), &NONE);
                    let (low, high) = (_number(get(hp, "range_min_mm")), _number(get(hp, "range_max_mm")));
                    let (low, high) = match (low.filter(|v| *v != 0.0), high.filter(|v| *v != 0.0)) {
                        (Some(l), Some(h)) => (l, h),
                        _ => continue,
                    };
                    if !(low <= shank && shank <= high) {
                        continue;
                    }
                    let mut matching = Vec::new();
                    for collet in &er_collets {
                        let cp = or(get(collet, "params"), &NONE);
                        let nominal = py_float(or(get(cp, "nominal_mm"), &json!(0)))?;
                        if py_str(get(cp, "er_size")) == py_str(get(hp, "size")) && shank <= nominal && shank > nominal - 1.0 {
                            matching.push(*collet);
                        }
                    }
                    for collet in matching {
                        holding.push(vec![*holder, collet]);
                    }
                }
            }
            for additions in &holding {
                let mut trial = local.clone();
                for component in additions {
                    let cp = merged(or(get(component, "params"), &NONE), &catalogue_specs(component));
                    let mut record = Dict::new();
                    record.insert("id".into(), get(component, "id").clone());
                    record.insert("quantity".into(), json!(1));
                    record.insert("name".into(), or(get(component, "order_code"), get(component, "id")).clone());
                    for (key, value) in &cp {
                        record.insert(key.clone(), value.clone());
                    }
                    let cpv = Value::Object(cp);
                    if get(component, "family").as_str() == Some("bt40_holder") {
                        record.insert("holder_type".into(), json!("ER collet chuck"));
                        record.insert("taper".into(), json!("BT40"));
                        record.insert("name".into(), json!(format!("BT40 {} collet chuck", py_str(get(&cpv, "size")))));
                        if let Some(Value::Array(list)) = trial.get_mut("holders") {
                            list.push(Value::Object(record));
                        }
                    } else {
                        record.insert("category".into(), json!("collet"));
                        record.insert("system".into(), or(get(&cpv, "system"), get(&cpv, "er_size")).clone());
                        record.insert("size_mm".into(), or(get(&cpv, "size_mm"), get(&cpv, "nominal_mm")).clone());
                        if let Some(Value::Array(list)) = trial.get_mut("couplings") {
                            list.push(Value::Object(record));
                        }
                    }
                }
                let trial = Value::Object(trial);
                let plan = plan_job_tools(&trial, &[py_str(get(row, "id"))], interface.as_str(), None)?;
                if truthy(get(&plan, "conditions")) || !truthy(get(&plan, "tools")) {
                    continue;
                }
                let tool = &as_list(get(&plan, "tools"))[0];
                let holder = as_list(get(&trial, "holders"))
                    .iter()
                    .find(|item| py_eq(get(item, "id"), get(tool, "holder_id")))
                    .ok_or_else(|| ScError::value_error("StopIteration: no holder of the planned tool".to_string()))?;
                let gauge = _number(get(holder, "gauge_length_mm"));
                let stickout = py_float(get(tool, "stickout_mm"))?;
                let gauge = match gauge {
                    Some(g) if !(g + stickout > py_float(get(values, "max_tool_length_mm"))?) => g,
                    _ => continue,
                };
                // Two limits (SubCAD `tool_reach`): the flutes cut the material height, the projection from the holder
                // (or a shorter recorded reach) is how deep the tip goes below the setup face.
                let projection = py_min2(stickout, _number(get(&specs, "reach_mm")).filter(|v| *v != 0.0).unwrap_or(stickout));
                let mut cut = py_min2(flute, projection);
                let mut reach = projection;
                // A long-neck end mill (d2o#2161 fault 2): its neck, narrower than the cutter, goes down to its recorded
                // reach; the shank starts above it.
                let neck_d = if !drill && !chamfer { _number(get(&specs, "neck_diameter_mm")) } else { None };
                let mut neck = Dict::new();
                if let Some(n) = neck_d.filter(|v| *v != 0.0) {
                    if projection > cut + 1e-6 {
                        neck.insert("neck_diameter_mm".into(), num_f(n));
                        neck.insert("neck_length_mm".into(), num_f(projection));
                    }
                }
                // Rated drilling depth and flute length are separate limits. Keep the drill point inside the flute.
                if drill {
                    let t = diameter / (2.0 * (point.unwrap() / 2.0).to_radians().tan());
                    tip = Some(t);
                    cut = py_min2(cut - t, _number(get(&specs, "max_depth_mm")).filter(|v| *v != 0.0).unwrap_or(cut));
                    reach -= t;
                }
                if cut <= 0.0 {
                    continue;
                }
                let used = [get(tool, "holder_id").clone(), get(tool, "coupling_id").clone()];
                let mut purchases: Vec<Value> = Vec::new();
                if !already_owned {
                    purchases.push(purchase_record(row)?);
                }
                for component in additions {
                    if used.iter().any(|u| py_eq(u, get(component, "id"))) {
                        purchases.push(purchase_record(component)?);
                    }
                }
                let machine = json!({"machine_id": get(profile, "machine_id"), "code": get(profile, "machine_code"),
                    "name": get(profile, "machine_name"), "interface": interface,
                    "maximum_spindle_speed_rpm": get(values, "maximum_spindle_speed_rpm"), "mount": null,
                    "signature": get(profile, "signature")});
                let assembly_id = format!(
                    "CAT-{}",
                    &sha_hex(&format!(
                        "{}:{}:{}:{}",
                        py_str(get(row, "id")),
                        py_str(get(profile, "machine_id")),
                        py_str(get(tool, "holder_id")),
                        py_str(get(tool, "coupling_id"))
                    ))[..20]
                );
                let flutes_assumed = !num_truthy(recorded_flutes);
                let mut option = Dict::new();
                option.insert("id".into(), get(row, "id").clone());
                option.insert("catalogue_id".into(), get(row, "id").clone());
                option.insert("catalogue_version".into(), get(row, "version").clone());
                option.insert("source".into(), json!("catalogue"));
                option.insert("owned".into(), json!(false));
                option.insert("tier".into(), json!(2));
                option.insert("assembly_id".into(), json!(assembly_id));
                option.insert("category".into(), json!(category));
                option.insert("name".into(), name_v.clone());
                option.insert("diameter_mm".into(), num_f(diameter));
                if chamfer {
                    option.insert("tip_angle_deg".into(), opt_num(point));
                    option.insert("tip_diameter_mm".into(), opt_num(tip));
                    option.insert("flutes_assumed".into(), json!(flutes_assumed));
                }
                // A spot drill (B6): the plan spots the drilled holes with it (`machining_plan._spot_drill_operations`).
                if family == SPOT_FAMILY {
                    option.insert("spot_drill".into(), json!(true));
                }
                if rounding {
                    option.insert("radius_mm".into(), opt_num(radius));
                    option.insert("tip_diameter_mm".into(), opt_num(tip));
                    option.insert("flutes_assumed".into(), json!(flutes_assumed));
                }
                if let Some(cr) = corner_radius {
                    option.insert("corner_radius_mm".into(), num_f(cr));
                }
                if let Some(t) = tap.as_ref().filter(|t| truthy(t)) {
                    for key in TAP_FIELDS {
                        if !get(t, key).is_null() {
                            option.insert(key.to_string(), get(t, key).clone());
                        }
                    }
                }
                if let Some(tm) = tm_vals.as_ref().filter(|t| truthy(t)) {
                    for key in THREAD_MILL_FIELDS {
                        if !get(tm, key).is_null() {
                            option.insert(key.to_string(), get(tm, key).clone());
                        }
                    }
                    option.insert("cutting_length_mm".into(), num_f(flute));
                    option.insert("flutes_assumed".into(), json!(flutes_assumed));
                }
                option.insert("flute_mm".into(), num_f(cut));
                option.insert("reach_mm".into(), num_f(py_max2(reach, cut)));
                option.insert("flutes".into(), json!(flutes_i));
                option.insert("materials".into(), json!(sorted_keys));
                option.insert("stickout_mm".into(), get(tool, "stickout_mm").clone());
                option.insert("shank_diameter_mm".into(), num_f(shank));
                for (key, value) in &neck {
                    option.insert(key.clone(), value.clone());
                }
                if let Some(hd) = _number(get(holder, "diameter_mm")).filter(|v| *v != 0.0) {
                    option.insert("holder_diameter_mm".into(), num_f(hd));
                }
                option.insert("maximum_spindle_speed_rpm".into(), get(values, "maximum_spindle_speed_rpm").clone());
                option.insert("material_groups".into(), get(row, "material_groups").clone());
                option.insert("max_hardness_hrc".into(), get(&specs, "max_hardness_hrc").clone());
                option.insert("tool_material".into(), get(row, "tool_material").clone());
                option.insert("price_inr".into(), opt_num(row_price(row)?));
                option.insert("pack_qty".into(), get(row, "pack_qty").clone());
                option.insert("purchase_tools".into(), Value::Array(purchases));
                let tool_type = if drill {
                    "drill"
                } else if chamfer {
                    "chamfer"
                } else if rounding {
                    "corner_round"
                } else if ball {
                    "ball_endmill"
                } else if bull_nose {
                    "bull_nose"
                } else if tap_on {
                    "tap"
                } else if thread_mill {
                    "thread_mill"
                } else {
                    "flat_endmill"
                };
                let mut snapshot = Dict::new();
                snapshot.insert("assembly_id".into(), json!(assembly_id));
                snapshot.insert("source".into(), json!("catalogue"));
                snapshot.insert("owned".into(), json!(false));
                snapshot.insert("catalogue_id".into(), get(row, "id").clone());
                snapshot.insert("tool_type".into(), json!(tool_type));
                // The tap values for `milling_tapping.tap_path` (the snapshot has no store item specs).
                if tap_on {
                    let mut tap_specs = Dict::new();
                    for key in [
                        "thread", "pitch_mm", "tap_type", "hand", "tap_drill_mm", "lead_length_mm", "tolerance", "max_rpm",
                        "overall_length_mm", "max_thread_depth_mm", "flutes",
                    ] {
                        if !get(&specs, key).is_null() {
                            tap_specs.insert(key.to_string(), get(&specs, key).clone());
                        }
                    }
                    tap_specs.insert("tool_material".into(), get(row, "tool_material").clone());
                    snapshot.insert("tap_specs".into(), Value::Object(tap_specs));
                }
                if let Some(tm) = tm_vals.as_ref().filter(|t| truthy(t)) {
                    let mut tm_specs = dict_of(tm);
                    tm_specs.insert("cutting_length_mm".into(), num_f(flute));
                    tm_specs.insert("reach_mm".into(), num_f(projection));
                    tm_specs.insert("shank_diameter_mm".into(), num_f(shank));
                    tm_specs.insert("flutes".into(), json!(flutes_i));
                    tm_specs.insert("tool_material".into(), get(row, "tool_material").clone());
                    for key in [
                        "single_tooth", "teeth", "pitch_mm", "pitch_min_mm", "pitch_max_mm",
                        "profile", "min_hole_mm", "neck_dia_mm", "comp_mode",
                    ] {
                        if let Some(v) = tm_specs.get(key) {
                            if !v.is_null() {
                                snapshot.insert(key.to_string(), v.clone());
                            }
                        }
                    }
                    snapshot.insert("cutting_length_mm".into(), num_f(flute));
                    snapshot.insert("thread_mill_specs".into(), Value::Object(tm_specs));
                }
                snapshot.insert("name".into(), name_v.clone());
                if chamfer || rounding {
                    snapshot.insert("tip_diameter_mm".into(), opt_num(tip));
                }
                if rounding {
                    snapshot.insert("radius_mm".into(), opt_num(radius));
                }
                snapshot.insert("diameter_mm".into(), num_f(diameter));
                snapshot.insert("flute_length_mm".into(), num_f(flute));
                snapshot.insert("reach_mm".into(), num_f(projection));
                snapshot.insert("stickout_mm".into(), get(tool, "stickout_mm").clone());
                snapshot.insert("shank_diameter_mm".into(), num_f(shank));
                snapshot.insert("overall_length_mm".into(), num_f(overall));
                for (key, value) in &neck {
                    snapshot.insert(key.clone(), value.clone());
                }
                snapshot.insert("num_flutes".into(), json!(flutes_i));
                snapshot.insert(
                    "corner_radius_mm".into(),
                    if ball {
                        num_f(diameter / 2.0)
                    } else if let Some(cr) = corner_radius {
                        num_f(cr)
                    } else {
                        json!(0)
                    },
                );
                snapshot.insert("tip_angle_deg".into(), opt_num(point));
                snapshot.insert("holder_tool_item_id".into(), get(tool, "holder_id").clone());
                snapshot.insert("holder_diameter_mm".into(), get(holder, "diameter_mm").clone());
                snapshot.insert("holder_length_mm".into(), num_f(gauge));
                snapshot.insert("holder_geometry_status".into(), json!("unverified"));
                snapshot.insert("interface".into(), interface.clone());
                snapshot.insert(
                    "components".into(),
                    json!({"holder": get(tool, "holder_id"), "collet": get(tool, "coupling_id"), "pull_stud": get(tool, "stud_id")}),
                );
                snapshot.insert("factory_id".into(), get(profile, "factory_id").clone());
                snapshot.insert("material_keys".into(), json!(sorted_keys));
                snapshot.insert("material_groups".into(), get(row, "material_groups").clone());
                snapshot.insert("tool_material".into(), get(row, "tool_material").clone());
                snapshot.insert("coating".into(), get(row, "coating").clone());
                snapshot.insert("point_geometry_source".into(), json!("catalogue"));
                snapshot.insert("interface_qualified_machines".into(), json!([machine]));
                option.insert("snapshot".into(), Value::Object(snapshot));
                options.push(Value::Object(option));
                if additions.is_empty() {
                    break;
                }
            }
        }
        if !options.is_empty() {
            let mut keyed = Vec::new();
            for item in options {
                let mut total = 0.0;
                for p in as_list(get(&item, "purchase_tools")) {
                    total += py_float(or(get(p, "price_inr"), &json!(0)))?
                        / py_max2(py_float(or(get(p, "pack_qty"), &json!(1)))?, 1.0);
                }
                let id = py_str(get(&item, "assembly_id"));
                keyed.push(((total, id), item));
            }
            if let Some((_, best)) = first_min(keyed, |(k, _)| k.clone()) {
                result.push(best);
            }
        }
    }
    result.extend(_roughing_options(&active, store, machines, materials)?);
    Ok(result)
}

/// The cutter kinds that the Step Classifier and SubCAD know. The roughing and facing cutters (#1404) are for the time
/// formula only: an engine refuses a request with a category it does not know.
pub const SOLID_CATEGORIES: &[&str] = &["drill_bit", "end_mill", "chamfer_mill", "tap", "thread_mill"];

// py: backend/app/services/milling_catalogue.py::solid_cutters @ 5a3b63fbda92
/// The planning cutters without the roughing and facing cutters, with the same context.
pub fn solid_cutters(cutters: Option<&OwnedCutters>) -> Option<OwnedCutters> {
    let cutters = cutters?;
    let kept: Vec<Value> =
        cutters.items.iter().filter(|c| get(c, "category").as_str().map_or(false, |k| SOLID_CATEGORIES.contains(&k))).cloned().collect();
    Some(OwnedCutters::__init__(kept, Some(cutters.not_assembled.clone()), cutters.context.clone()))
}

/// `milling_job_tooling.ASSUMED_SHANK_REACH_RATIO` and `ASSUMED_SHELL_HEIGHT_MM` (imported names of this module).
pub const ASSUMED_SHANK_REACH_RATIO: f64 = 3.0;
pub const ASSUMED_SHELL_HEIGHT_MM: f64 = 40.0;
/// `milling_job_tooling.SIDE_LOCK_FACTOR`, `SHELL_ARBOR_FACTOR`.
const SIDE_LOCK_FACTOR: f64 = 2.25;
const SHELL_ARBOR_FACTOR: f64 = 2.2;

// py: backend/app/services/milling_catalogue.py::_owned_roughing_cutters @ 13106997ff59
/// The owned insert cutters (face, shoulder and high-feed mills, #1404) that a job can use (`plan_job_tools`, #878).
pub fn _owned_roughing_cutters(store: &Value, prices: &crate::tool_wear::ToolPrices, machines: &Value) -> ScResult<Vec<Value>> {
    use crate::milling_job_tooling::{insert_kind, insert_seat, plan_job_tools, planning_store};
    // The owned items built by the job build rule, not the tools assembled now.
    let store = planning_store(store)?;
    let profile = as_list(get(machines, "profiles")).iter().find(|row| get(row, "status").as_str() == Some("ready"));
    let largest = _number(get(or(get(profile.unwrap_or(&NONE), "values"), &NONE), "max_tool_diameter_mm"));
    let mut result = Vec::new();
    for item in as_list(get(&store, "cutters")) {
        let kind = insert_kind(item);
        let diameter = _number(get(item, "diameter_mm"));
        let teeth = _number(get(item, "insert_pockets")).filter(|v| *v != 0.0).or_else(|| _number(get(item, "flutes")));
        let (kind, diameter, teeth) = match (kind.filter(|k| !k.is_empty()), diameter.filter(|v| *v != 0.0), teeth.filter(|v| *v != 0.0)) {
            (Some(k), Some(d), Some(t)) => (k, d, t),
            _ => continue,
        };
        if largest.map_or(false, |l| l != 0.0 && diameter > l) {
            continue;
        }
        let plan = plan_job_tools(&store, &[py_str(get(item, "id"))], None, None)?;
        if !truthy(get(&plan, "tools")) {
            continue;
        }
        let tool = &as_list(get(&plan, "tools"))[0];
        let cut = get(tool, "length_of_cut_mm").clone();
        let empty = Value::Object(Dict::new());
        let holder = as_list(get(&store, "holders")).iter().find(|row| py_eq(get(row, "id"), get(tool, "holder_id"))).unwrap_or(&empty);
        let found = prices.resolve(&json!({"item_id": get(item, "id"), "catalogue_id": get(item, "catalogue_id")}));
        let teeth_i = py_int(teeth)?;
        let mut record = Dict::new();
        record.insert("id".into(), get(item, "id").clone());
        record.insert("source".into(), json!("owned"));
        record.insert("assembly_id".into(), get(tool, "assembly_id").clone());
        record.insert("assembly".into(), get(tool, "kind").clone());
        record.insert("name".into(), get(item, "name").clone());
        record.insert("category".into(), json!(kind));
        record.insert("diameter_mm".into(), num_f(diameter));
        record.insert("flutes".into(), json!(teeth_i));
        record.insert("pockets".into(), json!(teeth_i));
        record.insert("flute_mm".into(), cut.clone());
        record.insert("max_depth_mm".into(), cut);
        record.insert("insert_seat".into(), insert_seat(item).map(Value::String).unwrap_or(Value::Null));
        record.insert("reach_mm".into(), get(tool, "reach_mm").clone());
        record.insert("reach_assumed".into(), json!(truthy(get(tool, "reach_assumed"))));
        record.insert("holder".into(), get(holder, "name").clone());
        record.insert("tool_material".into(), json!("carbide inserts"));
        if truthy(get(item, "planning_materials")) {
            record.insert("materials".into(), get(item, "planning_materials").clone());
        }
        if truthy(get(item, "catalogue_id")) {
            record.insert("catalogue_id".into(), get(item, "catalogue_id").clone());
        }
        if truthy(get(&found, "price")) {
            record.insert("price_inr".into(), get(&found, "price").clone());
            record.insert("pack_qty".into(), json!(1));
            record.insert("price_source".into(), get(&found, "source").clone());
        }
        result.push(Value::Object(record));
    }
    Ok(result)
}

/// The roughing and facing cutter families of the catalogue (#1404) and the category the planner knows them by.
pub fn roughing_families(family: &str) -> Option<&'static str> {
    Some(match family {
        "face_mill" => "face_mill",
        "shoulder_mill" => "indexable_end_mill",
        "high_feed_mill" => "high_feed_mill",
        "roughing_end_mill" => "roughing_end_mill",
        _ => return None,
    })
}

// py: backend/app/services/milling_catalogue.py::_roughing_options @ e5e201c71088
/// The catalogue roughing and facing cutters that a ready mill can hold: a shank cutter in a side-lock holder of its
/// shank, a shell cutter on a shell-mill arbor of its bore, with the insert pack of each ISO material group.
pub fn _roughing_options(active: &[&Value], store: &Value, machines: &Value, materials: &Value) -> ScResult<Vec<Value>> {
    let params_of = |row: &Value| or(get(row, "params"), &NONE).clone();
    let holders: Vec<&Value> = active
        .iter()
        .copied()
        .filter(|row| {
            get(row, "family").as_str() == Some("bt40_holder")
                && matches!(get(&params_of(row), "type").as_str(), Some("side_lock") | Some("shell_mill_arbor"))
        })
        .collect();
    let mut inserts: IndexMap<(String, String), &Value> = IndexMap::new();
    for row in active.iter().copied() {
        if get(row, "family").as_str() == Some("milling_insert") && num_truthy(_number(get(row, "price_inr"))) {
            let seat = crate::milling_cutting_data::text_or_empty(get(&params_of(row), "insert_seat"));
            for group in as_list(get(row, "material_groups")) {
                inserts.entry((seat.clone(), py_str(group))).or_insert(row);
            }
        }
    }
    let mut result = Vec::new();
    for row in active.iter().copied() {
        let category = match get(row, "family").as_str().and_then(roughing_families) {
            Some(c) => c,
            None => continue,
        };
        if !has_vmc(row) || !num_truthy(_number(get(row, "price_inr"))) {
            continue;
        }
        let specs = params_of(row);
        let diameter = _number(get(&specs, "diameter_mm"));
        let (shank, bore) = (_number(get(&specs, "shank_diameter_mm")), _number(get(&specs, "arbor_bore_mm")));
        let teeth = _number(get(&specs, "pockets")).filter(|v| *v != 0.0).or_else(|| _number(get(&specs, "flutes")));
        let cut = _number(get(&specs, "max_depth_mm")).filter(|v| *v != 0.0).or_else(|| _number(get(&specs, "length_of_cut_mm")));
        let seat = crate::milling_cutting_data::text_or_empty(get(&specs, "insert_seat"));
        let (diameter, teeth, cut) = match (diameter.filter(|v| *v != 0.0), teeth.filter(|v| *v != 0.0), cut.filter(|v| *v != 0.0)) {
            (Some(d), Some(t), Some(c)) if num_truthy(shank) || num_truthy(bore) => (d, t, c),
            _ => continue,
        };
        // An indexable cutter needs its inserts for a material group; a solid roughing end mill has its own edges.
        let groups: Vec<String> = as_list(get(row, "material_groups"))
            .iter()
            .map(py_str)
            .filter(|group| category == "roughing_end_mill" || inserts.contains_key(&(seat.clone(), group.clone())))
            .collect();
        let mut keys: Vec<String> = Vec::new();
        for grade in as_list(get(materials, "grades")) {
            if let Some(group) = catalogue_tool_group(get(grade, "family")) {
                if groups.contains(&group) {
                    keys.push(py_str(get(grade, "engine_material_key")));
                }
            }
        }
        if keys.is_empty() {
            continue;
        }
        let shank_set = num_truthy(shank);
        let (kind, size) = if shank_set { ("side_lock", shank) } else { ("shell_mill_arbor", bore) };
        let holder = holders.iter().copied().find(|item| {
            let hp = params_of(item);
            get(&hp, "type").as_str() == Some(kind) && _number(get(&hp, "size")) == size
        });
        let holder = match holder {
            Some(h) => h,
            None => continue,
        };
        let teeth_i = py_int(teeth)?;
        for profile in as_list(get(machines, "profiles")) {
            let values = or(get(profile, "values"), &NONE);
            if get(profile, "status").as_str() != Some("ready")
                || get(values, "spindle_interface").as_str() != Some("BT40")
                || !num_truthy(_number(get(values, "max_tool_diameter_mm")))
                || diameter > py_float(get(values, "max_tool_diameter_mm"))?
            {
                continue;
            }
            let gauge = _number(get(&params_of(holder), "gauge_length_mm")).filter(|v| *v != 0.0).unwrap_or(0.0);
            let mut reach = _number(get(&specs, "reach_mm")).filter(|v| *v != 0.0).unwrap_or(if shank_set {
                ASSUMED_SHANK_REACH_RATIO * diameter
            } else {
                gauge + ASSUMED_SHELL_HEIGHT_MM
            });
            let assembly_id = format!(
                "CAT-{}",
                &sha_hex(&format!("{}:{}:{}", py_str(get(row, "id")), py_str(get(profile, "machine_id")), py_str(get(holder, "id"))))[..20]
            );
            let insert_rows: Vec<(String, &Value)> = groups
                .iter()
                .filter_map(|group| inserts.get(&(seat.clone(), group.clone())).map(|item| (group.clone(), *item)))
                .collect();
            reach = py_max2(reach, cut);
            let record = if INSERT_SNAPSHOT_KINDS.contains(&category) {
                Some(_roughing_snapshot(
                    row, holder, profile, &assembly_id, category, diameter, teeth_i, cut, reach, shank, gauge, &keys, &seat,
                )?)
            } else {
                None
            };
            let mut sorted_keys = keys.clone();
            sorted_keys.sort();
            let mut insert_map = Dict::new();
            for (group, item) in insert_rows {
                let mut purchase = match purchase_record(item)? {
                    Value::Object(m) => m,
                    _ => Dict::new(),
                };
                let pack = py_max2(py_float(or(get(item, "pack_qty"), &json!(1)))?, 1.0);
                purchase.insert("quantity".into(), json!(std::cmp::max(1, py_ceil(teeth / pack)?)));
                let edges = _number(get(&params_of(item), "cutting_edges")).filter(|v| *v != 0.0).map(num_f).unwrap_or(json!(1));
                insert_map.insert(
                    group,
                    json!({"catalogue_id": get(item, "id"), "price_inr": opt_num(_number(get(item, "price_inr"))),
                           "pack_qty": get(item, "pack_qty"), "cutting_edges": edges, "purchase": Value::Object(purchase)}),
                );
            }
            let tool_material = if truthy(get(row, "tool_material")) {
                get(row, "tool_material").clone()
            } else if !seat.is_empty() {
                json!("carbide")
            } else {
                Value::Null
            };
            let mut option = Dict::new();
            option.insert("id".into(), get(row, "id").clone());
            option.insert("catalogue_id".into(), get(row, "id").clone());
            option.insert("catalogue_version".into(), get(row, "version").clone());
            option.insert("source".into(), json!("catalogue"));
            option.insert("owned".into(), json!(false));
            option.insert("tier".into(), json!(2));
            option.insert("assembly_id".into(), json!(assembly_id));
            option.insert("category".into(), json!(category));
            option.insert("name".into(), or(get(row, "order_code"), get(row, "id")).clone());
            option.insert("diameter_mm".into(), num_f(diameter));
            option.insert("flutes".into(), json!(teeth_i));
            option.insert("pockets".into(), json!(teeth_i));
            option.insert("flute_mm".into(), num_f(cut));
            option.insert("max_depth_mm".into(), num_f(cut));
            option.insert("reach_mm".into(), num_f(reach));
            option.insert("reach_assumed".into(), json!(!num_truthy(_number(get(&specs, "reach_mm")))));
            option.insert("insert_seat".into(), if seat.is_empty() { Value::Null } else { json!(seat) });
            option.insert("approach_angle_deg".into(), opt_num(_number(get(&specs, "approach_angle_deg"))));
            option.insert("materials".into(), json!(sorted_keys));
            option.insert("material_groups".into(), get(row, "material_groups").clone());
            option.insert("tool_material".into(), tool_material);
            option.insert("maximum_spindle_speed_rpm".into(), get(values, "maximum_spindle_speed_rpm").clone());
            option.insert("price_inr".into(), opt_num(row_price(row)?));
            option.insert("pack_qty".into(), get(row, "pack_qty").clone());
            option.insert("purchase_tools".into(), json!([purchase_record(row)?, purchase_record(holder)?]));
            option.insert("inserts".into(), Value::Object(insert_map));
            option.insert("machine".into(), json!({"machine_id": get(profile, "machine_id"), "code": get(profile, "machine_code")}));
            if let Some(record) = record.filter(truthy) {
                option.insert("snapshot".into(), record);
            }
            result.push(Value::Object(option));
            break;
        }
    }
    Ok(result)
}

/// The insert cutters of the catalogue that get a tool record for the price program (d2o#2129).
pub const INSERT_SNAPSHOT_KINDS: &[&str] = &["indexable_end_mill", "face_mill", "high_feed_mill"];

// py: backend/app/services/milling_catalogue.py::_roughing_snapshot @ 767770072f3b
/// The tool record of a catalogue insert cutter to buy, for the price program (d2o#2129): the same values as the job
/// build of an owned insert cutter (`milling_job_tooling._insert_tool`).
pub fn _roughing_snapshot(
    row: &Value,
    holder: &Value,
    profile: &Value,
    assembly_id: &str,
    category: &str,
    diameter: f64,
    teeth: i64,
    cut: f64,
    reach: f64,
    shank: Option<f64>,
    gauge: f64,
    keys: &[String],
    seat: &str,
) -> ScResult<Value> {
    let params = or(get(holder, "params"), &NONE);
    let size = _number(get(params, "size"));
    let holder_diameter = _number(get(params, "diameter_mm")).filter(|v| *v != 0.0).or_else(|| {
        size.filter(|v| *v != 0.0).map(|s| {
            py_round(s * (if get(params, "type").as_str() == Some("side_lock") { SIDE_LOCK_FACTOR } else { SHELL_ARBOR_FACTOR }), 1)
        })
    });
    let values = or(get(profile, "values"), &NONE);
    let mut sorted_keys = keys.to_vec();
    sorted_keys.sort();
    let mut out = Dict::new();
    out.insert("assembly_id".into(), json!(assembly_id));
    out.insert("source".into(), json!("catalogue"));
    out.insert("owned".into(), json!(false));
    out.insert("catalogue_id".into(), get(row, "id").clone());
    out.insert("tool_type".into(), json!(category));
    out.insert("name".into(), or(get(row, "order_code"), get(row, "id")).clone());
    out.insert("diameter_mm".into(), num_f(diameter));
    out.insert("flute_length_mm".into(), num_f(cut));
    out.insert("reach_mm".into(), num_f(reach));
    out.insert("stickout_mm".into(), num_f(reach));
    out.insert("num_flutes".into(), json!(teeth));
    let row_corner_r = _number(get(or(get(row, "params"), &NONE), "corner_radius_mm"))
        .or_else(|| _number(get(or(get(row, "specs"), &NONE), "corner_radius_mm")));
    out.insert("corner_radius_mm".into(), row_corner_r.map(num_f).unwrap_or_else(|| json!(0)));
    if let Some(s) = shank.filter(|v| *v != 0.0) {
        out.insert("shank_diameter_mm".into(), num_f(s));
    }
    out.insert("overall_length_mm".into(), num_f(py_round(reach + gauge, 3)));
    out.insert("insert_seat".into(), if seat.is_empty() { Value::Null } else { json!(seat) });
    out.insert("reach_assumed".into(), json!(true));
    out.insert("holder_tool_item_id".into(), get(holder, "id").clone());
    out.insert("holder_diameter_mm".into(), opt_num(holder_diameter));
    out.insert("holder_length_mm".into(), if gauge != 0.0 { num_f(gauge) } else { Value::Null });
    out.insert("holder_geometry_status".into(), json!("unverified"));
    out.insert("interface".into(), get(values, "spindle_interface").clone());
    out.insert("components".into(), json!({"holder": get(holder, "id"), "collet": null, "pull_stud": null}));
    out.insert("factory_id".into(), get(profile, "factory_id").clone());
    out.insert("material_keys".into(), json!(sorted_keys));
    out.insert("material_groups".into(), get(row, "material_groups").clone());
    out.insert(
        "tool_material".into(),
        if truthy(get(row, "tool_material")) {
            get(row, "tool_material").clone()
        } else if !seat.is_empty() {
            json!("carbide")
        } else {
            Value::Null
        },
    );
    out.insert("coating".into(), get(row, "coating").clone());
    out.insert(
        "interface_qualified_machines".into(),
        json!([{"machine_id": get(profile, "machine_id"), "code": get(profile, "machine_code"),
                "name": get(profile, "machine_name"), "interface": get(values, "spindle_interface"),
                "maximum_spindle_speed_rpm": get(values, "maximum_spindle_speed_rpm"), "mount": null}]),
    );
    Ok(Value::Object(out))
}

/// The fields of a planning cutter that name it and give no planning value (Rajesh, 2026-11-18).
pub const IDENTITY_FIELDS: &[&str] =
    &["id", "name", "assembly_id", "assembly", "catalogue_id", "holder", "price_source", "order_code", "selected_material", "cost_context"];

fn without_identity(item: &Value) -> Value {
    let mut out = Dict::new();
    for (key, value) in as_dict(item).into_iter().flatten() {
        if !IDENTITY_FIELDS.contains(&key.as_str()) {
            out.insert(key.clone(), value.clone());
        }
    }
    Value::Object(out)
}

// py: backend/app/services/milling_catalogue.py::_planning_values @ b4b906b4d294
pub fn _planning_values(cutter: &Value) -> String {
    py_json_dumps(&without_identity(cutter), true, None, true)
}

// py: backend/app/services/milling_catalogue.py::cutters_digest @ 1650780d717f
/// The digest of what the plan reads of the cutters: each cutter's planning values, as a sorted set with duplicates
/// removed, the cost data (the catalogue choice) and the store cutters not assembled. No ids, names or assembly marks.
pub fn cutters_digest(cutters: &OwnedCutters) -> ScResult<String> {
    let missing: Vec<Value> = cutters.not_assembled.iter().map(without_identity).collect();
    let planning: std::collections::BTreeSet<String> = cutters.items.iter().map(_planning_values).collect();
    let not_assembled: std::collections::BTreeSet<String> =
        missing.iter().map(|item| py_json_dumps(item, true, None, true)).collect();
    crate::hooks::digest(&json!({
        "cutters": planning.into_iter().collect::<Vec<_>>(),
        "context": cutters.context.clone().unwrap_or(Value::Null),
        "not_assembled": not_assembled.into_iter().collect::<Vec<_>>(),
    }))
}

// py: backend/app/services/milling_catalogue.py::_copy_cutters @ cd4b6afa031e
/// A copy that the caller owns (Python: pickle, else deepcopy).
pub fn _copy_cutters(cutters: &OwnedCutters) -> OwnedCutters {
    cutters.clone() // py-suspect-ok: a clone is the deep copy
}

/// Order rule "Tool purchase rule" (Setup → Coupons and rules, #1404): when the plan may choose a tool that D2O must buy.
pub const PAYBACK: &str = "payback";
pub const LOWEST_PRICE: &str = "lowest_price";
pub const WHEN_NEEDED: &str = "when_needed";
pub const PURCHASE_RULES: &[&str] = &[PAYBACK, LOWEST_PRICE, WHEN_NEEDED];
pub const DEFAULT_PURCHASE_RULE: &str = LOWEST_PRICE;

// py: backend/app/services/milling_catalogue.py::purchase_rule @ fd5769f06780
/// The rule of the planning cutters: `payback`, `lowest_price` or `when_needed`.
pub fn purchase_rule(context: Option<&Value>) -> &'static str {
    let rule = get(context.unwrap_or(&NONE), "purchase_rule");
    PURCHASE_RULES.iter().copied().find(|r| rule.as_str() == Some(*r)).unwrap_or(DEFAULT_PURCHASE_RULE)
}

// py: backend/app/services/milling_catalogue.py::tool_purchase_price @ 2403fbe15c34
/// What D2O pays to have a catalogue tool: the tool and the holder parts that join its purchase.
pub fn tool_purchase_price(tool: &Value) -> f64 {
    let fallback = vec![json!({"price_inr": get(tool, "price_inr"), "pack_qty": get(tool, "pack_qty"), "quantity": 1})];
    let lines: Vec<Value> = if truthy(get(tool, "purchase_tools")) { as_list(get(tool, "purchase_tools")).to_vec() } else { fallback };
    let mut total = 0.0;
    for line in &lines {
        let price = _number(get(line, "price_inr")).filter(|v| *v != 0.0).unwrap_or(0.0);
        let pack = py_max2(_number(get(line, "pack_qty")).filter(|v| *v != 0.0).unwrap_or(1.0), 1.0);
        // A pack is bought whole: the pack price for each started pack.
        let quantity = py_max2(_number(get(line, "quantity")).filter(|v| *v != 0.0).unwrap_or(1.0), 1.0);
        total += price * (quantity / pack).ceil();
    }
    total
}

// py: backend/app/services/milling_catalogue.py::choose_purchase @ 42f30c8221ec
/// The owned or the catalogue tool by the purchase rule. `units`: how many times the saving of this choice comes
/// on the order. Python defaults: `material=None`, `depth=1`, `hole_diameter=None`, `units=1`.
pub fn choose_purchase<'a>(
    owned_choice: Option<&'a Value>,
    bought_choice: Option<&'a Value>,
    context: Option<&Value>,
    material: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    units: f64,
) -> ScResult<Option<&'a Value>> {
    let (owned, bought) = match (owned_choice, bought_choice) {
        (Some(o), Some(b)) => (o, b),
        _ => return Ok(if owned_choice.map_or(false, truthy) { owned_choice } else { bought_choice }),
    };
    let rule = purchase_rule(context);
    if rule == WHEN_NEEDED {
        return Ok(Some(owned));
    }
    let owned_cost = cutter_cost(owned, material, depth, hole_diameter, context, true)?;
    let bought_cost = cutter_cost(bought, material, depth, hole_diameter, context, true)?;
    let (owned_cost, bought_cost) = match (owned_cost, bought_cost) {
        (Some(o), Some(b)) => (o, b),
        _ => return Ok(Some(owned)), // without cutting or life data the costs are not comparable: no purchase for time
    };
    let saving = owned_cost - bought_cost;
    if rule == LOWEST_PRICE {
        return Ok(Some(if saving > 1e-9 { bought } else { owned }));
    }
    Ok(Some(if saving > 1e-9 && saving * py_max2(units, 1.0) >= tool_purchase_price(bought) { bought } else { owned }))
}

/// `next((grade for grade in context.get("materials", []) if grade["engine_material_key"] == material), {})`.
fn grade_of<'a>(context: &'a Value, material: Option<&str>) -> &'a Value {
    static EMPTY: std::sync::OnceLock<Value> = std::sync::OnceLock::new();
    let wanted = material.map(|m| json!(m)).unwrap_or(Value::Null);
    as_list(get(context, "materials"))
        .iter()
        .find(|grade| py_eq(get(grade, "engine_material_key"), &wanted))
        .unwrap_or_else(|| EMPTY.get_or_init(|| Value::Object(Dict::new())))
}

/// `tool.get("cost_context")`: the cost context of a planning cutter (`milling_hole_methods.cutters_for_material`
/// gives it to each catalogue cutter of a material list). Every reader of the context of a cutter calls this
/// function, so that the cutters can share one context.
pub fn cost_context_of(tool: &Value) -> &Value {
    let value = get(tool, "cost_context");
    if let Value::Object(map) = value {
        if map.len() == 1 {
            if let Some(Value::String(id)) = map.get(SHARED_CONTEXT_KEY) {
                // A marker is made only by `share_cost_context`, and the store never removes a context, so a marker
                // always resolves in its own process. A marker that does not resolve (one that went out of the
                // process and came back) must never price with no context or another one: stop.
                return shared_context(id).unwrap_or_else(|| {
                    panic!("cost_context_of: the shared cost context {id} is not in this process (a marker left the process)")
                });
            }
        }
    }
    value
}

/// The key of the marker that stands for a shared cost context in a cutter: `{"$shared_cost_context": "<hash>"}`.
/// Python gives each catalogue cutter a reference to the one context dict of the cutter list; a Rust `Value` cannot
/// share, so `cutters_for_material` copied the context (about 0.2 MB) into each of 654 cutters (a13, PT-004132
/// profile). The marker holds the place of that reference; `cost_context_of` gives the same context back.
pub const SHARED_CONTEXT_KEY: &str = "$shared_cost_context";

/// The most shared contexts kept. A context stays for the life of the process (a reader borrows it), so the store has
/// a limit; past it, `share_cost_context` gives a full copy, as before.
const SHARED_CONTEXTS_KEPT: usize = 32;

static SHARED_CONTEXTS: Mutex<Vec<(String, &'static Value)>> = Mutex::new(Vec::new());

fn shared_context(id: &str) -> Option<&'static Value> {
    let kept = SHARED_CONTEXTS.lock().unwrap_or_else(|e| e.into_inner());
    kept.iter().find(|(key, _)| key == id).map(|(_, context)| *context)
}

/// The value to put under `"cost_context"` of a cutter: a marker of the one stored copy of ``context`` (the same
/// marker for an equal context), or a full copy when the store is full.
///
/// The cost context is a price input, so the rules are exact:
/// - The marker is the content hash of the context, and the stored copy must also be equal to ``context`` value for
///   value: a changed cost book gets a new marker, and a hash collision gets a full copy, never the other context.
/// - The store never removes a context (a reader borrows it for the life of the process), so a marker cannot point
///   to a removed context. Past `SHARED_CONTEXTS_KEPT` a cutter gets a full copy.
/// - A stored context is never changed (`&'static Value`), so two reviews or threads that share a marker read the
///   same, equal value.
pub fn share_cost_context(context: &Value) -> Value {
    let id = format!("{:032x}", crate::machining_source_analysis::value_hash(context));
    let mut kept = SHARED_CONTEXTS.lock().unwrap_or_else(|e| e.into_inner());
    match kept.iter().find(|(key, _)| *key == id) {
        Some((_, stored)) if **stored == *context => {}
        Some(_) => return context.clone(),
        None if kept.len() >= SHARED_CONTEXTS_KEPT => return context.clone(),
        None => kept.push((id.clone(), Box::leak(Box::new(context.clone())))),
    }
    let mut marker = Dict::new();
    marker.insert(SHARED_CONTEXT_KEY.into(), Value::String(id));
    Value::Object(marker)
}

/// The cost context of a tool, borrowed: the context is about 0.2 MB, and Python shares it.
fn context_of<'a>(tool: &'a Value, context: Option<&'a Value>) -> &'a Value {
    if truthy(cost_context_of(tool)) {
        cost_context_of(tool)
    } else if context.map_or(false, truthy) {
        context.unwrap()
    } else {
        crate::milling_cutting_data::empty_dict()
    }
}

fn unit_price_of(tool: &Value) -> ScResult<f64> {
    Ok(py_float(or(get(tool, "price_inr"), &json!(0)))? / py_max2(py_float(or(get(tool, "pack_qty"), &json!(1)))?, 1.0))
}

fn hourly_of(rates: &Value) -> ScResult<f64> {
    Ok(py_float(or(get(rates, "rate_per_hour"), &json!(0)))? + py_float(or(get(rates, "labor_rate_per_hour"), &json!(0)))?)
}

// py: backend/app/services/milling_catalogue.py::cutter_cost @ 9540090b6646
/// Machining cost plus the consumed tool share; never charge the full purchase to the customer. `context`: the
/// cost data of the planning cutters, for an owned tool. `timed_only`: None when the tool has no cutting or life data.
/// Python defaults: `material=None`, `depth=1`, `hole_diameter=None`, `context=None`, `timed_only=False`.
pub fn cutter_cost(
    tool: &Value,
    material: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    context: Option<&Value>,
    timed_only: bool,
) -> ScResult<Option<f64>> {
    use crate::cutting_data_model::{milling_cutting_group, milling_hole_seconds};
    let context = context_of(tool, context);
    let grade = grade_of(&context, material);
    let family = json!({"material_family": get(grade, "family")});
    let rates: &Value = match or(get(context, "rates"), &NONE) {
        Value::Null => crate::milling_cutting_data::empty_dict(),
        found => found,
    };
    let group = milling_cutting_group(&family);
    let cutting = get(or(get(or(get(&rates, "cutting_data"), &NONE), "groups"), &NONE), group).clone();
    let cutting = if truthy(&cutting) { cutting } else { Value::Object(Dict::new()) };
    let kind = if get(tool, "category").as_str() == Some("drill_bit") { "drill" } else { "end_mill" };
    // The rpm and feed of the one cutting-data rule (d2o#1651): the tool material, the mill and the tool maximum rpm.
    let machine = Some(get(&context, "machine")).filter(|m| !m.is_null());
    if get(tool, "category").as_str() == Some("tap") {
        return _tap_cost(tool, &cutting, &rates, &context, &family, Some(group), depth, timed_only);
    }
    if get(tool, "category").as_str() == Some("thread_mill") {
        return _thread_mill_cost(tool, &cutting, &rates, &context, &family, Some(group), depth, hole_diameter, timed_only);
    }
    let seconds: Option<f64> = if let Some(hd) = hole_diameter.filter(|v| *v != 0.0) {
        let timing = milling_hole_seconds(
            &json!({"diameter": hd, "depth": py_max2(depth, 0.001),
                    "method": if kind == "drill" { "drill" } else { "circular_interpolation" },
                    "tool": crate::milling_cutting_data::without_cost_context(tool)}),
            Some(&cutting),
            &rates,
            machine,
            Some(group),
        )?;
        get(&timing, "seconds").as_f64()
    } else {
        use crate::milling_cutting_data::{resolve, ResolveArgs};
        let diameter = py_float(get(tool, "diameter_mm"))?;
        let ap = py_min2(py_max2(depth, 0.001), diameter / 2.0);
        // Equal cut volume: the removal rate of a cut one diameter wide and ap deep at the resolved feed.
        let found = if kind != "drill" {
            resolve(
                Some(tool),
                Some(&cutting),
                ResolveArgs {
                    operation: if kind == "drill" { "drill" } else { "mill" },
                    machine,
                    group: Some(group),
                    ae_mm: Some(diameter),
                    ap_mm: Some(ap),
                    deflection_limit_mm: _number(get(&rates, "deflection_limit_mm")),
                    reach_mm: Some(depth),
                    ..Default::default()
                },
            )?
        } else {
            None
        };
        let rate = found.map(|f| {
            f.ae_mm.filter(|v| *v != 0.0).unwrap_or(diameter) * f.ap_mm.filter(|v| *v != 0.0).unwrap_or(ap) * f.feed_mm_min
        });
        match rate.filter(|r| *r != 0.0) {
            Some(r) => Some(60.0 / r),
            None => None,
        }
    };
    let unit_price = unit_price_of(tool)?;
    let group_name = catalogue_tool_group(get(&family, "material_family")).unwrap_or_else(|| "None".to_string());
    let life_key = format!("{}:{}", if kind == "drill" { "twist_drill" } else { "end_mill" }, group_name);
    let minutes = get(or(get(or(get(&context, "life"), &NONE), "minutes"), &NONE), &life_key).clone();
    let seconds = match seconds {
        Some(s) if truthy(&minutes) => s,
        _ => {
            // Missing cutting or life data is explicit in the pricing engine; use a stable price order here.
            return Ok(if timed_only { None } else { Some(unit_price) });
        }
    };
    let hourly = hourly_of(&rates)?;
    Ok(Some(seconds / 60.0 * (hourly / 60.0 + unit_price / py_float(&minutes)?)))
}

// py: backend/app/services/milling_catalogue.py::hole_cost @ ce4a118ba0e7
/// The cost of one hole with this tool (B6): its seconds at the mill and operator rate, and its wear: cutting minutes
/// x piece price / life. None without cutting data. `detail`: filled with the seconds and the wear, for the plan record.
/// Python defaults: `material=None`, `context=None`, `through=False`, `detail=None`.
pub fn hole_cost(
    tool: &Value,
    diameter: f64,
    depth: f64,
    method: &str,
    material: Option<&str>,
    context: Option<&Value>,
    through: bool,
    detail: Option<&mut Value>,
) -> ScResult<Option<f64>> {
    use crate::cutting_data_model::{milling_cutting_group, milling_hole_seconds};
    use crate::milling_roughing::assumed_tool_life;
    let context = context_of(tool, context);
    let grade = grade_of(&context, material);
    let family = json!({"material_family": get(grade, "family")});
    let rates: &Value = match or(get(context, "rates"), &NONE) {
        Value::Null => crate::milling_cutting_data::empty_dict(),
        found => found,
    };
    let group = milling_cutting_group(&family);
    let cutting = get(or(get(or(get(&rates, "cutting_data"), &NONE), "groups"), &NONE), group).clone();
    let cutting = if truthy(&cutting) { cutting } else { Value::Object(Dict::new()) };
    let machine = Some(get(&context, "machine")).filter(|m| !m.is_null());
    let timing = milling_hole_seconds(
        &json!({"diameter": diameter, "depth": py_max2(depth, 0.001), "method": method,
                "tool": crate::milling_cutting_data::without_cost_context(tool), "through": through}),
        Some(&cutting),
        &rates,
        machine,
        Some(group),
    )?;
    let seconds = match get(&timing, "seconds").as_f64() {
        Some(s) => s,
        None => return Ok(None),
    };
    let iso = catalogue_tool_group(get(&family, "material_family"));
    let kind = if get(tool, "category").as_str() == Some("drill_bit") { "twist_drill" } else { "end_mill" };
    let life_key = format!("{}:{}", kind, iso.clone().unwrap_or_else(|| "None".to_string()));
    let life = _number(get(or(get(or(get(&context, "life"), &NONE), "minutes"), &NONE), &life_key))
        .filter(|v| *v != 0.0)
        .or_else(|| assumed_tool_life("end_mill", iso.as_deref().unwrap_or("")))
        .filter(|v| *v != 0.0)
        .unwrap_or(60.0);
    let unit_price = unit_price_of(tool)?;
    let hourly = hourly_of(&rates)?;
    let cutting_s = if truthy(get(&timing, "cutting_seconds")) { py_float(get(&timing, "cutting_seconds"))? } else { seconds };
    let wear = cutting_s / 60.0 * unit_price / life;
    if let Some(Value::Object(detail)) = detail {
        detail.insert("seconds".into(), num_f(py_round(seconds, 3)));
        detail.insert("wear_inr".into(), num_f(py_round(wear, 4)));
    }
    Ok(Some(seconds / 3600.0 * hourly + wear))
}

// py: backend/app/services/milling_catalogue.py::tap_life_minutes @ beca9acfaa5f
/// The life of a machine tap (cutting minutes) for the ISO group of the material: Setup → Costs "Tool life" row
/// `tap:<group>`, else the assumed handbook life (`milling_roughing.ASSUMED_TOOL_LIFE`).
pub fn tap_life_minutes(context: Option<&Value>, family: &Value) -> Option<f64> {
    use crate::milling_roughing::assumed_tool_life;
    let iso = catalogue_tool_group(family);
    let key = format!("tap:{}", iso.clone().unwrap_or_else(|| "None".to_string()));
    let minutes = _number(get(get(or(get(context.unwrap_or(&NONE), "life"), &NONE), "minutes"), &key));
    minutes.filter(|v| *v != 0.0).or_else(|| assumed_tool_life("tap", iso.as_deref().unwrap_or("")))
}

// py: backend/app/services/milling_catalogue.py::tap_timing @ 9755acbfdeb1
/// The time of one tapped thread of `depth` with this tap (`milling_tapping.tapping_seconds`) and the assumed
/// values it used; None when the tap has no size or pitch. Python defaults: `machine=None`, `keys=()`.
pub fn tap_timing(
    tool: &Value,
    cutting: Option<&Value>,
    depth: f64,
    group: Option<&str>,
    machine: Option<&Value>,
    keys: &[Value],
) -> ScResult<Option<Value>> {
    use crate::milling_tapping::{tap_cutting, tap_stroke, tapping_seconds};
    let (diameter, pitch) = match (_number(get(tool, "diameter_mm")).filter(|v| *v != 0.0), _number(get(tool, "pitch_mm")).filter(|v| *v != 0.0)) {
        (Some(d), Some(p)) => (d, p),
        _ => return Ok(None),
    };
    let mut all_keys = keys.to_vec();
    all_keys.push(get(tool, "assembly_id").clone());
    all_keys.push(get(tool, "tool_material").clone());
    let (cut, assumed) = tap_cutting(cutting, &all_keys, group)?;
    let empty = Value::Object(Dict::new());
    let machine = machine.filter(|m| truthy(m)).unwrap_or(&empty);
    let limits: Vec<f64> = [_number(get(machine, "maximum_spindle_speed_rpm")), _number(get(&cut, "max_rpm")), _number(get(tool, "max_rpm"))]
        .into_iter()
        .flatten()
        .filter(|v| *v != 0.0)
        .collect();
    let max_rpm = first_min(limits.iter().copied(), |v| *v);
    let timing = tapping_seconds(
        diameter,
        pitch,
        tap_stroke(diameter, depth, _number(get(tool, "lead_length_mm"))),
        py_float(get(&cut, "vc_m_min"))?,
        max_rpm,
        _number(get(machine, "max_cutting_feed_mm_min")),
        _number(get(&cut, "peck_depth_mm")),
    )?;
    let mut out = dict_of(&timing);
    let mut listed: Vec<Value> = assumed.into_iter().map(Value::String).collect();
    listed.extend(as_list(get(tool, "assumed")).iter().cloned());
    out.insert("assumed".into(), Value::Array(listed));
    Ok(Some(Value::Object(out)))
}

// py: backend/app/services/milling_catalogue.py::_tap_cost @ 3e60eaa8b4d8
/// The cost of one thread with a tap: its tapping time at the mill and operator rate and the tap wear.
pub fn _tap_cost(
    tool: &Value,
    cutting: &Value,
    rates: &Value,
    context: &Value,
    family: &Value,
    group: Option<&str>,
    depth: f64,
    timed_only: bool,
) -> ScResult<Option<f64>> {
    let unit_price = unit_price_of(tool)?;
    let machine = Some(get(context, "machine")).filter(|m| !m.is_null());
    let timing = tap_timing(tool, Some(cutting), py_max2(depth, 0.001), group, machine, &[])?;
    let minutes = tap_life_minutes(Some(context), get(family, "material_family"));
    let (timing, minutes) = match (timing, minutes.filter(|v| *v != 0.0)) {
        (Some(t), Some(m)) => (t, m),
        _ => return Ok(if timed_only { None } else { Some(unit_price) }),
    };
    let hourly = hourly_of(rates)?;
    Ok(Some(py_float(get(&timing, "seconds"))? / 60.0 * (hourly / 60.0 + unit_price / minutes)))
}

/// Cost of one helically milled thread with a real `thread_mill` cutter (cutting time + tool wear).
#[allow(clippy::too_many_arguments)]
pub fn _thread_mill_cost(
    tool: &Value,
    cutting: &Value,
    rates: &Value,
    context: &Value,
    family: &Value,
    group: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    timed_only: bool,
) -> ScResult<Option<f64>> {
    use crate::milling_roughing::assumed_tool_life;
    use crate::milling_thread_mill::{default_passes_for_group, thread_mill_cutting, thread_mill_seconds, thread_mill_values};
    let unit_price = unit_price_of(tool)?;
    let tm = match thread_mill_values(Some(tool))? {
        Some(v) => v,
        None => return Ok(if timed_only { None } else { Some(unit_price) }),
    };
    let tool_dia = match _number(get(&tm, "diameter_mm")) {
        Some(d) => d,
        None => return Ok(if timed_only { None } else { Some(unit_price) }),
    };
    let pitch = _number(get(&tm, "pitch_mm"))
        .or_else(|| _number(get(&tm, "pitch_max_mm")))
        .or_else(|| _number(get(&tm, "pitch_min_mm")))
        .unwrap_or(1.5);
    let major = hole_diameter.filter(|v| *v > tool_dia).unwrap_or(tool_dia + 1.5 * pitch);
    let flutes = get(&tm, "flutes").as_i64().unwrap_or(3).max(1);
    let teeth = get(&tm, "teeth").as_i64().unwrap_or(1).max(1) as usize;
    let keys = vec![get(tool, "assembly_id").clone(), get(tool, "tool_material").clone()];
    let (cut, _) = thread_mill_cutting(Some(cutting), &keys, group)?;
    let vc = _number(get(&cut, "vc_m_min")).unwrap_or(80.0);
    let fz = _number(get(&cut, "fz_mm")).unwrap_or(0.025);
    let machine = Some(get(context, "machine")).filter(|m| !m.is_null());
    let max_rpm = machine.and_then(|m| _number(get(m, "maximum_spindle_speed_rpm")));
    let max_feed = machine.and_then(|m| _number(get(m, "max_cutting_feed_mm_min")));
    let timing = thread_mill_seconds(
        major,
        pitch,
        py_max2(depth, 0.001),
        tool_dia,
        flutes,
        teeth,
        vc,
        fz,
        default_passes_for_group(group),
        false,
        max_rpm,
        max_feed,
    )?;
    let iso = catalogue_tool_group(get(family, "material_family"));
    let key = format!("thread_mill:{}", iso.clone().unwrap_or_else(|| "None".to_string()));
    let minutes = _number(get(get(or(get(context, "life"), &NONE), "minutes"), &key))
        .filter(|v| *v != 0.0)
        .or_else(|| assumed_tool_life("end_mill", iso.as_deref().unwrap_or("")))
        .filter(|v| *v != 0.0)
        .unwrap_or(60.0);
    let hourly = hourly_of(rates)?;
    Ok(Some(py_float(get(&timing, "seconds"))? / 60.0 * (hourly / 60.0 + unit_price / minutes)))
}

// py: backend/app/services/milling_catalogue.py::tap_cutter @ 08d388a6d03d
/// (the machine tap of a threading step, why there is none) (d2o#2056). The owned tap of the best type first, then
/// the catalogue tap of the best type by the purchase rule (`choose_purchase`). Python default: `material=None`.
pub fn tap_cutter(threads: &Value, cutters: Option<&[Value]>, material: Option<&str>) -> ScResult<(Option<Value>, Option<String>)> {
    use crate::milling_tapping::{made_thread, tap_rank, tap_refusal, thread_words};
    // A blind thread as deep as its hole is as deep as the tap goes (d2o#2061).
    let thread_items: Vec<&Value> = items_if_list(threads).iter().filter(|item| is_dict(item)).collect();
    let mut items = Vec::new();
    for item in &thread_items {
        items.push(made_thread(item, None)?);
    }
    if items.is_empty() {
        return Ok((None, None));
    }
    let taps: Vec<&Value> = cutters.unwrap_or(&[]).iter().filter(|c| get(c, "category").as_str() == Some("tap")).collect();
    let context = taps.iter().map(|c| cost_context_of(c)).find(|c| truthy(c)).cloned();
    let wanted = material.map(|m| json!(m)).unwrap_or(Value::Null);
    let family = as_list(get(context.as_ref().unwrap_or(&NONE), "materials"))
        .iter()
        .find(|grade| py_eq(get(grade, "engine_material_key"), &wanted))
        .map(|grade| get(grade, "family").clone())
        .unwrap_or(Value::Null);
    let iso = catalogue_tool_group(&family);
    let mut fitting: Vec<&Value> = Vec::new();
    let mut reasons: Vec<(i64, String)> = Vec::new();
    let through = items.iter().all(|item| crate::milling_tapping::thread_is_open_exit(item));
    for cutter in &taps {
        // The assumed depth of a thread is what this tap reaches (B6, d2o#2122 open 2: not the fixed 3 x D).
        let mut found: Option<String> = None;
        let mut made = Vec::new();
        for item in &thread_items {
            made.push(made_thread(item, Some(cutter))?);
        }
        let mut refusals = Vec::new();
        for item in &made {
            refusals.push(tap_refusal(cutter, item, iso.as_deref(), !is_catalogue(cutter))?);
        }
        found = refusals.into_iter().flatten().next();
        match found {
            None => fitting.push(cutter),
            Some(reason) if !reason.is_empty() => reasons.push((tap_rank(get(cutter, "tap_type").as_str(), through), reason)),
            Some(_) => {}
        }
    }
    if fitting.is_empty() {
        // Rigid tapping is refused or no tap fits: fall back to a compatible real thread mill
        // ONLY when one exists in the real crib (owned first; catalogue only when caller included it).
        let (tm, _) = crate::milling_thread_mill::thread_mill_cutter(threads, cutters, material)?;
        if let Some(tm) = tm {
            return Ok((Some(tm), None));
        }
        // The reason of the tap of the best type for the hole (a through hole: the spiral point tap).
        let reason = match first_min(reasons.iter(), |r| (*r).clone()) {
            Some((_, text)) => text.clone(),
            None => format!("{}: no machine tap that we have or can buy.", thread_words(&items[0])),
        };
        return Ok((None, Some(reason)));
    }
    let owned: Vec<&Value> = fitting.iter().copied().filter(|c| !is_catalogue(c)).collect();
    let mut market: Vec<&Value> = fitting.iter().copied().filter(|c| is_catalogue(c)).collect();
    let deepest = |cutter: &Value| -> ScResult<f64> {
        let mut best: Option<f64> = None;
        for thread in &thread_items {
            let item = made_thread(thread, Some(cutter))?;
            let value = _number(get(&item, "depth"))
                .filter(|v| *v != 0.0)
                .or_else(|| _number(get(&item, "hole_depth")))
                .filter(|v| *v != 0.0)
                .unwrap_or(0.0);
            best = Some(match best {
                Some(b) if !(value > b) => b,
                _ => value,
            });
        }
        best.ok_or_else(|| ScError::value_error("max() arg is an empty sequence".to_string()))
    };
    let mut owned_keyed = Vec::new();
    for cutter in &owned {
        owned_keyed.push(((tap_rank(get(cutter, "tap_type").as_str(), through), -py_round(deepest(cutter)?, 3), py_str(get(cutter, "id"))), *cutter));
    }
    let owned_choice = first_min(owned_keyed, |(k, _)| k.clone()).map(|(_, c)| c);
    if !market.is_empty() {
        let best = market.iter().map(|c| tap_rank(get(c, "tap_type").as_str(), through)).min().unwrap();
        market.retain(|c| tap_rank(get(c, "tap_type").as_str(), through) == best);
    }
    let mut depth: Option<f64> = None;
    for item in &items {
        let value = _number(get(item, "depth"))
            .filter(|v| *v != 0.0)
            .or_else(|| _number(get(item, "hole_depth")))
            .filter(|v| *v != 0.0)
            .unwrap_or(0.0);
        depth = Some(match depth {
            Some(b) if !(value > b) => b,
            _ => value,
        });
    }
    let depth = depth.unwrap_or(0.0);
    let depth_or_one = if depth != 0.0 { depth } else { 1.0 };
    // A catalogue tap that reaches the standard depth is preferred to a shorter one; then the lower cost.
    let mut market_keyed = Vec::new();
    for cutter in &market {
        let cost = cutter_cost(cutter, material, depth_or_one, None, None, false)?.unwrap_or(0.0);
        market_keyed.push(((-py_round(deepest(cutter)?, 3), cost, py_str(get(cutter, "id"))), *cutter));
    }
    let bought = first_min(market_keyed, |(k, _)| k.clone()).map(|(_, c)| c);
    let chosen = choose_purchase(owned_choice, bought, context.as_ref(), material, depth_or_one, None, items.len() as f64)?;
    Ok((chosen.cloned(), None))
}

// py: backend/app/services/milling_catalogue.py::best_cutter @ d048aeed21d2
// py-suspect-ok: the body is best_cutter_refs below (a13, PT-004132 profile).
/// The owned cutter (the largest, or the smallest), else the catalogue cutter of the lowest cost; the purchase rule
/// can choose a catalogue cutter over an owned one (`choose_purchase`). `rule`: a rule of this caller in place of
/// the rule of the planning cutters. Python defaults: `material=None`, `depth=1`, `hole_diameter=None`,
/// `prefer_largest=True`, `units=1`, `rule=None`.
pub fn best_cutter(
    cutters: &[Value],
    material: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    prefer_largest: bool,
    units: f64,
    rule: Option<&str>,
) -> ScResult<Option<Value>> {
    let cutters: Vec<&Value> = cutters.iter().collect();
    Ok(best_cutter_refs(&cutters, material, depth, hole_diameter, prefer_largest, units, rule)?.cloned())
}

/// Stub-first / stiffness-first tie-break key for owned tools of equal diameter:
/// prefer non-long-neck (stub/standard) over relieved long-neck, then shorter reach/flute.
fn owned_stub_key(tool: &Value, dia: f64, prefer_largest: bool) -> (i64, u8, PyFloat, PyFloat) {
    let dia_key = (dia * 100.0).round() as i64;
    let primary = if prefer_largest { -dia_key } else { dia_key };
    let long_neck = u8::from(crate::milling_hole_methods::cutter_has_relieved_neck(tool));
    let flute = cutter_flute(tool).unwrap_or(dia * 2.5);
    let reach = _number(get(tool, "reach_mm"))
        .or_else(|| _number(get(tool, "stickout_mm")))
        .unwrap_or(flute)
        .max(flute);
    (primary, long_neck, PyFloat(reach), PyFloat(flute))
}

/// Stub-first stiffness ranking for Tier-2 catalogue tools when no cost-book timing context is
/// attached (standalone `design2cnc` / `MathematicalProgram::tool`):
/// - For end mills / ball mills / chamfer mills:
///   1. Non-long-neck standard/stub (`L/D <= 3.1`) first (never causes `CNC-M14` chatter on shallow cuts)
///   2. Non-long-neck long-flute (`L/D > 3.1`) second
///   3. Relieved long-neck third, ordered by lowest `L/D` bucket (`3D < 4D < 5D < 6D < 8D < 10D`)
///   4. Largest fitting diameter (when `prefer_largest`, else smallest), then shortest reach
/// - For drills: shortest sufficient `L/D` stiffness band first, then carbide/indexable before HSS-Co,
///   then shortest reach.
fn market_stub_key(tool: &Value, prefer_largest: bool) -> (u8, i64, PyFloat, PyFloat, String) {
    let dia = _number(get(tool, "diameter_mm")).unwrap_or(1.0).max(1e-6);
    let flute = cutter_flute(tool).unwrap_or(dia * 2.5);
    let reach = _number(get(tool, "reach_mm"))
        .or_else(|| _number(get(tool, "stickout_mm")))
        .unwrap_or(flute)
        .max(flute);
    let ld = reach / dia;
    let id = py_str(get(tool, "id"));
    if crate::milling_hole_methods::canonical_category(tool) == Some("drill_bit") {
        let ld_band: u8 = if ld <= 3.6 {
            0
        } else if ld <= 5.6 {
            1
        } else if ld <= 9.0 {
            2
        } else {
            3
        };
        let mat = get_str(tool, "tool_material").unwrap_or("").to_ascii_lowercase();
        let mat_rank: i64 = if mat.contains("indexable") {
            0
        } else if mat.contains("carbide") {
            1
        } else if mat.contains("hss_co") || mat.contains("hss-co") {
            2
        } else {
            3
        };
        return (ld_band, mat_rank, PyFloat(reach), PyFloat(unit_price_of(tool).unwrap_or(0.0)), id);
    }
    let is_long_neck = crate::milling_hole_methods::cutter_has_relieved_neck(tool);
    let (tier, ld_bucket): (u8, i64) = if !is_long_neck && ld <= 3.1 {
        (0, 0)
    } else if !is_long_neck {
        (1, 0)
    } else {
        (2, (ld * 2.0).round() as i64)
    };
    let dia_rank = if prefer_largest { -dia } else { dia };
    (tier, ld_bucket, PyFloat(dia_rank), PyFloat(reach), id)
}

/// `best_cutter` on a borrowed cutter list; the chosen cutter is one of the list. A catalogue cutter holds the whole
/// cost context (about 0.2 MB), so a copy of a cutter list costs much time; Python shares the dicts.
pub fn best_cutter_refs<'a>(
    cutters: &[&'a Value],
    material: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    prefer_largest: bool,
    units: f64,
    rule: Option<&str>,
) -> ScResult<Option<&'a Value>> {
    let owned: Vec<&'a Value> = cutters.iter().copied().filter(|t| !is_catalogue(t)).collect();
    let market: Vec<&'a Value> = cutters.iter().copied().filter(|t| is_catalogue(t)).collect();
    let mut owned_keyed = Vec::new();
    for tool in &owned {
        let dia = py_float(get(tool, "diameter_mm"))?;
        owned_keyed.push((owned_stub_key(tool, dia, prefer_largest), *tool));
    }
    let owned_choice = first_min(owned_keyed, |(k, _)| *k).map(|(_, t)| t);
    let found = market.iter().map(|t| cost_context_of(t)).find(|c| truthy(c));
    let has_timed_context = found.is_some();
    let bought = if has_timed_context {
        let mut market_keyed = Vec::new();
        for tool in &market {
            let cost = cutter_cost(tool, material, depth, hole_diameter, None, false)?.unwrap_or(0.0);
            market_keyed.push(((cost, py_str(get(tool, "id"))), *tool));
        }
        first_min(market_keyed, |(k, _)| k.clone()).map(|(_, t)| t)
    } else {
        let mut market_keyed = Vec::new();
        for tool in &market {
            market_keyed.push((market_stub_key(tool, prefer_largest), *tool));
        }
        first_min(market_keyed, |(k, _)| k.clone()).map(|(_, t)| t)
    };
    let ruled: Option<Value> = rule.map(|rule| {
        let mut next = found.filter(|c| truthy(c)).map(dict_of).unwrap_or_default();
        next.insert("purchase_rule".into(), json!(rule));
        Value::Object(next)
    });
    let context = if ruled.is_some() { ruled.as_ref() } else { found };
    choose_purchase(owned_choice, bought, context, material, depth, hole_diameter, units)
}

/// Standard chamfer mill / spot drill included angles (degrees) supported by the catalogue.
pub const STANDARD_CHAMFER_ANGLES_DEG: [f64; 3] = [60.0, 90.0, 120.0];

/// Maximum included-angle difference (deg) for a small near-standard chamfer/countersink to
/// match a standard chamfer mill when its radial and axial geometric deviation are within tolerance.
pub const CHAMFER_NEAR_ANGLE_MAX_DELTA_DEG: f64 = 5.0;

/// Maximum radial/axial geometric deviation (mm) allowed when matching a small near-standard
/// chamfer/countersink to a standard chamfer mill (e.g. a 0.3 mm chamfer at 88.12° vs 90° has
/// ~0.01 mm deviation).
pub const CHAMFER_NEAR_ANGLE_MAX_DEV_MM: f64 = 0.05;

/// Compute the axial depth (mm) of a countersink item from its explicit `depth` or cone geometry.
pub fn countersink_depth_mm(item: &Value, angle_deg: f64) -> Option<f64> {
    if let Some(d) = _number(get(item, "depth")).filter(|v| v.is_finite() && *v > 0.0) {
        return Some(d);
    }
    let major = _number(get(item, "countersink_diameter"))
        .or_else(|| _number(get(item, "major_diameter")))?;
    let minor = _number(get(item, "diameter"))?;
    if major > minor && 0.0 < angle_deg && angle_deg < 180.0 {
        let tan_half = (angle_deg / 2.0).to_radians().tan();
        if tan_half > 1e-9 {
            return Some((major - minor) / 2.0 / tan_half);
        }
    }
    None
}

/// Whether a countersink with included angle `angle_deg` and optional axial depth `depth_mm`
/// can be cut cleanly by a chamfer mill with included angle `tool_angle_deg`.
///
/// - Exact/tight match: `|tool_angle_deg - angle_deg| <= 0.5°` (regardless of depth).
/// - Small near-standard chamfer match: `|tool_angle_deg - angle_deg| <= 5.0°` AND known positive
///   `depth_mm` whose radial AND axial deviation from the tool cone are both `<= 0.05 mm`:
///     - radial deviation: `depth * |tan(angle/2) - tan(tool_angle/2)|`
///     - axial deviation:  `radial_dev / tan(tool_angle/2)`
pub fn countersink_angle_matches(angle_deg: f64, depth_mm: Option<f64>, tool_angle_deg: f64) -> bool {
    if !(0.0 < angle_deg && angle_deg < 180.0 && 0.0 < tool_angle_deg && tool_angle_deg < 180.0) {
        return false;
    }
    let delta = (tool_angle_deg - angle_deg).abs();
    if delta <= 0.5 + 1e-9 {
        return true;
    }
    if delta > CHAMFER_NEAR_ANGLE_MAX_DELTA_DEG + 1e-9 {
        return false;
    }
    let Some(depth) = depth_mm.filter(|d| d.is_finite() && *d > 0.0) else {
        return false;
    };
    let tan_csk = (angle_deg / 2.0).to_radians().tan();
    let tan_tool = (tool_angle_deg / 2.0).to_radians().tan();
    if tan_tool <= 1e-9 {
        return false;
    }
    let radial_dev = depth * (tan_csk - tan_tool).abs();
    let axial_dev = radial_dev / tan_tool;
    radial_dev.max(axial_dev) <= CHAMFER_NEAR_ANGLE_MAX_DEV_MM + 1e-9
}

/// Canonical grouping angle for a countersink item: snaps small near-standard chamfers to the
/// closest standard chamfer mill angle (60°/90°/120°) when `countersink_angle_matches` passes,
/// otherwise keeps the item's rounded angle so genuinely non-standard cones never merge into a
/// standard chamfer batch.
pub fn canonical_countersink_angle(item: &Value) -> f64 {
    let raw = or_num(_number(get(item, "countersink_angle")), Some(90.0)).unwrap();
    let depth = countersink_depth_mm(item, raw);
    let mut best: Option<(f64, f64)> = None;
    for &std_angle in &STANDARD_CHAMFER_ANGLES_DEG {
        if countersink_angle_matches(raw, depth, std_angle) {
            let delta = (std_angle - raw).abs();
            if best.map_or(true, |(d, _)| delta < d) {
                best = Some((delta, std_angle));
            }
        }
    }
    best.map(|(_, a)| a).unwrap_or_else(|| py_round(raw, 1))
}

// py: backend/app/services/milling_catalogue.py::countersink_cutter @ 3c856444c318
/// The chamfer mill of a countersink step (#1323): its body covers the largest countersink, its tip fits the smallest
/// hole, and its angle matches every countersink in the batch (either exact within 0.5° or a small near-standard
/// chamfer within 5° and <= 0.05 mm radial/axial deviation). Owned first, then the catalogue mill of the lowest cost
/// (`best_cutter`); None when no mill fits. Python default: `material=None`.
pub fn countersink_cutter(countersinks: &Value, cutters: Option<&[Value]>, material: Option<&str>) -> ScResult<Option<Value>> {
    let items: Vec<&Value> = items_if_list(countersinks).iter().filter(|item| is_dict(item)).collect();
    if items.is_empty() {
        return Ok(None);
    }
    let fnum = |item: &Value, key: &str| -> ScResult<f64> { py_float(or(get(item, key), &json!(0.0))) };
    let mut item_angles: Vec<(f64, Option<f64>)> = Vec::with_capacity(items.len());
    let mut canonical_angles: Vec<f64> = Vec::new();
    let mut widest: Option<f64> = None;
    let mut narrowest: Option<f64> = None;
    let mut depth: Option<f64> = None;
    for item in &items {
        let a = py_round(py_float(or(get(item, "countersink_angle"), &json!(90.0)))?, 3);
        let item_depth = countersink_depth_mm(item, a);
        item_angles.push((a, item_depth));
        let canon = canonical_countersink_angle(item);
        if !canonical_angles.iter().any(|x| (*x - canon).abs() <= 1e-6) {
            canonical_angles.push(canon);
        }
        let w = fnum(item, "countersink_diameter")?;
        widest = Some(match widest {
            Some(b) if !(w > b) => b,
            _ => w,
        });
        let n = fnum(item, "diameter")?;
        narrowest = Some(match narrowest {
            Some(b) if !(n < b) => b,
            _ => n,
        });
        let d = item_depth.unwrap_or_else(|| {
            if 0.0 < a && a < 180.0 {
                (w - n) / 2.0 / (a / 2.0).to_radians().tan()
            } else {
                0.0
            }
        });
        depth = Some(match depth {
            Some(b) if !(d > b) => b,
            _ => d,
        });
    }
    let (widest, narrowest, depth) = (widest.unwrap(), narrowest.unwrap(), depth.unwrap());
    let fallback_angle = canonical_angles[0];
    let cone_angle = |cutter: &Value| -> Option<f64> {
        // The angle of the cone: an assembly records tip_angle_deg, a catalogue candidate angle_deg or point_angle_deg.
        ["tip_angle_deg", "angle_deg", "point_angle_deg"].iter().find_map(|key| _number(get(cutter, key)).filter(|v| *v != 0.0))
    };
    let mut mills: Vec<&Value> = Vec::new();
    for cutter in cutters.unwrap_or(&[]) {
        let angle_ok = match cone_angle(cutter) {
            Some(tool_angle) => item_angles
                .iter()
                .all(|&(a, d)| countersink_angle_matches(a, d, tool_angle)),
            None => canonical_angles.len() == 1,
        };
        if get(cutter, "category").as_str() == Some("chamfer_mill")
            && fnum(cutter, "tip_diameter_mm")? <= narrowest + 1e-6
            && angle_ok
        {
            mills.push(cutter);
        }
    }
    let mut fitting: Vec<Value> = Vec::new();
    for cutter in &mills {
        if fnum(cutter, "diameter_mm")? >= widest - 1e-6
            && _number(or(get(cutter, "flute_mm"), get(cutter, "reach_mm"))).filter(|v| *v != 0.0).unwrap_or(0.0) >= depth - 1e-6
        {
            fitting.push((*cutter).clone());
        }
    }
    if fitting.is_empty() {
        // A countersink wider than every chamfer mill (d2o#1706): a circular path cuts it in levels of the mill's cone
        // height. The tip goes down to the hole edge: the reach covers the depth.
        for cutter in &mills {
            let reach = _number(get(cutter, "reach_mm"))
                .filter(|v| *v != 0.0)
                .or_else(|| _number(get(cutter, "flute_mm")))
                .filter(|v| *v != 0.0)
                .unwrap_or(0.0);
            let eff_angle = cone_angle(cutter).unwrap_or(fallback_angle);
            if reach >= depth - 1e-6 && chamfer_height(cutter, eff_angle)? > 0.0 {
                let mut next = dict_of(cutter);
                next.insert("path".into(), json!(CIRCULAR_PATH));
                fitting.push(Value::Object(next));
            }
        }
    }
    best_cutter(&fitting, material, py_max2(depth, 0.001), None, false, 1.0, None)
}

/// A chamfer mill on a circular path around the hole (d2o#1706).
pub const CIRCULAR_PATH: &str = "circular";

// py: backend/app/services/milling_catalogue.py::chamfer_height @ 01c7072926dc
/// The height of the cutting cone of a chamfer mill: from its tip to its body diameter.
pub fn chamfer_height(cutter: &Value, angle: f64) -> ScResult<f64> {
    let diameter = py_float(or(get(cutter, "diameter_mm"), &json!(0.0)))?;
    let tip = py_float(or(get(cutter, "tip_diameter_mm"), &json!(0.0)))?;
    Ok(if 0.0 < angle && angle < 180.0 { py_max2((diameter - tip) / 2.0 / (angle / 2.0).to_radians().tan(), 0.0) } else { 0.0 })
}

// py: backend/app/services/milling_catalogue.py::selected_purchases @ 92ecba2f27a5
pub fn selected_purchases(tools: &[Value]) -> Vec<Value> {
    let mut purchases: IndexMap<String, Value> = IndexMap::new();
    for tool in tools {
        for item in as_list(get(tool, "purchase_tools")) {
            purchases.entry(py_repr(get(item, "catalogue_id"))).or_insert_with(|| item.clone());
        }
    }
    purchases.into_values().collect()
}

// py: backend/app/services/milling_catalogue.py::plan_cutters @ 94580270a866
/// Tool evidence for estimate pricing. A complete program replaces it with its actual tools. `operations`: the
/// plan operations as dicts (`MachiningGeometryOperation.to_dict`). `rule`: the purchase rule of the end mill of each
/// pocket, profile and face step (`best_cutter`). Python defaults: `stock=None`, `rule=None`.
pub fn plan_cutters(operations: &[Value], cutters: Option<&[Value]>, stock: Option<&Value>, rule: Option<&str>) -> ScResult<Vec<Value>> {
    let mut selected: Vec<Value> = Vec::new();
    for operation in operations {
        let params = or(get(operation, "params"), &NONE);
        for hole in items_if_list(get(params, "holes")).iter().filter(|h| is_dict(h)) {
            selected.push(get(hole, "tool").clone());
            selected.push(get(hole, "floor_tool").clone());
        }
        if truthy(get(params, "tool")) {
            selected.push(get(params, "tool").clone());
        }
        let operation_type = get(operation, "operation_type").as_str().unwrap_or("");
        if !["profile_pocket_exact", "pocket", "finish_envelope", "face_mill"].contains(&operation_type) {
            continue;
        }
        let outside = operation_type == "finish_envelope";
        let fallback = if outside { get(stock.unwrap_or(&NONE), "height").clone() } else { json!(0) };
        let depth = py_float(or(or(get(params, "depth"), &fallback), &json!(0)))?;
        let mut maximum = _number(get(params, "max_tool_diameter"));
        if maximum.is_none() && !outside && is_dict(get(params, "profile")) {
            // The shapely region of the corners module (`milling_corners.profile_region`).
            let region = crate::milling_corners::profile_region(get(params, "profile"), None, None)?;
            if let Some(region) = region {
                if !region.is_empty()? {
                    let (x0, y0, x1, y1) = region.bounds()?;
                    maximum = Some(py_min2(x1 - x0, y1 - y0) * 0.8);
                }
            }
        }
        if maximum.is_none() && !outside && truthy(get(params, "width")) && truthy(get(params, "length")) {
            maximum = Some(py_min2(py_float(get(params, "width"))?, py_float(get(params, "length"))?) * 0.8);
        }
        let mut fitting: Vec<&Value> = Vec::new();
        for tool in cutters.unwrap_or(&[]) {
            if get(tool, "category").as_str() != Some("end_mill") {
                continue;
            }
            let d = py_float(get(tool, "diameter_mm"))?;
            if maximum.map_or(false, |m| m != 0.0 && !(d <= m)) {
                continue;
            }
            if operation_type == "face_mill" && !(d >= 10.0) {
                continue;
            }
            if cutter_flute(tool).map_or(true, |f| f >= depth) {
                fitting.push(tool);
            }
        }
        let material = fitting.iter().map(|t| get(t, "selected_material")).find(|m| truthy(m)).and_then(|m| m.as_str()).map(str::to_string);
        let depth_or_one = if depth != 0.0 { depth } else { 1.0 };
        let chosen = best_cutter_refs(&fitting, material.as_deref(), depth_or_one, None, true, 1.0, rule)?;
        if let Some(chosen) = chosen.filter(|c| truthy(c)) {
            selected.push(chosen.clone());
        }
        let corner = _number(or(get(params, "corner_radius"), get(params, "corner_radius_mm")));
        if let (Some(corner), Some(chosen)) = (corner.filter(|v| *v != 0.0), chosen.filter(|c| truthy(c))) {
            if py_float(get(chosen, "diameter_mm"))? > corner * 2.0 {
                let mut small: Vec<&Value> = Vec::new();
                for tool in fitting.iter().copied() {
                    if py_float(get(tool, "diameter_mm"))? <= corner * 2.0 {
                        small.push(tool);
                    }
                }
                let finish = best_cutter_refs(&small, get(chosen, "selected_material").as_str(), depth_or_one, None, true, 1.0, rule)?;
                if let Some(finish) = finish.filter(|f| truthy(f)) {
                    selected.push(finish.clone());
                }
            }
        }
    }
    Ok(selected.into_iter().filter(|tool| truthy(tool)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn best_cutter_prefers_stub_and_standard_over_long_neck_for_shallow_cuts() {
        let tools = vec![
            json!({
                "id": "cat_ln_4_6d", "category": "end_mill", "diameter_mm": 4.0,
                "flute_mm": 6.0, "reach_mm": 24.0, "neck_diameter_mm": 3.68, "neck_length_mm": 24.0,
                "source": "catalogue", "owned": false, "price_inr": 400.0
            }),
            json!({
                "id": "cat_ln_12_6d", "category": "end_mill", "diameter_mm": 12.0,
                "flute_mm": 18.0, "reach_mm": 72.0, "neck_diameter_mm": 11.04, "neck_length_mm": 72.0,
                "source": "catalogue", "owned": false, "price_inr": 3500.0
            }),
            json!({
                "id": "cat_long_12", "category": "end_mill", "diameter_mm": 12.0,
                "flute_mm": 48.0, "reach_mm": 48.0,
                "source": "catalogue", "owned": false, "price_inr": 2500.0
            }),
            json!({
                "id": "cat_std_12", "category": "end_mill", "diameter_mm": 12.0,
                "flute_mm": 30.0, "reach_mm": 30.0,
                "source": "catalogue", "owned": false, "price_inr": 1600.0
            }),
        ];
        let chosen = best_cutter(&tools, None, 15.0, None, true, 1.0, None).unwrap().unwrap();
        assert_eq!(get_str(&chosen, "id"), Some("cat_std_12"));
    }

    #[test]
    fn best_cutter_prefers_lowest_ld_stiffest_long_neck_for_deep_cuts() {
        let tools = vec![
            json!({
                "id": "cat_ln_8_8d", "category": "end_mill", "diameter_mm": 8.0,
                "flute_mm": 12.0, "reach_mm": 64.0, "neck_diameter_mm": 7.36, "neck_length_mm": 64.0,
                "source": "catalogue", "owned": false, "price_inr": 2400.0
            }),
            json!({
                "id": "cat_ln_10_8d", "category": "end_mill", "diameter_mm": 10.0,
                "flute_mm": 15.0, "reach_mm": 80.0, "neck_diameter_mm": 9.2, "neck_length_mm": 80.0,
                "source": "catalogue", "owned": false, "price_inr": 3400.0
            }),
            json!({
                "id": "cat_ln_12_6d", "category": "end_mill", "diameter_mm": 12.0,
                "flute_mm": 18.0, "reach_mm": 72.0, "neck_diameter_mm": 11.04, "neck_length_mm": 72.0,
                "source": "catalogue", "owned": false, "price_inr": 3800.0
            }),
            json!({
                "id": "cat_ln_12_8d", "category": "end_mill", "diameter_mm": 12.0,
                "flute_mm": 18.0, "reach_mm": 96.0, "neck_diameter_mm": 11.04, "neck_length_mm": 96.0,
                "source": "catalogue", "owned": false, "price_inr": 4600.0
            }),
        ];
        let chosen = best_cutter(&tools, None, 60.0, None, true, 1.0, None).unwrap().unwrap();
        assert_eq!(get_str(&chosen, "id"), Some("cat_ln_12_6d"));
    }

    #[test]
    fn best_cutter_owned_ties_break_stub_first() {
        let tools = vec![
            json!({
                "id": "rough_12_long", "category": "end_mill", "diameter_mm": 12.0,
                "flute_mm": 44.0, "reach_mm": 65.0, "neck_diameter_mm": 11.4, "neck_length_mm": 65.0,
                "source": "owned", "owned": true
            }),
            json!({
                "id": "rough_12_std", "category": "end_mill", "diameter_mm": 12.0,
                "flute_mm": 32.0, "reach_mm": 45.0,
                "source": "owned", "owned": true
            }),
        ];
        let chosen = best_cutter(&tools, None, 20.0, None, true, 1.0, None).unwrap().unwrap();
        assert_eq!(get_str(&chosen, "id"), Some("rough_12_std"));
    }

    #[test]
    fn near_standard_small_chamfers_match_90_deg_chamfer_mill_including_mixed_batch() {
        // Real CAD hole entry chamfers (PT-014924/25/26): 88.122° at 0.30 mm depth and
        // 88.865° at 0.50 mm depth (~0.01 mm radial/axial deviation from 90°).
        assert!(countersink_angle_matches(88.122, Some(0.30), 90.0));
        assert!(countersink_angle_matches(88.865, Some(0.50), 90.0));
        assert!(countersink_angle_matches(90.0, None, 90.0));
        assert!(countersink_angle_matches(89.6, None, 90.0));

        let csk_small = json!({
            "diameter": 4.0,
            "countersink_diameter": 4.580645,
            "depth": 0.30,
            "countersink_angle": 88.122
        });
        let csk_large = json!({
            "diameter": 10.5,
            "countersink_diameter": 11.4804,
            "depth": 0.50,
            "countersink_angle": 88.865
        });
        assert_eq!(canonical_countersink_angle(&csk_small), 90.0);
        assert_eq!(canonical_countersink_angle(&csk_large), 90.0);

        let cutters = vec![
            json!({
                "id": "cm-12-90",
                "category": "chamfer_mill",
                "diameter_mm": 12.0,
                "tip_diameter_mm": 2.0,
                "tip_angle_deg": 90.0,
                "flute_mm": 8.0,
                "reach_mm": 25.0,
                "source": "owned",
                "owned": true
            }),
            json!({
                "id": "cm-12-60",
                "category": "chamfer_mill",
                "diameter_mm": 12.0,
                "tip_diameter_mm": 2.0,
                "tip_angle_deg": 60.0,
                "flute_mm": 8.0,
                "reach_mm": 25.0,
                "source": "owned",
                "owned": true
            }),
        ];
        // Individual and mixed-angle batch (88.122° + 88.865°) all match the single 90° chamfer mill.
        let one_small = countersink_cutter(&json!([csk_small.clone()]), Some(&cutters), None).unwrap();
        assert_eq!(one_small.as_ref().and_then(|c| get_str(c, "id")), Some("cm-12-90"));
        let one_large = countersink_cutter(&json!([csk_large.clone()]), Some(&cutters), None).unwrap();
        assert_eq!(one_large.as_ref().and_then(|c| get_str(c, "id")), Some("cm-12-90"));
        let mixed = countersink_cutter(&json!([csk_small, csk_large]), Some(&cutters), None).unwrap();
        assert_eq!(mixed.as_ref().and_then(|c| get_str(c, "id")), Some("cm-12-90"));

        // Depth inferred from diameters when explicit `depth` is omitted (probe calls in build.rs / face_check.rs).
        let probe_no_depth = json!([{
            "diameter": 10.5,
            "countersink_diameter": 11.4804,
            "countersink_angle": 88.865
        }]);
        let matched = countersink_cutter(&probe_no_depth, Some(&cutters), None).unwrap();
        assert_eq!(matched.as_ref().and_then(|c| get_str(c, "id")), Some("cm-12-90"));
    }

    #[test]
    fn non_standard_and_deep_countersinks_do_not_falsely_snap() {
        // True non-standard cavity cone (PT-013367: 73.74°), imperial 82° countersink, and
        // large/deep 85° countersink (2.0 mm deep -> ~0.167 mm radial deviation > 0.05 mm).
        assert!(!countersink_angle_matches(73.74, Some(0.30), 90.0));
        assert!(!countersink_angle_matches(73.74, Some(0.30), 60.0));
        assert!(!countersink_angle_matches(82.0, Some(0.30), 90.0));
        assert!(!countersink_angle_matches(85.0, Some(2.0), 90.0));
        assert!(!countersink_angle_matches(85.0, Some(1.0), 90.0));
        // Unknown depth must not relax beyond the 0.5° tight match.
        assert!(!countersink_angle_matches(88.122, None, 90.0));

        let non_std_73 = json!({
            "diameter": 11.549,
            "countersink_diameter": 12.468,
            "countersink_angle": 73.74
        });
        let deep_85 = json!({
            "diameter": 6.0,
            "countersink_diameter": 9.665,
            "depth": 2.0,
            "countersink_angle": 85.0
        });
        assert_eq!(canonical_countersink_angle(&non_std_73), 73.7);
        assert_eq!(canonical_countersink_angle(&deep_85), 85.0);

        let cutters = vec![
            json!({
                "id": "cm-16-90",
                "category": "chamfer_mill",
                "diameter_mm": 16.0,
                "tip_diameter_mm": 2.0,
                "tip_angle_deg": 90.0,
                "flute_mm": 10.0,
                "reach_mm": 30.0,
                "source": "owned",
                "owned": true
            }),
            json!({
                "id": "cm-16-60",
                "category": "chamfer_mill",
                "diameter_mm": 16.0,
                "tip_diameter_mm": 2.0,
                "tip_angle_deg": 60.0,
                "flute_mm": 10.0,
                "reach_mm": 30.0,
                "source": "owned",
                "owned": true
            }),
        ];
        assert!(countersink_cutter(&json!([non_std_73]), Some(&cutters), None).unwrap().is_none());
        assert!(countersink_cutter(&json!([deep_85]), Some(&cutters), None).unwrap().is_none());
        // Incompatible mixed standard angles (60° + 90°) must still return None.
        let mixed_60_90 = json!([
            {"diameter": 4.0, "countersink_diameter": 6.0, "countersink_angle": 60.0},
            {"diameter": 4.0, "countersink_diameter": 6.0, "countersink_angle": 90.0}
        ]);
        assert!(countersink_cutter(&mixed_60_90, Some(&cutters), None).unwrap().is_none());
    }
}
