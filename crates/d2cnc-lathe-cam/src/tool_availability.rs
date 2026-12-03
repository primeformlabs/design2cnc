//! Tool availability tiers for lathe CAM v1 (primeformlabs/d2o#194, issue A).

use std::collections::{BTreeSet, HashSet};
use std::f64::consts::PI;

use sc_py::{py_sorted_by_key, IndexMap, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::finite_f64;
use crate::cutting_data::lookup_cutting_data;
use crate::procurable_tools::tool_rows_by_id_arc;
use crate::tool_inventory::{holder_items_for, insert_items_for, parse_inventory};

pub const CAPABILITY: &str = "tool_availability_v1";
pub const NOT_AVAILABLE: &str = "not_available";
pub const SOURCE: &str = "d2o_not_available";
// Public blocker codes that another tool can remove.
pub const TOOL_BLOCKERS: &[&str] = &[
    "tool_missing_for_feature",
    "bore_too_small_for_tools",
    "profile_corner_tool_unavailable",
];
pub const OWNED: i64 = 1;
pub const NOT_AVAILABLE_TIER: i64 = 2;
pub const CATALOGUE: i64 = 3;

// The milling hand-off of a part with milled features is in every tier's result; it is not a stop that a tool removes,
// so it does not keep a tool blocker from the next tier (L1-524, step-classifier#164).
pub const HANDOFF_BLOCKERS: &[&str] = &["milling_handoff_pending"];

// A cut slice that the engine chose because no blade of the tier parted off the bar: a stop of the slice route
// (its setup-2 holding, a slice the engine does not plan, its setup-1 target) is one that a longer catalogue
// blade removes (the bar route, step-classifier#171, L1-105; d2o#151: the stops of the EXV-2 tool parts).
pub const SLICE_BLOCKER_REASONS: &[&str] = &[
    "second_setup_grip_too_short",
    "second_setup_no_grip_surface",
    "second_setup_grip_diameter_out_of_range",
    "second_setup_grip_on_thread",
    "second_setup_grip_insufficient",
    "sawn_slice_unsupported",
    "sawn_slice_grip_diameter_out_of_range",
    "sawn_slice_target_failed",
    // No cut-off machine cuts the slice (sawn_blank.choose_saw): the bar route needs none.
    "saw_missing",
    "saw_values_missing",
    "saw_fuel_gas_unknown",
    "saw_material_not_cut",
    "bar_too_large_for_saw",
    "bar_beyond_speed_table",
];

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_i64_strict(v: Option<&Value>) -> Option<i64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
}

// py: lathe_cam/tool_availability.py::tier_rank @ b05d8e430e83
pub fn tier_rank(item: Option<&JsonMap<String, Value>>) -> i64 {
    item.and_then(|m| val_i64_strict(m.get("tool_tier")))
        .unwrap_or(0)
}

// py: lathe_cam/tool_availability.py::purchase_cost @ 1cc8d50376a4
pub fn purchase_cost(item: Option<&JsonMap<String, Value>>) -> f64 {
    let Some(item) = item else {
        return 0.0;
    };
    let row = match item.get("procurement") {
        Some(Value::Object(m)) if !m.is_empty() => m,
        _ => item,
    };
    if row.get("stocked").and_then(Value::as_bool) != Some(false) {
        return 0.0;
    }
    val_f64(row.get("price_inr")).unwrap_or(f64::INFINITY)
}

// py: lathe_cam/tool_availability.py::cutting_minutes @ 5f0fa4f5a4ae
pub fn cutting_minutes(
    tool: Option<&JsonMap<String, Value>>,
    row: Option<&JsonMap<String, Value>>,
    material: &Value,
    role: &str,
    length_mm: f64,
    diameter_mm: f64,
) -> Option<f64> {
    let empty = JsonMap::new();
    let eff_row = match row {
        Some(r) if !r.is_empty() => r,
        _ => tool
            .and_then(|t| t.get("procurement"))
            .and_then(Value::as_object)
            .filter(|m| !m.is_empty())
            .unwrap_or(&empty),
    };
    if !(finite_f64(length_mm) && length_mm > 0.0 && finite_f64(diameter_mm) && diameter_mm > 0.0) {
        return None;
    }
    let substrate = eff_row
        .get("substrate")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("carbide");
    let data = lookup_cutting_data(material, role, substrate).ok()?;
    let mid_val = |v: Option<&Value>| -> Option<f64> {
        let v = v?;
        if let Some(arr) = v.as_array() {
            let nums: Vec<f64> = arr.iter().filter_map(|x| val_f64(Some(x))).collect();
            if nums.len() == arr.len() && !nums.is_empty() {
                return Some(nums.iter().sum::<f64>() / 2.0);
            }
            return None;
        }
        val_f64(Some(v))
    };
    let vc = mid_val(data.get("vc_m_min"))?;
    let feed = mid_val(data.get("feed_mm_rev"))?;
    if !(finite_f64(vc) && vc > 0.0 && finite_f64(feed) && feed > 0.0) {
        return None;
    }
    Some(length_mm / (feed * 1000.0 * vc / (PI * diameter_mm)))
}

// py: lathe_cam/tool_availability.py::job_cost @ 44440e300922
#[allow(clippy::too_many_arguments)]
pub fn job_cost(
    tool: Option<&JsonMap<String, Value>>,
    row: Option<&JsonMap<String, Value>>,
    machine: Option<&JsonMap<String, Value>>,
    material: &Value,
    role: &str,
    length_mm: f64,
    diameter_mm: f64,
) -> (f64, f64) {
    let minutes =
        cutting_minutes(tool, row, material, role, length_mm, diameter_mm).unwrap_or(f64::INFINITY);
    let cost = machine
        .and_then(|m| m.get("job_cost"))
        .and_then(Value::as_object);
    let rate = cost.and_then(|c| val_f64(c.get("rate_inr_min")));
    let quantity = cost
        .and_then(|c| val_f64(c.get("quantity")))
        .filter(|&q| q != 0.0)
        .unwrap_or(1.0);
    if let Some(r) = rate.filter(|&r| r > 0.0) {
        return (purchase_cost(tool) + quantity * minutes * r, minutes);
    }
    (purchase_cost(tool), minutes)
}

// py: lathe_cam/tool_availability.py::job_cost_inputs @ 48a70c36025a
pub fn job_cost_inputs(request: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let options = request.get("options").and_then(Value::as_object);
    let rate = options
        .and_then(|o| val_f64(o.get("machine_rate_inr_per_hour")))
        .filter(|&r| r > 0.0);
    let quantity = val_i64_strict(request.get("quantity"))
        .filter(|&q| q >= 1)
        .unwrap_or(1);
    let mut out = JsonMap::new();
    out.insert(
        "rate_inr_min".to_string(),
        match rate {
            None => Value::Null,
            Some(r) => serde_json::json!(r / 60.0),
        },
    );
    out.insert("quantity".to_string(), serde_json::json!(quantity));
    out
}

// py: lathe_cam/tool_availability.py::requested @ 489dbe3035eb
pub fn requested(request: &JsonMap<String, Value>) -> bool {
    let has_not_avail = request
        .get("tooling")
        .and_then(Value::as_object)
        .is_some_and(|t| t.contains_key("not_available"));
    let has_fallback = request
        .get("options")
        .and_then(Value::as_object)
        .is_some_and(|o| o.contains_key("tool_fallback"));
    has_not_avail || has_fallback
}

// py: lathe_cam/tool_availability.py::catalogue_allowed @ 430df2b7fda9
pub fn catalogue_allowed(request: &JsonMap<String, Value>) -> ScResult<bool> {
    let fallback = request
        .get("options")
        .and_then(Value::as_object)
        .and_then(|o| o.get("tool_fallback"));
    let Some(fallback) = fallback else {
        return Ok(false);
    };
    if fallback.is_null() {
        return Ok(false);
    }
    let Some(obj) = fallback.as_object() else {
        return Err(ScError::ValueError(
            "options.tool_fallback must be an object.".to_string(),
        ));
    };
    match obj.get("catalogue") {
        None => Ok(false),
        Some(Value::Bool(b)) => Ok(*b),
        Some(_) => Err(ScError::ValueError(
            "options.tool_fallback.catalogue must be true or false.".to_string(),
        )),
    }
}

// py: lathe_cam/tool_availability.py::not_available_items @ cd84842b310a
pub fn not_available_items(
    request: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let Some(tooling) = request.get("tooling").and_then(Value::as_object) else {
        return Ok(Vec::new());
    };
    let Some(items_val) = tooling.get("not_available") else {
        return Ok(Vec::new());
    };
    if items_val.is_null() {
        return Ok(Vec::new());
    }
    let Some(items_arr) = items_val.as_array() else {
        return Err(ScError::ValueError(
            "tooling.not_available must be a list of objects.".to_string(),
        ));
    };
    let mut out = Vec::with_capacity(items_arr.len());
    for item_val in items_arr {
        let Some(item) = item_val.as_object() else {
            return Err(ScError::ValueError(
                "tooling.not_available must be a list of objects.".to_string(),
            ));
        };
        let avail = match item.get("availability") {
            None => Some(NOT_AVAILABLE),
            Some(v) => v.as_str(),
        };
        if avail != Some(NOT_AVAILABLE) {
            return Err(ScError::ValueError(
                "Each tooling.not_available item must have availability \"not_available\"."
                    .to_string(),
            ));
        }
        if item.get("station").is_some_and(|v| !v.is_null()) {
            return Err(ScError::ValueError(
                "A tooling.not_available item cannot have a turret station.".to_string(),
            ));
        }
        out.push(item.clone());
    }
    Ok(out)
}

// py: lathe_cam/tool_availability.py::resolver @ dac7aebe1eea
pub fn resolver(
    rows: &IndexMap<String, JsonMap<String, Value>>,
) -> impl Fn(&JsonMap<String, Value>) -> Option<String> {
    let mut keys: IndexMap<String, String> = IndexMap::new();
    let row_keys: HashSet<String> = rows.keys().cloned().collect();
    for (aid, r) in rows {
        let k = r
            .get("tool_key")
            .and_then(Value::as_str)
            .map(ToString::to_string)
            .unwrap_or_else(|| aid.clone());
        keys.insert(k, aid.clone());
    }
    move |item: &JsonMap<String, Value>| -> Option<String> {
        if let Some(aid) = item.get("assembly_id").and_then(Value::as_str) {
            if row_keys.contains(aid) {
                return Some(aid.to_string());
            }
        }
        let key = item.get("tool_key").and_then(Value::as_str)?;
        if let Some(found) = keys.get(key) {
            return Some(found.clone());
        }
        if row_keys.contains(key) {
            Some(key.to_string())
        } else {
            None
        }
    }
}

// py: lathe_cam/tool_availability.py::inventory_owned @ 9a6c5c3d7684
pub fn inventory_owned(
    rows: &IndexMap<String, JsonMap<String, Value>>,
    tooling: Option<&JsonMap<String, Value>>,
) -> ScResult<BTreeSet<String>> {
    let Some(inventory) = parse_inventory(tooling)? else {
        return Ok(BTreeSet::new());
    };
    let empty = JsonMap::new();
    let mut owned = BTreeSet::new();
    for (aid, row) in rows {
        let inserts = insert_items_for(row, Some(&empty), &inventory);
        if inserts.is_some_and(|v| !v.is_empty())
            && !holder_items_for(row, Some(&empty), &inventory).is_empty()
        {
            owned.insert(aid.clone());
        }
    }
    Ok(owned)
}

// py: lathe_cam/tool_availability.py::build_pool @ 6f0cf419eeb5
pub fn build_pool(
    machine: &JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
    max_tier: i64,
) -> ScResult<(JsonMap<String, Value>, Vec<JsonMap<String, Value>>)> {
    let mut m_no_pool = machine.clone();
    m_no_pool.insert("tool_pool".to_string(), Value::Null);
    let rows = tool_rows_by_id_arc(&m_no_pool)?;
    let assembly_id = resolver(&rows);
    let empty_tooling = JsonMap::new();
    let tooling = request
        .get("tooling")
        .and_then(Value::as_object)
        .unwrap_or(&empty_tooling);
    let mut declared: HashSet<String> = HashSet::new();
    for name in ["stations", "spares"] {
        if let Some(arr) = tooling.get(name).and_then(Value::as_array) {
            for item_val in arr {
                if let Some(item) = item_val.as_object() {
                    if let Some(aid) = assembly_id(item) {
                        declared.insert(aid);
                    }
                }
            }
        }
    }
    let mut missing: BTreeSet<String> = BTreeSet::new();
    let mut keys: JsonMap<String, Value> = JsonMap::new();
    let mut unknown: Vec<JsonMap<String, Value>> = Vec::new();
    for item in not_available_items(request)? {
        match assembly_id(&item) {
            None => unknown.push(item),
            Some(aid) => {
                if !declared.contains(&aid) {
                    missing.insert(aid.clone());
                    keys.entry(aid.clone()).or_insert_with(|| {
                        let tk = item
                            .get("tool_key")
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                            .unwrap_or(&aid);
                        Value::String(tk.to_string())
                    });
                }
            }
        }
    }
    let engine: HashSet<String> = machine
        .get("assemblies")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|r| {
            r.get("assembly_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    let built = inventory_owned(&rows, Some(tooling))?;
    let mut tiers = JsonMap::new();
    for (aid, row) in rows.iter() {
        let tier = if missing.contains(aid) {
            NOT_AVAILABLE_TIER
        } else if declared.contains(aid)
            || built.contains(aid)
            || (engine.contains(aid) && row.get("stocked").and_then(Value::as_bool) != Some(false))
        {
            OWNED
        } else if row.get("stocked").and_then(Value::as_bool) == Some(false) {
            CATALOGUE
        } else {
            OWNED
        };
        if tier <= max_tier {
            tiers.insert(aid.clone(), serde_json::json!(tier));
        }
    }
    let inv_owned: Vec<String> = built
        .iter()
        .filter(|aid| !missing.contains(aid.as_str()))
        .cloned()
        .collect();
    let not_avail: Vec<String> = missing.into_iter().collect();
    let mut pool = JsonMap::new();
    pool.insert("tiers".to_string(), Value::Object(tiers));
    pool.insert("max_tier".to_string(), serde_json::json!(max_tier));
    pool.insert("d2o_tool_keys".to_string(), Value::Object(keys));
    pool.insert("not_available".to_string(), serde_json::json!(not_avail));
    pool.insert("inventory_owned".to_string(), serde_json::json!(inv_owned));
    Ok((pool, unknown))
}

// py: lathe_cam/tool_availability.py::apply_pool @ eebe0e39cef8
pub fn apply_pool(
    rows: Vec<JsonMap<String, Value>>,
    pool: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let Some(pool) = pool.filter(|p| !p.is_empty()) else {
        return rows;
    };
    let Some(tiers) = pool.get("tiers").and_then(Value::as_object) else {
        return rows;
    };
    let mut kept: Vec<JsonMap<String, Value>> = Vec::new();
    for row in rows {
        let Some(aid) = row.get("assembly_id").and_then(Value::as_str) else {
            continue;
        };
        let Some(tier_val) = tiers.get(aid) else {
            continue;
        };
        let mut copy = row.clone();
        copy.insert("tool_tier".to_string(), tier_val.clone());
        kept.push(copy);
    }
    let ids: HashSet<String> = kept
        .iter()
        .filter_map(|r| {
            r.get("assembly_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    // A tap is usable only with its tension-compression holder in the same pool.
    kept.retain(|row| {
        row.get("role").and_then(Value::as_str) != Some("tap")
            || row
                .get("holder_id")
                .and_then(Value::as_str)
                .is_some_and(|hid| ids.contains(hid))
    });
    for row in &mut kept {
        if val_i64_strict(row.get("tool_tier")) == Some(NOT_AVAILABLE_TIER) {
            row.insert(
                "availability".to_string(),
                Value::String(NOT_AVAILABLE.to_string()),
            );
        }
    }
    py_sorted_by_key(
        kept,
        |row| val_i64_strict(row.get("tool_tier")).unwrap_or(0),
        false,
    )
}

// py: lathe_cam/tool_availability.py::tool_blocked @ 546f1fc430b3
pub fn tool_blocked(result: &JsonMap<String, Value>) -> bool {
    let slice_for_blade = result
        .get("slice_for_blade_reach")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let blockers: Vec<&JsonMap<String, Value>> = result
        .get("blockers")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .filter(|b| {
            let code = b.get("code").and_then(Value::as_str).unwrap_or("");
            let reason = b.get("reason").and_then(Value::as_str).unwrap_or("");
            !HANDOFF_BLOCKERS.contains(&code)
                && !(slice_for_blade && SLICE_BLOCKER_REASONS.contains(&reason))
        })
        .collect();
    let is_blocked = result.get("verdict").and_then(Value::as_str) == Some("blocked");
    if blockers.is_empty() && slice_for_blade && is_blocked {
        return true;
    }
    is_blocked
        && blockers.iter().any(|b| {
            b.get("code")
                .and_then(Value::as_str)
                .is_some_and(|c| TOOL_BLOCKERS.contains(&c))
        })
}

// py: lathe_cam/tool_availability.py::attempt @ 0b016986deab
pub fn attempt(result: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert(
        "verdict".to_string(),
        result.get("verdict").cloned().unwrap_or(Value::Null),
    );
    let blockers = result
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    out.insert("blockers".to_string(), Value::Array(blockers));
    out
}

// py: lathe_cam/tool_availability.py::tools_needed @ 0c408d355d8a
pub fn tools_needed(
    result: &JsonMap<String, Value>,
    first_attempt: Option<&JsonMap<String, Value>>,
    tier: i64,
) -> Vec<JsonMap<String, Value>> {
    let mut purchases: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(arr) = result.get("tools_to_procure").and_then(Value::as_array) {
        for p_val in arr {
            if let Some(p) = p_val.as_object() {
                if let Some(t) = p.get("tool").and_then(Value::as_str) {
                    purchases.insert(t.to_string(), p);
                }
            }
        }
    }
    let mut features_by_op: IndexMap<String, Vec<String>> = IndexMap::new();
    if let Some(arr) = result.get("features").and_then(Value::as_array) {
        for f_val in arr {
            let Some(feature) = f_val.as_object() else {
                continue;
            };
            let Some(fid) = feature.get("feature_id").and_then(Value::as_str) else {
                continue;
            };
            if let Some(covered) = feature.get("covered_by").and_then(Value::as_array) {
                for op_val in covered {
                    if let Some(op_id) = op_val.as_str() {
                        features_by_op
                            .entry(op_id.to_string())
                            .or_default()
                            .push(fid.to_string());
                    }
                }
            }
        }
    }
    let mut ops_by_tool: IndexMap<String, Vec<String>> = IndexMap::new();
    let ops_arr: Vec<&JsonMap<String, Value>> = result
        .get("operations")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    for op in &ops_arr {
        if let (Some(tk), Some(oid)) = (
            op.get("tool_key").and_then(Value::as_str),
            op.get("op_id").and_then(Value::as_str),
        ) {
            ops_by_tool
                .entry(tk.to_string())
                .or_default()
                .push(oid.to_string());
        }
    }
    let blockers: Vec<&JsonMap<String, Value>> = first_attempt
        .and_then(|fa| fa.get("blockers"))
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();

    let features_for = |tool: &str| -> Vec<String> {
        let mut seen: IndexSet<String> = IndexSet::new();
        if let Some(op_ids) = ops_by_tool.get(tool) {
            for op_id in op_ids {
                if let Some(fids) = features_by_op.get(op_id) {
                    for fid in fids {
                        seen.insert(fid.clone());
                    }
                }
            }
        }
        seen.into_iter().collect()
    };

    let reason = |ids: &[String], role: Option<&str>| -> String {
        let id_set: HashSet<&str> = ids.iter().map(String::as_str).collect();
        for blocker in &blockers {
            let overlaps = blocker
                .get("feature_ids")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .any(|fid| id_set.contains(fid));
            if overlaps {
                return blocker
                    .get("reason")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .or_else(|| blocker.get("code").and_then(Value::as_str))
                    .unwrap_or("")
                    .to_string();
            }
        }
        if let Some(role) = role.filter(|s| !s.is_empty()) {
            for blocker in &blockers {
                if blocker.get("tool_role").and_then(Value::as_str) == Some(role) {
                    return blocker
                        .get("reason")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                        .or_else(|| blocker.get("code").and_then(Value::as_str))
                        .unwrap_or("")
                        .to_string();
                }
            }
        }
        format!("tier_{tier}_plan")
    };

    let mut needed: Vec<JsonMap<String, Value>> = Vec::new();
    let mut listed: HashSet<String> = HashSet::new();
    if let Some(tools) = result.get("tools").and_then(Value::as_array) {
        for t_val in tools {
            let Some(tool) = t_val.as_object() else {
                continue;
            };
            let source = tool.get("source").and_then(Value::as_str).unwrap_or("");
            if source != SOURCE && source != "catalogue" {
                continue;
            }
            let aid = tool
                .get("tool_key")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let ids = features_for(&aid);
            let purchase = purchases.get(&aid).copied();
            let tool_key = purchase
                .and_then(|p| p.get("tool_key"))
                .and_then(Value::as_str)
                .unwrap_or(&aid)
                .to_string();
            let role = purchase
                .and_then(|p| p.get("spec"))
                .and_then(Value::as_object)
                .and_then(|s| s.get("role"))
                .and_then(Value::as_str);
            let mut item = JsonMap::new();
            item.insert("tool_key".to_string(), Value::String(tool_key));
            item.insert("assembly_id".to_string(), Value::String(aid.clone()));
            item.insert("source".to_string(), Value::String(source.to_string()));
            item.insert("reason".to_string(), Value::String(reason(&ids, role)));
            item.insert("feature_ids".to_string(), serde_json::json!(ids));
            listed.insert(aid);
            needed.push(item);
        }
    }

    // Holders that the plan needs but that have no operation of their own (tap holders).
    if let Some(arr) = result.get("tools_to_procure").and_then(Value::as_array) {
        for p_val in arr {
            let Some(purchase) = p_val.as_object() else {
                continue;
            };
            let p_tool = purchase
                .get("tool")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            if listed.contains(&p_tool) {
                continue;
            }
            let for_tool = purchase.get("for_tool").and_then(Value::as_str);
            let users: Vec<String> = ops_arr
                .iter()
                .filter(|op| {
                    for_tool.is_some() && op.get("tool_key").and_then(Value::as_str) == for_tool
                })
                .filter_map(|op| {
                    op.get("tool_key")
                        .and_then(Value::as_str)
                        .map(ToString::to_string)
                })
                .collect();
            let mut ids_set: IndexSet<String> = IndexSet::new();
            for user in &users {
                for fid in features_for(user) {
                    ids_set.insert(fid);
                }
            }
            let role = purchase
                .get("spec")
                .and_then(Value::as_object)
                .and_then(|s| s.get("role"))
                .and_then(Value::as_str);
            if ids_set.is_empty() {
                if let Some(r) = role.filter(|s| !s.is_empty()) {
                    // A blocked plan has no operation: the first tier's blockers of the tool role name the features.
                    for blocker in &blockers {
                        if blocker.get("tool_role").and_then(Value::as_str) == Some(r) {
                            if let Some(fids) = blocker.get("feature_ids").and_then(Value::as_array)
                            {
                                for fid_val in fids {
                                    if let Some(fid) = fid_val.as_str() {
                                        ids_set.insert(fid.to_string());
                                    }
                                }
                            }
                        }
                    }
                }
            }
            let ids: Vec<String> = ids_set.into_iter().collect();
            let tool_key = purchase
                .get("tool_key")
                .and_then(Value::as_str)
                .unwrap_or(&p_tool)
                .to_string();
            let source = purchase
                .get("source")
                .and_then(Value::as_str)
                .unwrap_or("catalogue")
                .to_string();
            let mut item = JsonMap::new();
            item.insert("tool_key".to_string(), Value::String(tool_key));
            item.insert("assembly_id".to_string(), Value::String(p_tool));
            item.insert("source".to_string(), Value::String(source));
            item.insert("reason".to_string(), Value::String(reason(&ids, role)));
            item.insert("feature_ids".to_string(), serde_json::json!(ids));
            needed.push(item);
        }
    }
    needed
}
