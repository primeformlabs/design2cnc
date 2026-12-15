//! Stable, JSON-only production result contract for lathe CAM v1.

use sc_py::{py_round, IndexSet, JsonMap, Value};

pub const RESULT_SCHEMA: &str = "lathe-cam-result/v1";
pub const VERDICTS: &[&str] = &["verified", "blocked", "not_turnable", "error"];
pub const RELEASE: &str = "prove_out_required";

pub const WARNING_CODES: &[(&str, &str)] = &[
    (
        "stock_route_fallback",
        "The stock route of the lowest estimate did not give a program. The job uses the next stock route.",
    ),
    (
        "second_setup_order_reversed",
        "Setup 2 has no holding surface when setup 1 faces the usual end. Setup 1 faces the other end, so that setup 2 holds a surface that setup 1 turns.",
    ),
    (
        "plate_blank_inputs_missing",
        "The engine did not compare the stock routes. The request has no value for:",
    ),
    (
        "program_number_range_defaulted",
        "D2O sent no program number range; the engine used O1000\u{2013}O8999. Confirm the range on the machine.",
    ),
    ("tool_not_in_d2o_turret", "Load these tools before the run."),
    (
        "hex_stock_not_inherited",
        "The part cannot keep the flats of hex bar. The engine plans it from round bar, and the hex flats are a milling handoff.",
    ),
    (
        "tooling_from_engine_table",
        "D2O sent no turret map. The tools come from the engine's TL-460 table. Confirm the turret before the run.",
    ),
    (
        "d2o_tool_unknown",
        "The D2O turret station has no matching engine assembly or tool key.",
    ),
    (
        "general_tolerance_assumed",
        "No general tolerance was sent; the engine used ISO 2768-m for groove widths.",
    ),
    (
        "groove_width_applied",
        "The groove has the permitted selected tool width.",
    ),
    (
        "inventory_tool_unmatched",
        "These owned solid tools match no tool row with an owned holder:",
    ),
    (
        "inventory_item_ignored",
        "The engine does not use these inventory items (category not known):",
    ),
    (
        "part_groove_added",
        "The engine added the listed grooves to the part. Each groove is a part change.",
    ),
    (
        "relief_standard_applied",
        "No tool cuts the listed narrow reliefs as drawn. A grooving blade plunges each one as a wider rectangular relief of the drawn depth. Each relief is a part change.",
    ),
    (
        "tool_corner_radius_missing",
        "The tool data has no corner radius for the grooving tools that cut the listed grooves. The plan models a sharp blade, so the groove corners are not in the corner changes. Record the corner radius of each tool in D2O:",
    ),
    (
        "socket_standard_depth_applied",
        "The DIN 1895 reamer makes the listed Morse taper sockets to its reach: the modelled taper below the reamer tip stays at the drilled hole. Each socket is a part change.",
    ),
    (
        "unreachable_stock_stays_applied",
        "No tool reaches the listed rings under an overhanging ring of the part: they stay as material. Each ring is a part change.",
    ),
    (
        "tap_drill_depth_applied",
        "The tap drill of the listed blind tapped holes goes deeper than drawn, so that the blind tap cuts the full thread length. The thread and its relief stay as drawn. Each hole is a part change.",
    ),
    (
        "drill_point_bottom_applied",
        "No tool makes the flat bottom of the listed blind drilled holes. A drill of the hole diameter drills to the drawn depth, and its point stays below the bottom. Each hole is a part change.",
    ),
    (
        "drilled_bore_size_applied",
        "A drill inside the bore tolerance makes the listed bores. The bore has the drill diameter. Each bore is a part change.",
    ),
    (
        "thread_profile_standard_applied",
        "The engine makes the listed modeled threads with the standard ISO metric 60 degree profile or the ISO 2904 trapezoidal 30 degree profile. The modeled flank angle or thread depth is different. Each thread is a part change.",
    ),
    (
        "worm_profile_standard_applied",
        "The engine makes the listed modeled worms as the standard ZA worm (DIN 3975, 20 degree axial flank) of the measured module and tip diameter. The modeled profile is different. Each worm is a part change.",
    ),
    (
        "centre_hole_standard_applied",
        "The engine makes the listed centre holes as standard DIN 333 holes: the modelled pilot is deeper than the centre drill cuts. Each hole is a part change.",
    ),
    (
        "tapping_prove_out_required",
        "Tapping uses G32 with a tension-compression holder and spindle reversal. Prove the depth on the first part.",
    ),
    (
        "internal_corner_radius_applied",
        "The internal corner has the permitted insert nose radius.",
    ),
    (
        "tip_direction_tool_excluded",
        "The D2O tip direction of a tool does not fit its role; the plan does not use it.",
    ),
    (
        "tip_direction_hand_mismatch",
        "A station tip direction is not the tip direction of its holder hand on this machine.",
    ),
    (
        "corner_choice_not_applied",
        "A relief groove choice names a corner that this part or setup does not have. The corner keeps the plan of the engine.",
    ),
    (
        "cycle_time_outlier",
        "The replay removal rate is outside the plausible material range.",
    ),
    (
        "optimization_budget_exhausted",
        "The plan optimizer time budget ended before every promising plan was verified. The program is the fastest verified plan found.",
    ),
    (
        "knurl_profile_not_simulated",
        "The knurl teeth are formed, not cut; their profile is not simulated. Check the first part.",
    ),
    (
        "tool_procurement_required",
        "The program needs the listed standard tools and reduction sleeves.",
    ),
    (
        "thread_cutting_not_supported_yet",
        "Confirmed thread specifications are retained as plain diameters.",
    ),
    (
        "tool_not_available_used",
        "The program needs tools that D2O marks as not available. Get these tools before the run.",
    ),
    (
        "tool_tier_fallback_skipped",
        "The engine did not plan again with more tools because half of the job time limit was used.",
    ),
    (
        "tolerance_not_achievable",
        "The lathe cannot hold the requested tolerance of the feature. D2O decides.",
    ),
    (
        "tolerance_feature_unmatched",
        "The tolerance names a feature that the lathe plan does not contain.",
    ),
    (
        "runout_across_setups",
        "The feature and its datum are not made in one setup.",
    ),
    (
        "inventory_item_missing",
        "D2O owns no holder or insert item for these tools. Record the item in D2O Inventory, or get it:",
    ),
    (
        "centre_hole_in_model_kept",
        "The STEP model has a centre hole at the free end. The part keeps it; the option remove does not apply.",
    ),
];

pub const TOOL_SOURCES: &[&str] = &[
    "d2o_turret",
    "d2o_spare",
    "d2o_not_available",
    "d2o_inventory",
    "engine_table",
    "catalogue",
];

pub const BLOCKER_CODES: &[(&str, &str)] = &[
    (
        "modeled_thread_not_supported",
        "The measured modeled thread needs a different profile or machining strategy.",
    ),
    (
        "insufficient_chuck_grip",
        "The chuck cannot hold the stock with the required grip length.",
    ),
    (
        "insufficient_blade_to_jaw_clearance",
        "The parting tool cannot clear the chuck jaws.",
    ),
    (
        "fixture_required",
        "The stock needs a jig or fixture to be held with the declared jaws.",
    ),
    (
        "tapping_depth_insufficient",
        "The hole has insufficient depth for the tap chamfer and spindle overrun allowance.",
    ),
    (
        "thread_feature_not_found",
        "The confirmed thread has no matching cylinder or bore.",
    ),
    (
        "thread_runout_missing",
        "The thread needs a relief groove or at least two pitches before the shoulder.",
    ),
    (
        "machine_layout_unsupported",
        "The machine layout needs a spindle code that the engine does not plan for this operation.",
    ),
    (
        "tip_direction_conflict",
        "The plan has two tip directions for one physical tool.",
    ),
    (
        "relief_groove_not_possible",
        "The engine cannot cut the requested relief groove at this corner.",
    ),
    ("single_solid_required", "Exactly one solid must be supplied."),
    (
        "solids_not_joined",
        "The separate solids have a modelling gap. Join them in CAD and upload again.",
    ),
    (
        "no_spindle_axis",
        "No supported analytic turning axis was found.",
    ),
    (
        "turning_geometry_unresolved",
        "The turning profile could not be established.",
    ),
    (
        "feature_not_turnable",
        "A feature requires an unsupported machining process.",
    ),
    (
        "bore_too_small_for_tools",
        "The bore cannot admit an available boring tool.",
    ),
    (
        "tool_missing_for_feature",
        "No suitable available tool can machine the feature.",
    ),
    (
        "second_setup_required",
        "The feature opens at the back end and needs a second setup after parting.",
    ),
    (
        "profile_corner_tool_unavailable",
        "No compatible standard ISO insert can machine the sharp concave profile corner.",
    ),
    (
        "profile_axis_access_unavailable",
        "The standard insert needs a spindle-axis-crossing facing sweep that the replay backend cannot qualify.",
    ),
    (
        "stock_size_unavailable",
        "No requested bar diameter contains the part and allowance.",
    ),
    (
        "exceeds_machine_envelope",
        "The part or stock exceeds the declared machine envelope.",
    ),
    (
        "nc_replay_mismatch",
        "Independent NC replay did not prove the intended result.",
    ),
    (
        "post_failed",
        "The production post could not write the program.",
    ),
    (
        "collision",
        "Replay found a collision or unresolved clearance.",
    ),
    ("travel_limit", "Motion exceeds the declared axis travel."),
    ("engine_timeout", "The execution time budget was exhausted."),
    (
        "internal_error",
        "An unexpected internal failure prevented completion.",
    ),
    (
        "stock_vs_step_mismatch",
        "Retained stock does not agree with the uploaded STEP.",
    ),
    (
        "feature_coverage_unresolved",
        "A turning feature has no proven operation coverage.",
    ),
    (
        "verification_unresolved",
        "An applicable verification check could not be established.",
    ),
    (
        "spindle_limit",
        "The programmed spindle speed exceeds the machine limit.",
    ),
    (
        "post_verification_unavailable",
        "The selected post has no independent verification evidence.",
    ),
    (
        "invalid_request",
        "A request value is unsupported or invalid.",
    ),
    (
        "milling_handoff_pending",
        "Turning NC is verified but the handed-off milling features remain uncut.",
    ),
    (
        "machine_profile_incomplete",
        "The machine profile has no value for a key that the plan needs. Record it in D2O Setup.",
    ),
    (
        "too_slender",
        "The part is too slender for the chuck and the tailstock. It needs a steady rest.",
    ),
    (
        "tailstock_free_end_hole",
        "The part needs the tailstock, but an axial hole at the free end prevents the live centre.",
    ),
    (
        "saw_unavailable",
        "No parting tool cuts deep enough, and no saw can cut a slice from the bar.",
    ),
];

pub const TAILSTOCK_STEPS: &[&str] = &["engage", "retract"];
pub const TAILSTOCK_REASON_KEYS: &[&str] = &[
    "slenderness",
    "limit_chuck_only",
    "limit_with_tailstock",
    "governing_diameter_mm",
    "governing_overhang_mm",
];

pub const SECTION_OUTSIDE_KINDS: &[&str] = &["turn", "groove", "thread"];
pub const SECTION_INSIDE_KINDS: &[&str] = &["bore", "drill", "centre"];
pub const SECTION_KEYS: &[&str] = &[
    "z_from_mm",
    "z_to_mm",
    "diameter_mm",
    "diameter_to_mm",
    "kind",
    "thread",
    "tip_angle_deg",
    "tip_end",
];

/// Grooves that the engine adds to the part (part_grooves, step-classifier#138).
pub const PART_GROOVE_KINDS: &[&str] = &["relief_groove", "thread_runout_groove"];

fn empty_template() -> JsonMap<String, Value> {
    let mut stock_vs_step = JsonMap::new();
    stock_vs_step.insert("result".to_string(), Value::from("not_checked"));
    stock_vs_step.insert("max_deviation_mm".to_string(), Value::Null);
    stock_vs_step.insert("uncut_volume_mm3".to_string(), Value::Null);
    stock_vs_step.insert("gouge".to_string(), Value::Null);

    let mut collisions = JsonMap::new();
    collisions.insert("result".to_string(), Value::from("not_checked"));
    collisions.insert("checked".to_string(), Value::Array(Vec::new()));

    let mut verification = JsonMap::new();
    verification.insert(
        "independent_nc_replay".to_string(),
        Value::from("not_checked"),
    );
    verification.insert("stock_vs_step".to_string(), Value::Object(stock_vs_step));
    verification.insert("collisions".to_string(), Value::Object(collisions));
    verification.insert("travel_limits".to_string(), Value::from("not_checked"));
    verification.insert("spindle_limits".to_string(), Value::from("not_checked"));

    let mut cycle_time = JsonMap::new();
    cycle_time.insert("cutting_s".to_string(), Value::Null);
    cycle_time.insert("rapid_s".to_string(), Value::Null);
    cycle_time.insert("tool_change_s".to_string(), Value::Null);
    cycle_time.insert("total_s".to_string(), Value::Null);
    cycle_time.insert("per_setup_s".to_string(), Value::Object(JsonMap::new()));
    cycle_time.insert("setup_estimate_min".to_string(), Value::Null);

    let mut data_quality = JsonMap::new();
    data_quality.insert("tool_geometry".to_string(), Value::Null);
    data_quality.insert("machine_profile".to_string(), Value::Null);
    data_quality.insert("post".to_string(), Value::Null);
    data_quality.insert("tool_source".to_string(), Value::Null);

    let mut m = JsonMap::new();
    m.insert("schema_version".to_string(), Value::from(RESULT_SCHEMA));
    m.insert("engine_version".to_string(), Value::Null);
    m.insert("step_sha256".to_string(), Value::Null);
    m.insert("request_sha256".to_string(), Value::Null);
    m.insert("verdict".to_string(), Value::Null);
    m.insert("blockers".to_string(), Value::Array(Vec::new()));
    m.insert("warnings".to_string(), Value::Array(Vec::new()));
    m.insert("features".to_string(), Value::Array(Vec::new()));
    m.insert("uncovered_features".to_string(), Value::Array(Vec::new()));
    m.insert("thread_candidates".to_string(), Value::Array(Vec::new()));
    m.insert("tools_to_procure".to_string(), Value::Array(Vec::new()));
    m.insert("deviations".to_string(), Value::Array(Vec::new()));
    m.insert("stock".to_string(), Value::Null);
    m.insert("blank_preparation".to_string(), Value::Null);
    m.insert("part_frame".to_string(), Value::Null);
    m.insert("setups".to_string(), Value::Array(Vec::new()));
    m.insert("tools".to_string(), Value::Array(Vec::new()));
    m.insert("operations".to_string(), Value::Array(Vec::new()));
    m.insert("programs".to_string(), Value::Array(Vec::new()));
    m.insert("verification".to_string(), Value::Object(verification));
    m.insert("cycle_time".to_string(), Value::Object(cycle_time));
    m.insert("data_quality".to_string(), Value::Object(data_quality));
    m.insert("release".to_string(), Value::from(RELEASE));
    m.insert("files".to_string(), Value::Array(Vec::new()));
    m
}

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn num_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        _ => None,
    }
}

fn is_exact_int(v: &Value) -> Option<i64> {
    match v {
        Value::Number(n) => n
            .as_i64()
            .or_else(|| n.as_u64().and_then(|u| i64::try_from(u).ok())),
        _ => None,
    }
}

fn py_val_eq(a: Option<&Value>, b: Option<&Value>) -> bool {
    match (a, b) {
        (None, None) | (Some(Value::Null), None) | (None, Some(Value::Null)) => true,
        (Some(Value::Number(na)), Some(Value::Number(nb))) => na.as_f64() == nb.as_f64(),
        (Some(Value::Object(ma)), Some(Value::Object(mb))) => {
            ma.len() == mb.len()
                && ma
                    .iter()
                    .all(|(k, va)| mb.get(k).is_some_and(|vb| py_val_eq(Some(va), Some(vb))))
        }
        (Some(Value::Array(aa)), Some(Value::Array(ab))) => {
            aa.len() == ab.len()
                && aa
                    .iter()
                    .zip(ab.iter())
                    .all(|(va, vb)| py_val_eq(Some(va), Some(vb)))
        }
        (Some(va), Some(vb)) => va == vb,
        _ => false,
    }
}

fn keys_equal(map: &JsonMap<String, Value>, expected: &[&str]) -> bool {
    map.len() == expected.len() && expected.iter().all(|k| map.contains_key(*k))
}

fn all_finite_keys(map: &JsonMap<String, Value>, keys: &[&str]) -> bool {
    keys.iter().all(|k| _finite(map.get(*k), false))
}

fn get_f(map: &JsonMap<String, Value>, key: &str) -> f64 {
    map.get(key).and_then(num_f64).unwrap_or(0.0)
}

// py: lathe_cam/result_v1.py::empty_result @ c681d43021c2
pub fn empty_result(ids: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut result = empty_template();
    for (k, v) in ids {
        result.insert(k.clone(), v.clone());
    }
    result
}

// py: lathe_cam/result_v1.py::clean_values @ c645a560e828
pub fn clean_values(values: Option<&Value>) -> JsonMap<String, Value> {
    let Some(map) = values.and_then(Value::as_object) else {
        return JsonMap::new();
    };
    let mut out = JsonMap::new();
    for (key, value) in map {
        if let Some(f) = num_f64(value) {
            if f.is_finite() {
                out.insert(key.clone(), Value::from(py_round(f, 6)));
            }
        }
    }
    out
}

// py: lathe_cam/result_v1.py::clean_tool_attempts @ 8b29b08c45e3
pub fn clean_tool_attempts(attempts: Option<&[Value]>) -> Vec<JsonMap<String, Value>> {
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let Some(list) = attempts else {
        return out;
    };
    let empty_map = JsonMap::new();
    for item_val in list {
        let Some(item) = item_val.as_object() else {
            continue;
        };
        let Some(assembly_id) = item.get("assembly_id").and_then(Value::as_str) else {
            continue;
        };
        let raw_val = item.get("values");
        let raw = raw_val.and_then(Value::as_object).unwrap_or(&empty_map);
        let role = item
            .get("role")
            .filter(|v| value_truthy(v))
            .map(|v| match v {
                Value::String(s) => s.clone(),
                other => other.to_string(),
            })
            .unwrap_or_default();
        let owned = item.get("owned").map(value_truthy).unwrap_or(false);
        let fits = item.get("fits").map(value_truthy).unwrap_or(false);
        let reason = item
            .get("reason")
            .and_then(Value::as_str)
            .map(Value::from)
            .unwrap_or(Value::Null);
        let mut sources = JsonMap::new();
        for (k, v) in raw {
            if k.ends_with("_source") {
                if let Some(s) = v.as_str() {
                    sources.insert(k.clone(), Value::from(s));
                }
            }
        }
        let mut entry = JsonMap::new();
        entry.insert("assembly_id".to_string(), Value::from(assembly_id));
        entry.insert("role".to_string(), Value::from(role));
        entry.insert("owned".to_string(), Value::from(owned));
        entry.insert("fits".to_string(), Value::from(fits));
        entry.insert("reason".to_string(), reason);
        entry.insert("values".to_string(), Value::Object(clean_values(raw_val)));
        entry.insert("sources".to_string(), Value::Object(sources));
        out.push(entry);
    }
    out
}

// py: lathe_cam/result_v1.py::result_issue @ 599b2965e354
pub fn result_issue(
    code: &str,
    severity: &str,
    message: &str,
    feature_ids: &[Value],
    reason: Option<&str>,
    values: Option<&Value>,
    tool_role: Option<&str>,
) -> JsonMap<String, Value> {
    let mut issue = JsonMap::new();
    issue.insert("code".to_string(), Value::from(code));
    issue.insert("severity".to_string(), Value::from(severity));
    issue.insert("message".to_string(), Value::from(message));
    issue.insert(
        "feature_ids".to_string(),
        Value::Array(feature_ids.to_vec()),
    );
    if severity == "blocker" {
        let reason_str = reason.filter(|s| !s.is_empty()).unwrap_or(code);
        issue.insert("reason".to_string(), Value::from(reason_str));
        issue.insert("values".to_string(), Value::Object(clean_values(values)));
        issue.insert(
            "tool_role".to_string(),
            tool_role
                .filter(|s| !s.is_empty())
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
    }
    issue
}

// py: lathe_cam/result_v1.py::_tool_availability_errors @ 3ea20277f22d
pub fn _tool_availability_errors(block: &Value) -> Vec<String> {
    let Some(block) = block.as_object() else {
        return vec!["tool_availability must be an object".to_string()];
    };
    let mut errors: Vec<String> = Vec::new();
    let tried_ok = match block.get("tiers_tried").and_then(Value::as_array) {
        Some(tried) if !tried.is_empty() => {
            let mut ints: Vec<i64> = Vec::with_capacity(tried.len());
            let mut valid = true;
            for t in tried {
                match is_exact_int(t) {
                    Some(n) if matches!(n, 1 | 2 | 3) => ints.push(n),
                    _ => {
                        valid = false;
                        break;
                    }
                }
            }
            if valid {
                let mut sorted_unique = ints.clone();
                sorted_unique.sort();
                sorted_unique.dedup();
                if ints == sorted_unique && ints[0] == 1 {
                    Some(*ints.last().unwrap())
                } else {
                    None
                }
            } else {
                None
            }
        }
        _ => None,
    };
    match tried_ok {
        None => {
            errors.push(
                "tool_availability.tiers_tried must be an ascending list that starts with 1"
                    .to_string(),
            );
        }
        Some(last_tier) => {
            let tier_used_matches = block
                .get("tier_used")
                .and_then(num_f64)
                .is_some_and(|v| v == last_tier as f64);
            if !tier_used_matches {
                errors.push("tool_availability.tier_used must be the last tier tried".to_string());
            }
        }
    }
    let first_ok = block
        .get("available_attempt")
        .and_then(Value::as_object)
        .is_some_and(|first| {
            first
                .get("verdict")
                .and_then(Value::as_str)
                .is_some_and(|v| VERDICTS.contains(&v))
                && first.get("blockers").is_some_and(Value::is_array)
        });
    if !first_ok {
        errors
            .push("tool_availability.available_attempt requires verdict and blockers".to_string());
    }
    let needed = match block.get("tools_needed").and_then(Value::as_array) {
        Some(arr) => arr.as_slice(),
        None => {
            errors.push("tool_availability.tools_needed must be a list".to_string());
            &[]
        }
    };
    for item_val in needed {
        let valid = item_val.as_object().is_some_and(|item| {
            item.get("tool_key")
                .and_then(Value::as_str)
                .is_some_and(|s| !s.is_empty())
                && matches!(
                    item.get("source").and_then(Value::as_str),
                    Some("d2o_not_available" | "catalogue")
                )
                && item.get("reason").is_some_and(Value::is_string)
                && item.get("feature_ids").is_some_and(Value::is_array)
        });
        if !valid {
            errors.push(
                "tool_availability.tools_needed items require tool_key, source, reason and feature_ids"
                    .to_string(),
            );
        }
    }
    errors
}

// py: lathe_cam/result_v1.py::_finite @ 51b9f6b2e95e
pub fn _finite(value: Option<&Value>, positive: bool) -> bool {
    let Some(f) = value.and_then(num_f64) else {
        return false;
    };
    f.is_finite() && (!positive || f > 0.0)
}

// py: lathe_cam/result_v1.py::_tailstock_errors @ 16a0ebe83b14
pub fn _tailstock_errors(d: &JsonMap<String, Value>) -> Vec<String> {
    let mut errors: Vec<String> = Vec::new();
    let empty_vec: Vec<Value> = Vec::new();
    let setups = d
        .get("setups")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let mut used = false;
    for (index, setup_val) in setups.iter().enumerate() {
        let Some(setup) = setup_val.as_object() else {
            continue;
        };
        if !setup.contains_key("tailstock") {
            continue;
        }
        let Some(ts) = setup.get("tailstock").and_then(Value::as_bool) else {
            errors.push(format!("setups[{index}].tailstock must be true or false"));
            continue;
        };
        used = used || ts;
        let reason = setup.get("tailstock_reason");
        if ts {
            let reason_ok = reason.and_then(Value::as_object).is_some_and(|r| {
                keys_equal(r, TAILSTOCK_REASON_KEYS) && r.values().all(|v| _finite(Some(v), true))
            });
            if !reason_ok {
                errors.push(format!(
                    "setups[{index}].tailstock_reason requires {}",
                    TAILSTOCK_REASON_KEYS.join(", ")
                ));
            }
        }
    }
    let operations = d
        .get("operations")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let steps: Vec<Option<&str>> = operations
        .iter()
        .filter_map(|op| op.as_object())
        .filter(|op| op.contains_key("tailstock_before"))
        .map(|op| op.get("tailstock_before").and_then(Value::as_str))
        .collect();
    if steps
        .iter()
        .any(|s| s.is_none_or(|st| !TAILSTOCK_STEPS.contains(&st)))
    {
        errors.push("operation tailstock_before must be engage or retract".to_string());
    } else if !steps.is_empty()
        && (!used
            || steps[0] != Some("engage")
            || steps.iter().filter(|&&s| s == Some("engage")).count() != 1
            || steps.iter().filter(|&&s| s == Some("retract")).count() > 1)
    {
        errors.push(
            "a tailstock setup has one engage operation, then at most one retract operation"
                .to_string(),
        );
    } else if used
        && d.get("verdict").and_then(Value::as_str) == Some("verified")
        && steps != vec![Some("engage"), Some("retract")]
    {
        errors.push(
            "a verified tailstock setup requires one engage and one retract operation".to_string(),
        );
    }
    let hole = d.get("centre_hole");
    if used {
        let hole_ok = hole.and_then(Value::as_object).is_some_and(|h| {
            h.get("end").and_then(Value::as_str) == Some("free")
                && h.get("designation").is_some_and(Value::is_string)
                && _finite(h.get("pilot_diameter_mm"), false)
                && _finite(h.get("depth_mm"), true)
                && h.get("kept").is_some_and(Value::is_boolean)
        });
        if !hole_ok {
            errors.push(
                "a tailstock setup requires centre_hole with end, designation, pilot_diameter_mm, depth_mm and kept"
                    .to_string(),
            );
        }
    } else if hole.is_some_and(|v| !v.is_null()) {
        errors.push("centre_hole requires a tailstock setup".to_string());
    }
    let empty_map = JsonMap::new();
    let stock = d
        .get("stock")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    if stock.contains_key("centre_hole_allowance_mm") {
        let ok = _finite(stock.get("centre_hole_allowance_mm"), true)
            && hole
                .and_then(Value::as_object)
                .is_some_and(|h| h.get("kept") == Some(&Value::Bool(false)));
        if !ok {
            errors
                .push("stock.centre_hole_allowance_mm requires a removed centre hole".to_string());
        }
    }
    errors
}

// py: lathe_cam/result_v1.py::_section_profile_errors @ d485fdf1fff3
pub fn _section_profile_errors(profile: &Value) -> Vec<String> {
    let Some(profile) = profile.as_object() else {
        return vec!["section_profile requires a positive length_mm".to_string()];
    };
    if !_finite(profile.get("length_mm"), true) {
        return vec!["section_profile requires a positive length_mm".to_string()];
    }
    let mut errors: Vec<String> = Vec::new();
    let length = get_f(profile, "length_mm");
    for (side, kinds) in [
        ("outside", SECTION_OUTSIDE_KINDS),
        ("inside", SECTION_INSIDE_KINDS),
    ] {
        let sections = profile.get(side).and_then(Value::as_array);
        if sections.is_none() || (side == "outside" && sections.is_some_and(|s| s.is_empty())) {
            errors.push(format!("section_profile.{side} must be a list"));
            continue;
        }
        let sections = sections.unwrap();
        for (index, s_val) in sections.iter().enumerate() {
            let path = format!("section_profile.{side}[{index}]");
            let valid_basic = s_val.as_object().is_some_and(|s| {
                let kind_ok = s
                    .get("kind")
                    .and_then(Value::as_str)
                    .is_some_and(|k| kinds.contains(&k));
                if !kind_ok || !all_finite_keys(s, &["z_from_mm", "z_to_mm", "diameter_mm"]) {
                    return false;
                }
                let z_from = get_f(s, "z_from_mm");
                let z_to = get_f(s, "z_to_mm");
                let dia = get_f(s, "diameter_mm");
                if !(z_from > z_to) || z_from > 1e-6 || z_to < -length - 1e-6 || dia < 0.0 {
                    return false;
                }
                let dia_to_ok = match s.get("diameter_to_mm") {
                    None | Some(Value::Null) => true,
                    Some(v) => _finite(Some(v), false) && num_f64(v).unwrap_or(-1.0) >= 0.0,
                };
                let thread_ok = match s.get("thread") {
                    None | Some(Value::Null) => true,
                    Some(v) => v.is_string(),
                };
                dia_to_ok && thread_ok
            });
            if !valid_basic {
                errors.push(format!("{path} is not a valid section"));
                continue;
            }
            let s = s_val.as_object().unwrap();
            if !keys_equal(s, SECTION_KEYS) {
                errors.push(format!(
                    "{path} must have exactly the keys {}",
                    SECTION_KEYS.join(", ")
                ));
                continue;
            }
            if side == "outside" && (!s["tip_angle_deg"].is_null() || !s["tip_end"].is_null()) {
                errors.push(format!("{path} is outside and has no tip"));
            }
            if side == "inside" {
                let angle_val = s.get("tip_angle_deg");
                let end_val = s.get("tip_end");
                let angle_is_none = angle_val.is_none_or(Value::is_null);
                let end_is_none = end_val.is_none_or(Value::is_null);
                let angle_ok = angle_is_none || _finite(angle_val, true);
                let end_ok =
                    end_is_none || matches!(end_val.and_then(Value::as_str), Some("to" | "from"));
                if !angle_ok || !end_ok || end_is_none != angle_is_none {
                    errors.push(format!("{path} has an invalid tip"));
                }
            }
        }
        if side == "outside" && !sections.is_empty() && errors.is_empty() {
            let ends: Vec<(f64, f64)> = sections
                .iter()
                .map(|s| {
                    let obj = s.as_object().unwrap();
                    (get_f(obj, "z_from_mm"), get_f(obj, "z_to_mm"))
                })
                .collect();
            let gap = ends[0].0.abs() > 1e-5
                || (ends.last().unwrap().1 + length).abs() > 1e-5
                || ends.windows(2).any(|w| (w[0].1 - w[1].0).abs() > 1e-5);
            if gap {
                errors.push(
                    "section_profile.outside must cover 0 .. -length_mm without gaps, in order"
                        .to_string(),
                );
            }
        }
    }
    errors
}

// py: lathe_cam/result_v1.py::validate_result_v1 @ a838852b5404
pub fn validate_result_v1(d_val: &Value) -> Vec<String> {
    let mut errors: Vec<String> = Vec::new();
    let Some(d) = d_val.as_object() else {
        return vec!["result must be an object".to_string()];
    };

    fn required(
        actual: &Value,
        template: &JsonMap<String, Value>,
        path: &str,
        errors: &mut Vec<String>,
    ) {
        let Some(actual_map) = actual.as_object() else {
            errors.push(format!(
                "{} must be an object",
                if path.is_empty() { "result" } else { path }
            ));
            return;
        };
        for (key, value) in template {
            let name = format!("{path}{key}");
            if !actual_map.contains_key(key) {
                errors.push(format!("missing key: {name}"));
            } else if let Some(sub_tpl) = value.as_object() {
                required(&actual_map[key], sub_tpl, &format!("{name}."), errors);
            } else if value.is_array() && !actual_map[key].is_array() {
                errors.push(format!("{name} must be a list"));
            }
        }
    }

    let tpl = empty_template();
    required(d_val, &tpl, "", &mut errors);

    if d.get("schema_version").and_then(Value::as_str) != Some(RESULT_SCHEMA) {
        errors.push("wrong schema_version".to_string());
    }
    let verdict_str = d.get("verdict").and_then(Value::as_str);
    if verdict_str.is_none_or(|v| !VERDICTS.contains(&v)) {
        errors.push("invalid verdict".to_string());
    }
    if verdict_str == Some("verified") && d.get("blockers").is_some_and(value_truthy) {
        errors.push("verified result has blockers".to_string());
    }
    if d.get("release").and_then(Value::as_str) != Some(RELEASE) {
        errors.push("invalid release".to_string());
    }

    let empty_vec: Vec<Value> = Vec::new();
    for (collection, severity) in [("blockers", "blocker"), ("warnings", "warning")] {
        let items = d
            .get(collection)
            .and_then(Value::as_array)
            .unwrap_or(&empty_vec);
        for (index, item_val) in items.iter().enumerate() {
            let path = format!("{collection}[{index}]");
            let Some(item) = item_val.as_object() else {
                errors.push(format!("{path} must be an object"));
                continue;
            };
            for key in ["code", "severity", "message", "feature_ids"] {
                if !item.contains_key(key) {
                    errors.push(format!("missing key: {path}.{key}"));
                }
            }
            for key in ["code", "message"] {
                if let Some(v) = item.get(key) {
                    if !v.is_string() {
                        errors.push(format!("{path}.{key} must be a string"));
                    }
                }
            }
            if let Some(v) = item.get("severity") {
                if v.as_str() != Some(severity) {
                    errors.push(format!("{path}.severity must be {severity}"));
                }
            }
            if let Some(v) = item.get("feature_ids") {
                if !v.is_array() {
                    errors.push(format!("{path}.feature_ids must be a list"));
                }
            }
            if let Some(v) = item.get("reason") {
                if !v.is_string() {
                    errors.push(format!("{path}.reason must be a string"));
                }
            }
            if let Some(v) = item.get("values") {
                let vals_ok = v
                    .as_object()
                    .is_some_and(|m| m.values().all(|mv| _finite(Some(mv), false)));
                if !vals_ok {
                    errors.push(format!("{path}.values must map names to finite numbers"));
                }
            }
            if let Some(v) = item.get("tool_role") {
                if !v.is_null() && !v.is_string() {
                    errors.push(format!("{path}.tool_role must be a string or null"));
                }
            }
            if let Some(v) = item.get("missing_machine_data") {
                let ok = v.as_array().is_some_and(|arr| {
                    arr.iter()
                        .all(|k| k.as_str().is_some_and(|s| !s.is_empty()))
                });
                if !ok {
                    errors.push(format!(
                        "{path}.missing_machine_data must list machine data keys"
                    ));
                }
            }
            if let Some(v) = item.get("missing_tool_data") {
                let ok = v.as_array().is_some_and(|arr| {
                    arr.iter().all(|t| {
                        t.as_object().is_some_and(|tm| {
                            tm.get("tool_key").is_some_and(Value::is_string)
                                && tm.get("key").is_some_and(Value::is_string)
                        })
                    })
                });
                if !ok {
                    errors.push(format!(
                        "{path}.missing_tool_data must list tool keys and data keys"
                    ));
                }
            }
            if let Some(v) = item.get("tool_attempts") {
                let bad = match v.as_array() {
                    None => true,
                    Some(arr) => arr.iter().any(|a_val| {
                        let Some(a) = a_val.as_object() else {
                            return true;
                        };
                        if !a.get("assembly_id").is_some_and(Value::is_string)
                            || !a.get("fits").is_some_and(Value::is_boolean)
                        {
                            return true;
                        }
                        let cleaned = Value::Object(clean_values(a.get("values")));
                        !py_val_eq(a.get("values"), Some(&cleaned))
                    }),
                };
                if bad {
                    errors.push(format!(
                        "{path}.tool_attempts must list tools with finite number values"
                    ));
                }
            }
            for key in ["face_ids", "edge_ids"] {
                if let Some(v) = item.get(key) {
                    let ok = v.as_array().is_some_and(|arr| {
                        arr.iter().all(|x| is_exact_int(x).is_some_and(|n| n >= 0))
                    });
                    if !ok {
                        errors.push(format!(
                            "{path}.{key} must be a list of non-negative integers"
                        ));
                    }
                }
            }
            if item
                .get("message")
                .and_then(Value::as_str)
                .is_some_and(|m| m.contains("Engine C:"))
            {
                errors.push(format!("{path}.message must not contain an engine code"));
            }
        }
    }

    let blockers = d
        .get("blockers")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    for blocker_val in blockers {
        let valid = blocker_val
            .as_object()
            .and_then(|b| b.get("code"))
            .and_then(Value::as_str)
            .is_some_and(|c| BLOCKER_CODES.iter().any(|&(k, _)| k == c));
        if !valid {
            errors.push("unregistered blocker code".to_string());
        }
    }

    let files = d
        .get("files")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let tools = d
        .get("tools")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let mut sources: IndexSet<&str> = IndexSet::new();
    for (index, tool_val) in tools.iter().enumerate() {
        let Some(tool) = tool_val.as_object() else {
            errors.push(format!("tools[{index}] must be an object"));
            continue;
        };
        match tool.get("source").and_then(Value::as_str) {
            Some(source) if TOOL_SOURCES.contains(&source) => {
                sources.insert(source);
            }
            _ => {
                errors.push(format!(
                    "tools[{index}].source must be d2o_turret, d2o_spare, d2o_not_available, engine_table, or catalogue"
                ));
            }
        }
    }

    if let Some(quality) = d.get("data_quality").and_then(Value::as_object) {
        let summary_val = quality.get("tool_source");
        if let Some(sv) = summary_val.filter(|v| !v.is_null()) {
            if !matches!(
                sv.as_str(),
                Some("d2o_turret" | "mixed" | "engine_table" | "catalogue_only")
            ) {
                errors.push("invalid data_quality.tool_source".to_string());
            }
        }
        let expected: Option<&str> = if sources.is_empty() {
            None
        } else if sources
            .iter()
            .all(|&s| s == "d2o_turret" || s == "d2o_spare")
        {
            Some("d2o_turret")
        } else if sources.len() == 1 && sources.contains("engine_table") {
            Some("engine_table")
        } else if sources.len() == 1 && sources.contains("catalogue") {
            Some("catalogue_only")
        } else {
            Some("mixed")
        };
        let actual_summary = summary_val.and_then(Value::as_str);
        let summary_matches = match (summary_val, expected) {
            (None | Some(Value::Null), None) => true,
            (Some(Value::String(_)), Some(exp)) => actual_summary == Some(exp),
            _ => false,
        };
        if !summary_matches {
            errors.push("data_quality.tool_source must agree with tools[].source".to_string());
        }
    }

    let purchases = d
        .get("tools_to_procure")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    for purchase_val in purchases {
        let Some(purchase) = purchase_val.as_object() else {
            errors.push("procurement item requires tool, reason, and spec".to_string());
            continue;
        };
        let has_basics = purchase
            .get("tool")
            .and_then(Value::as_str)
            .is_some_and(|s| !s.is_empty())
            && purchase
                .get("reason")
                .and_then(Value::as_str)
                .is_some_and(|s| !s.is_empty())
            && purchase.get("spec").is_some_and(Value::is_object);
        if !has_basics {
            errors.push("procurement item requires tool, reason, and spec".to_string());
        } else if purchase.get("source").and_then(Value::as_str) == Some("d2o_not_available") {
            if !purchase
                .get("tool_key")
                .and_then(Value::as_str)
                .is_some_and(|s| !s.is_empty())
            {
                errors
                    .push("a not-available procurement item requires the D2O tool_key".to_string());
            }
        } else if purchase
            .get("source")
            .map(|v| v.as_str() != Some("catalogue"))
            .unwrap_or(false)
        {
            errors.push("procurement source must be catalogue or d2o_not_available".to_string());
        } else {
            let spec = purchase["spec"].as_object().unwrap();
            if spec.get("stocked") != Some(&Value::Bool(false))
                || spec.get("source").and_then(Value::as_str) != Some("standard catalogue")
            {
                errors.push(
                    "procurement spec requires stocked=false and standard catalogue source"
                        .to_string(),
                );
            }
        }
    }

    let warnings = d
        .get("warnings")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let deviations = d
        .get("deviations")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let features = d
        .get("features")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let feature_ids: IndexSet<&str> = features
        .iter()
        .filter_map(|f| f.as_object())
        .filter_map(|f| f.get("feature_id").and_then(Value::as_str))
        .collect();

    let has_warning = |code: &str| -> bool {
        warnings
            .iter()
            .filter_map(Value::as_object)
            .any(|w| w.get("code").and_then(Value::as_str) == Some(code))
    };

    for item_val in deviations {
        let mut stripped_map: Option<JsonMap<String, Value>> = None;
        if let Some(orig) = item_val.as_object() {
            for key in ["face_ids", "edge_ids"] {
                if let Some(v) = orig.get(key) {
                    let ok = v.as_array().is_some_and(|arr| {
                        arr.iter().all(|x| is_exact_int(x).is_some_and(|n| n >= 0))
                    });
                    if !ok {
                        errors.push(format!(
                            "deviation {key} must be a list of non-negative integers"
                        ));
                    }
                }
            }
            if orig.get("kind").and_then(Value::as_str) != Some("internal_corner_radius") {
                let mut filtered = JsonMap::new();
                for (k, v) in orig {
                    if k != "face_ids" && k != "edge_ids" {
                        filtered.insert(k.clone(), v.clone());
                    }
                }
                stripped_map = Some(filtered);
            }
        }
        let item_opt = stripped_map.as_ref().or_else(|| item_val.as_object());
        let kind_str = item_opt.and_then(|m| m.get("kind")).and_then(Value::as_str);

        if let Some(item) = item_opt {
            if kind_str == Some("knurl_profile_not_simulated") {
                let keys = [
                    "feature_id",
                    "kind",
                    "z0_mm",
                    "z1_mm",
                    "pitch_mm",
                    "blank_diameter_mm",
                    "profile_checked",
                    "forming_force_checked",
                    "blank_diameter_source",
                ];
                let item_fid = item.get("feature_id");
                let feature = features.iter().filter_map(Value::as_object).find(|f| {
                    f.get("kind").and_then(Value::as_str) == Some("knurl")
                        && py_val_eq(f.get("feature_id"), item_fid)
                });
                let mut valid = keys_equal(item, &keys)
                    && feature.is_some()
                    && item.get("feature_id").is_some_and(Value::is_string)
                    && item.get("profile_checked") == Some(&Value::Bool(false))
                    && item.get("forming_force_checked") == Some(&Value::Bool(false))
                    && item
                        .get("blank_diameter_source")
                        .and_then(Value::as_str)
                        .is_some_and(|s| !s.is_empty());
                if valid {
                    let feat = feature.unwrap();
                    let nums = ["z0_mm", "z1_mm", "pitch_mm", "blank_diameter_mm"];
                    valid = all_finite_keys(item, &nums)
                        && get_f(item, "z0_mm") < get_f(item, "z1_mm")
                        && get_f(item, "pitch_mm") > 0.0
                        && get_f(item, "blank_diameter_mm") > 0.0
                        && [
                            "z0_mm",
                            "z1_mm",
                            "pitch_mm",
                            "blank_diameter_mm",
                            "blank_diameter_source",
                        ]
                        .iter()
                        .all(|k| py_val_eq(item.get(*k), feat.get(*k)));
                }
                if !valid {
                    errors.push("invalid knurl deviation".to_string());
                }
                let warn_ok = warnings.iter().filter_map(Value::as_object).any(|w| {
                    w.get("code").and_then(Value::as_str) == Some("knurl_profile_not_simulated")
                        && w.get("feature_ids")
                            .and_then(Value::as_array)
                            .is_some_and(|arr| arr.iter().any(|x| py_val_eq(Some(x), item_fid)))
                });
                if !warn_ok {
                    errors.push(
                        "knurl deviations require knurl_profile_not_simulated warning".to_string(),
                    );
                }
                continue;
            }

            if kind_str.is_some_and(|k| PART_GROOVE_KINDS.contains(&k)) {
                let numbers = [
                    "width_mm",
                    "depth_mm",
                    "z_from_mm",
                    "z_to_mm",
                    "corner_z_mm",
                    "corner_diameter_mm",
                    "floor_diameter_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && item.get("corner_feature_id").is_some_and(Value::is_string)
                    && all_finite_keys(item, &numbers);
                if valid {
                    valid = get_f(item, "width_mm") > 0.0
                        && get_f(item, "depth_mm") > 0.0
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && get_f(item, "floor_diameter_mm") > 0.0
                        && get_f(item, "floor_diameter_mm") < get_f(item, "corner_diameter_mm");
                }
                if !valid {
                    errors.push("invalid part groove deviation".to_string());
                }
                if !has_warning("part_groove_added") {
                    errors.push(
                        "part groove deviations require part_groove_added warning".to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("relief_standard") {
                let numbers = [
                    "drawn_width_mm",
                    "drawn_depth_mm",
                    "width_mm",
                    "depth_mm",
                    "z_from_mm",
                    "z_to_mm",
                    "corner_z_mm",
                    "corner_diameter_mm",
                    "floor_diameter_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && item.get("corner_feature_id").is_some_and(Value::is_string)
                    && item.get("tool_key").is_some_and(Value::is_string)
                    && all_finite_keys(item, &numbers);
                if valid {
                    valid = get_f(item, "drawn_width_mm") > 0.0
                        && get_f(item, "width_mm") >= get_f(item, "drawn_width_mm")
                        && get_f(item, "depth_mm") > 0.0
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && (get_f(item, "z_to_mm")
                            - get_f(item, "z_from_mm")
                            - get_f(item, "width_mm"))
                        .abs()
                            < 1e-5
                        && get_f(item, "floor_diameter_mm") > 0.0
                        && get_f(item, "floor_diameter_mm")
                            <= get_f(item, "corner_diameter_mm") + 1e-6;
                }
                let shoulder = [
                    "shoulder_diameter_mm",
                    "drawn_shoulder_length_mm",
                    "shoulder_length_mm",
                ];
                if valid && shoulder.iter().any(|k| item.contains_key(*k)) {
                    // step-classifier#270: the cylinder beside the relief, drawn and made length.
                    valid = item
                        .get("shoulder_feature_id")
                        .is_some_and(Value::is_string)
                        && shoulder.iter().all(|k| _finite(item.get(*k), true))
                        && get_f(item, "shoulder_length_mm")
                            <= get_f(item, "drawn_shoulder_length_mm") + 1e-6;
                }
                if !valid {
                    errors.push("invalid relief standard deviation".to_string());
                }
                if !has_warning("relief_standard_applied") {
                    errors.push(
                        "relief standard deviations require relief_standard_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("socket_standard_depth") {
                let numbers = [
                    "modelled_depth_mm",
                    "reamer_reach_mm",
                    "small_diameter_mm",
                    "made_small_diameter_mm",
                    "z_from_mm",
                    "z_to_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && all_finite_keys(item, &numbers);
                if valid {
                    valid = get_f(item, "reamer_reach_mm") > 0.0
                        && get_f(item, "reamer_reach_mm") < get_f(item, "modelled_depth_mm")
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && get_f(item, "small_diameter_mm") < get_f(item, "made_small_diameter_mm");
                }
                if !valid {
                    errors.push("invalid socket depth deviation".to_string());
                }
                if !has_warning("socket_standard_depth_applied") {
                    errors.push(
                        "socket depth deviations require socket_standard_depth_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("unreachable_stock_stays") {
                let numbers = [
                    "from_diameter_mm",
                    "to_diameter_mm",
                    "depth_mm",
                    "z_from_mm",
                    "z_to_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && all_finite_keys(item, &numbers);
                if valid {
                    valid = get_f(item, "from_diameter_mm") > 0.0
                        && get_f(item, "from_diameter_mm") < get_f(item, "to_diameter_mm")
                        && get_f(item, "depth_mm") > 0.0
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm");
                }
                if !valid {
                    errors.push("invalid unreachable stock deviation".to_string());
                }
                if !has_warning("unreachable_stock_stays_applied") {
                    errors.push(
                        "unreachable stock deviations require unreachable_stock_stays_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("tap_drill_depth") {
                // step-classifier#221: the deeper tap drill of a blind tapped hole.
                let numbers = [
                    "drill_diameter_mm",
                    "modelled_full_diameter_depth_mm",
                    "made_full_diameter_depth_mm",
                    "modelled_apex_depth_mm",
                    "made_apex_depth_mm",
                    "extra_depth_mm",
                    "z_from_mm",
                    "z_to_mm",
                ];
                let mut valid = item.get("feature_id").is_some_and(Value::is_string)
                    && item.get("designation").is_some_and(Value::is_string)
                    && all_finite_keys(item, &numbers);
                if valid {
                    valid = get_f(item, "extra_depth_mm") > 0.0
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && get_f(item, "made_full_diameter_depth_mm")
                            > get_f(item, "modelled_full_diameter_depth_mm")
                        && get_f(item, "made_apex_depth_mm")
                            > get_f(item, "modelled_apex_depth_mm");
                }
                if !valid {
                    errors.push("invalid tap drill depth deviation".to_string());
                }
                if !has_warning("tap_drill_depth_applied") {
                    errors.push(
                        "tap drill depth deviations require tap_drill_depth_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("drill_point_bottom") {
                // drill_point_bottom_v1 (PT-008117): the drill point below a flat drawn bottom that no tool makes.
                let numbers = [
                    "drill_diameter_mm",
                    "point_angle_deg",
                    "full_diameter_depth_mm",
                    "point_length_mm",
                    "made_apex_depth_mm",
                    "z_from_mm",
                    "z_to_mm",
                    "floor_z_mm",
                ];
                let mut valid = item.get("feature_id").is_some_and(Value::is_string)
                    && all_finite_keys(item, &numbers);
                if valid {
                    valid = get_f(item, "drill_diameter_mm") > 0.0
                        && get_f(item, "point_angle_deg") > 0.0
                        && get_f(item, "point_angle_deg") < 180.0
                        && get_f(item, "point_length_mm") > 0.0
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && get_f(item, "made_apex_depth_mm")
                            > get_f(item, "full_diameter_depth_mm")
                        && get_f(item, "full_diameter_depth_mm") > 0.0;
                }
                if !valid {
                    errors.push("invalid drill point bottom deviation".to_string());
                }
                if !has_warning("drill_point_bottom_applied") {
                    errors.push(
                        "drill point bottom deviations require drill_point_bottom_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("drilled_bore_size") {
                let numbers = [
                    "nominal_diameter_mm",
                    "made_diameter_mm",
                    "z_from_mm",
                    "z_to_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && all_finite_keys(item, &numbers)
                    && item
                        .get("tolerance_mm")
                        .and_then(Value::as_array)
                        .is_some_and(|arr| arr.len() == 2);
                if valid {
                    let tol = item["tolerance_mm"].as_array().unwrap();
                    let (Some(low), Some(high)) = (num_f64(&tol[0]), num_f64(&tol[1])) else {
                        valid = false;
                        // fall through
                        if !valid {
                            errors.push("invalid drilled bore size deviation".to_string());
                        }
                        if !has_warning("drilled_bore_size_applied") {
                            errors.push(
                                "drilled bore size deviations require drilled_bore_size_applied warning"
                                    .to_string(),
                            );
                        }
                        continue;
                    };
                    let change =
                        get_f(item, "made_diameter_mm") - get_f(item, "nominal_diameter_mm");
                    valid = get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && change != 0.0
                        && low - 1e-9 <= change
                        && change <= high + 1e-9;
                }
                if !valid {
                    errors.push("invalid drilled bore size deviation".to_string());
                }
                if !has_warning("drilled_bore_size_applied") {
                    errors.push(
                        "drilled bore size deviations require drilled_bore_size_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("centre_hole_standard") {
                let numbers = [
                    "pilot_diameter_mm",
                    "modelled_pilot_diameter_mm",
                    "modelled_pilot_depth_mm",
                    "pilot_depth_mm",
                    "z_from_mm",
                    "z_to_mm",
                    "modelled_z_from_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && all_finite_keys(item, &numbers);
                if valid {
                    // The mouth is the end of the standard hole away from the modelled bottom; a setup-2 row opens to -Z.
                    // A 60 degree cone without a pilot (step-classifier#211): the drill adds its pilot below the cone, so
                    // the standard hole is the deeper one. Else the modelled pilot is the deeper one.
                    let (low, high) = (get_f(item, "z_from_mm"), get_f(item, "z_to_mm"));
                    let bottom = get_f(item, "modelled_z_from_mm");
                    let (mouth, tip) = if (high - bottom).abs() >= (low - bottom).abs() {
                        (high, low)
                    } else {
                        (low, high)
                    };
                    let cone = get_f(item, "modelled_pilot_diameter_mm") == 0.0
                        && get_f(item, "modelled_pilot_depth_mm") == 0.0;
                    let same_side = (tip - mouth) * (bottom - mouth) > 0.0;
                    valid = low < high
                        && same_side
                        && get_f(item, "pilot_depth_mm") > 0.0
                        && get_f(item, "pilot_diameter_mm") > 0.0
                        && if cone {
                            (bottom - mouth).abs() < (tip - mouth).abs()
                        } else {
                            get_f(item, "pilot_depth_mm") < get_f(item, "modelled_pilot_depth_mm")
                                && (tip - mouth).abs() < (bottom - mouth).abs()
                        };
                }
                if !valid {
                    errors.push("invalid centre hole deviation".to_string());
                }
                if !has_warning("centre_hole_standard_applied") {
                    errors.push(
                        "centre hole deviations require centre_hole_standard_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("thread_profile") {
                let numbers = [
                    "pitch_mm",
                    "measured_flank_angle_deg",
                    "standard_flank_angle_deg",
                    "measured_major_diameter_mm",
                    "standard_major_diameter_mm",
                    "measured_minor_diameter_mm",
                    "standard_minor_diameter_mm",
                    "z_from_mm",
                    "z_to_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && item.get("designation").is_some_and(Value::is_string)
                    && matches!(item.get("side").and_then(Value::as_str), Some("od" | "id"))
                    && all_finite_keys(item, &numbers);
                if valid {
                    // The flank angle or the depth (the root diameter, d2o#1309) differs from the standard profile.
                    // 60: ISO metric; 30: ISO 2904 trapezoidal (step-classifier#290).
                    let std_angle = get_f(item, "standard_flank_angle_deg");
                    valid = get_f(item, "pitch_mm") > 0.0
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && (std_angle == 60.0 || std_angle == 30.0)
                        && (get_f(item, "measured_flank_angle_deg") != std_angle
                            || get_f(item, "measured_minor_diameter_mm")
                                != get_f(item, "standard_minor_diameter_mm")
                            || get_f(item, "measured_major_diameter_mm")
                                != get_f(item, "standard_major_diameter_mm"))
                        && get_f(item, "standard_minor_diameter_mm") > 0.0
                        && get_f(item, "standard_minor_diameter_mm")
                            < get_f(item, "standard_major_diameter_mm");
                }
                if !valid {
                    errors.push("invalid thread profile deviation".to_string());
                }
                if !has_warning("thread_profile_standard_applied") {
                    errors.push(
                        "thread profile deviations require thread_profile_standard_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("worm_profile") {
                // step-classifier#217: the standard ZA worm in place of a modeled worm profile.
                let numbers = [
                    "module_mm",
                    "lead_mm",
                    "measured_axial_flank_angle_deg",
                    "standard_axial_flank_angle_deg",
                    "measured_tip_diameter_mm",
                    "standard_tip_diameter_mm",
                    "measured_root_diameter_mm",
                    "standard_root_diameter_mm",
                    "standard_axial_tooth_thickness_mm",
                    "pitch_diameter_mm",
                    "z_from_mm",
                    "z_to_mm",
                ];
                let mut valid = item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                    && item.get("designation").is_some_and(Value::is_string)
                    && item.get("side").and_then(Value::as_str) == Some("od")
                    && all_finite_keys(item, &numbers);
                if valid {
                    valid = get_f(item, "module_mm") > 0.0
                        && get_f(item, "z_from_mm") < get_f(item, "z_to_mm")
                        && get_f(item, "standard_axial_flank_angle_deg") == 20.0
                        && get_f(item, "standard_root_diameter_mm") > 0.0
                        && get_f(item, "standard_root_diameter_mm")
                            < get_f(item, "standard_tip_diameter_mm");
                }
                if !valid {
                    errors.push("invalid worm profile deviation".to_string());
                }
                if !has_warning("worm_profile_standard_applied") {
                    errors.push(
                        "worm profile deviations require worm_profile_standard_applied warning"
                            .to_string(),
                    );
                }
                continue;
            }

            if kind_str == Some("groove_width") {
                let expected_keys = [
                    "feature_id",
                    "kind",
                    "nominal_width_mm",
                    "produced_width_mm",
                    "width_tolerance_mm",
                    "tolerance_source",
                ];
                let mut valid = keys_equal(item, &expected_keys)
                    && item
                        .get("feature_id")
                        .and_then(Value::as_str)
                        .is_some_and(|s| feature_ids.contains(s))
                    && item
                        .get("tolerance_source")
                        .and_then(Value::as_str)
                        .is_some_and(|s| !s.is_empty())
                    && item
                        .get("width_tolerance_mm")
                        .and_then(Value::as_array)
                        .is_some_and(|arr| arr.len() == 2);
                if valid {
                    let tol = item["width_tolerance_mm"].as_array().unwrap();
                    let vals_ok = _finite(item.get("nominal_width_mm"), false)
                        && _finite(item.get("produced_width_mm"), false)
                        && _finite(Some(&tol[0]), false)
                        && _finite(Some(&tol[1]), false);
                    if vals_ok {
                        let nominal = get_f(item, "nominal_width_mm");
                        let produced = get_f(item, "produced_width_mm");
                        let low = num_f64(&tol[0]).unwrap();
                        let high = num_f64(&tol[1]).unwrap();
                        valid = low <= 0.0
                            && high >= 0.0
                            && nominal > 0.0
                            && nominal < produced
                            && produced <= nominal + high + 1e-9;
                    } else {
                        valid = false;
                    }
                }
                if !valid {
                    errors.push("invalid groove width deviation".to_string());
                }
                continue;
            }
        }

        // Fallback: internal_corner_radius
        let req_keys = ["feature_id", "kind", "radius_mm", "allowance_mm"];
        let allowed_keys = [
            "feature_id",
            "kind",
            "radius_mm",
            "allowance_mm",
            "source_feature_ids",
            "corner_z_mm",
            "corner_diameter_mm",
            "face_ids",
            "edge_ids",
            "setup_id",
            "relief_groove_available",
            "relief_groove_unavailable_reason",
        ];
        let mut valid = item_opt.is_some_and(|item| {
            req_keys.iter().all(|k| item.contains_key(*k))
                && item.keys().all(|k| allowed_keys.contains(&k.as_str()))
                && item
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|s| feature_ids.contains(s))
                && item.get("kind").and_then(Value::as_str) == Some("internal_corner_radius")
                && match item.get("source_feature_ids") {
                    None => true,
                    Some(v) => v.as_array().is_some_and(|arr| {
                        arr.iter()
                            .all(|f| f.as_str().is_some_and(|s| feature_ids.contains(s)))
                    }),
                }
                && match item.get("relief_groove_available") {
                    None => true,
                    Some(v) => v.is_boolean(),
                }
                && match item.get("relief_groove_unavailable_reason") {
                    None | Some(Value::Null) => true,
                    Some(Value::String(s)) => !s.is_empty(),
                    _ => false,
                }
        });
        if valid {
            let item = item_opt.unwrap();
            let mut vals: Vec<Option<&Value>> =
                vec![item.get("radius_mm"), item.get("allowance_mm")];
            for k in ["corner_z_mm", "corner_diameter_mm"] {
                if item.contains_key(k) {
                    vals.push(item.get(k));
                }
            }
            valid = vals.iter().all(|v| _finite(*v, false))
                && get_f(item, "radius_mm") > 0.0
                && get_f(item, "radius_mm") <= get_f(item, "allowance_mm");
        }
        if !valid {
            errors.push("invalid internal corner deviation".to_string());
        }
    }

    if deviations.iter().any(|dev| {
        dev.as_object()
            .and_then(|m| m.get("kind"))
            .and_then(Value::as_str)
            == Some("internal_corner_radius")
    }) && !has_warning("internal_corner_radius_applied")
    {
        errors.push("corner deviations require internal_corner_radius_applied warning".to_string());
    }
    if deviations.iter().any(|dev| {
        dev.as_object()
            .and_then(|m| m.get("kind"))
            .and_then(Value::as_str)
            == Some("groove_width")
    }) && !has_warning("groove_width_applied")
    {
        errors.push("groove deviations require groove_width_applied warning".to_string());
    }

    let codes: IndexSet<Option<&str>> = warnings
        .iter()
        .filter_map(Value::as_object)
        .map(|w| w.get("code").and_then(Value::as_str))
        .collect();
    let kinds: IndexSet<String> = purchases
        .iter()
        .filter_map(Value::as_object)
        .map(|p| match p.get("source") {
            Some(Value::String(s)) => s.clone(),
            Some(other) => other.to_string(),
            None => "catalogue".to_string(),
        })
        .collect();
    if kinds.contains("catalogue") && !codes.contains(&Some("tool_procurement_required")) {
        errors.push("procurement list requires tool_procurement_required warning".to_string());
    }
    if kinds.contains("d2o_not_available") && !codes.contains(&Some("tool_not_available_used")) {
        errors.push(
            "a not-available procurement item requires tool_not_available_used warning".to_string(),
        );
    }

    let purchase_ids: IndexSet<&str> = purchases
        .iter()
        .filter_map(Value::as_object)
        .filter_map(|p| p.get("tool").and_then(Value::as_str))
        .collect();
    for tool_val in tools {
        if let Some(tool) = tool_val.as_object() {
            if let Some(src) = tool
                .get("source")
                .and_then(Value::as_str)
                .filter(|&s| s == "catalogue" || s == "d2o_not_available")
            {
                let has_purchase = tool
                    .get("tool_key")
                    .and_then(Value::as_str)
                    .is_some_and(|k| purchase_ids.contains(k));
                if !has_purchase {
                    errors.push(format!(
                        "{src} tool source requires a tools_to_procure item"
                    ));
                }
            }
        }
    }

    if let Some(ta) = d.get("tool_availability") {
        errors.extend(_tool_availability_errors(ta));
    }
    errors.extend(_tailstock_errors(d));
    if let Some(sp) = d.get("section_profile") {
        errors.extend(_section_profile_errors(sp));
    }

    for entry_val in files {
        let Some(entry) = entry_val.as_object() else {
            errors.push("file must be an object".to_string());
            continue;
        };
        let sha_ok = entry
            .get("sha256")
            .and_then(Value::as_str)
            .is_some_and(|s| s.len() == 64 && s.bytes().all(|b| b.is_ascii_hexdigit()));
        if !sha_ok {
            errors.push("file missing or invalid sha256".to_string());
        }
        let size_ok = entry
            .get("size_bytes")
            .and_then(is_exact_int)
            .is_some_and(|n| n >= 0);
        if !size_ok {
            errors.push("file missing or invalid size_bytes".to_string());
        }
    }

    let programs = d
        .get("programs")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let operations = d
        .get("operations")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let mut seen_setups: IndexSet<String> = IndexSet::new();
    let mut seen_numbers: IndexSet<i64> = IndexSet::new();

    for (index, program_val) in programs.iter().enumerate() {
        let path = format!("programs[{index}]");
        let Some(program) = program_val.as_object() else {
            errors.push(format!("{path} must be an object"));
            continue;
        };
        let setup_id = program.get("setup_id").and_then(Value::as_str);
        if setup_id.is_none_or(|s| s.is_empty() || seen_setups.contains(s)) {
            errors.push(format!("{path} requires a unique setup_id"));
        } else {
            seen_setups.insert(setup_id.unwrap().to_string());
        }
        let number = program.get("program_number").and_then(is_exact_int);
        if number.is_none_or(|n| !(1..=9999).contains(&n) || seen_numbers.contains(&n)) {
            errors.push(format!(
                "{path} requires a unique program_number within 1..9999"
            ));
        } else {
            seen_numbers.insert(number.unwrap());
        }
        let expected_ops: Vec<Value> = operations
            .iter()
            .filter_map(Value::as_object)
            .filter(|op| op.get("setup_id") == program.get("setup_id"))
            .map(|op| op.get("op_id").cloned().unwrap_or(Value::Null))
            .collect();
        let ids = program.get("operation_ids").and_then(Value::as_array);
        let ids_match = ids.is_some_and(|arr| {
            !arr.is_empty()
                && arr.len() == expected_ops.len()
                && arr
                    .iter()
                    .zip(expected_ops.iter())
                    .all(|(a, b)| py_val_eq(Some(a), Some(b)))
        });
        if !ids_match {
            errors.push(format!(
                "{path}.operation_ids must list every setup operation in order"
            ));
        }
        let ranges = program
            .get("operation_line_ranges")
            .and_then(Value::as_array);
        let line_count = program.get("line_count").and_then(is_exact_int);
        if line_count.is_none_or(|lc| lc < 1) {
            errors.push(format!("{path}.line_count must be a positive integer"));
        }
        if ranges.is_none()
            || ranges.is_some_and(|r| r.is_empty())
            || ids.is_none()
            || ranges.unwrap().len() != ids.unwrap().len()
        {
            errors.push(format!(
                "{path}.operation_line_ranges must match operation_ids"
            ));
        } else {
            let mut next_line: i64 = 1;
            for (oid, block_val) in ids.unwrap().iter().zip(ranges.unwrap().iter()) {
                let Some(block) = block_val.as_object() else {
                    errors.push(format!("{path} operation line range must be an object"));
                    continue;
                };
                let first = block.get("first_line").and_then(is_exact_int);
                let last = block.get("last_line").and_then(is_exact_int);
                if !py_val_eq(block.get("op_id"), Some(oid))
                    || first.is_none()
                    || last.is_none()
                    || first.unwrap() != next_line
                    || last.unwrap() < first.unwrap()
                {
                    errors.push(format!(
                        "{path} operation line ranges must be ordered and contiguous"
                    ));
                }
                if let Some(l) = last {
                    next_line = l + 1;
                }
            }
            if let Some(lc) = line_count {
                if next_line != lc + 1 {
                    errors.push(format!(
                        "{path} operation line ranges must cover the complete file"
                    ));
                }
            }
        }
        let seconds_ok = program
            .get("cycle_time_s")
            .and_then(num_f64)
            .is_some_and(|s| s.is_finite() && s >= 0.0);
        if !seconds_ok {
            errors.push(format!(
                "{path}.cycle_time_s must be finite and nonnegative"
            ));
        }
        if program.get("manual_stage_boundary") != Some(&Value::Bool(index > 0)) {
            errors.push(format!(
                "{path}.manual_stage_boundary must identify the next setup"
            ));
        }
    }

    // A quote checked by the fast 2D check (fast_check) has no NC; production requests always do.
    let fast_quote = d
        .get("verification")
        .and_then(Value::as_object)
        .and_then(|v| v.get("fast_check"))
        .is_some_and(Value::is_object);
    if verdict_str == Some("verified") && !(fast_quote && programs.is_empty()) {
        let expected_setups: IndexSet<String> = operations
            .iter()
            .filter_map(Value::as_object)
            .filter_map(|op| op.get("setup_id").and_then(Value::as_str))
            .map(ToString::to_string)
            .collect();
        if seen_setups != expected_setups {
            errors.push("verified result requires one program for each setup".to_string());
        }
    }
    errors
}
