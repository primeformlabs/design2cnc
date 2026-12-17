//! Hard constraints on common tool contracts, before any ranking or motion.
//! Ported 1:1 from `lathe_cam/tooling.py`.

use std::collections::HashSet;

use sc_py::{py_float_repr, JsonMap, Value};

use crate::cam_resources::{finite, DeclaredValue, ToolContract};

pub const _USABLE: [&str; 3] = ["assumed", "measured", "verified"];
pub const _OPTIONAL_UNSET: [&str; 5] = [
    "turret_station",
    "t_code",
    "work_offset",
    "approach",
    "centre_height_mm",
];

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn py_val_str(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => "None".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Some(Value::Number(n)) => {
            if let Some(i) = n.as_i64() {
                i.to_string()
            } else if let Some(u) = n.as_u64() {
                u.to_string()
            } else if let Some(f) = n.as_f64() {
                py_float_repr(f)
            } else {
                n.to_string()
            }
        }
        Some(Value::Array(arr)) => {
            let inner: Vec<String> = arr
                .iter()
                .map(|x| match x {
                    Value::String(s) => format!("'{s}'"),
                    other => py_val_str(Some(other)),
                })
                .collect();
            format!("[{}]", inner.join(", "))
        }
        Some(other) => other.to_string(),
    }
}

fn as_f64_opt(v: Option<&Value>) -> Option<f64> {
    let val = v?;
    match val {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }
}

// py: lathe_cam/tooling.py::known @ 15711b1160ff
pub fn known(value: Option<&DeclaredValue>) -> bool {
    let Some(v) = value else {
        return false;
    };
    matches!(
        v.state.as_str(),
        "assumed" | "declared" | "verified" | "measured" | "confirmed"
    ) && !v.value.is_null()
}

// py: lathe_cam/tooling.py::evaluate_tool_requirements @ 23dd51f3dffd
pub fn evaluate_tool_requirements(
    tool: &ToolContract,
    requirements: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut require = |code: &str, condition: bool| {
        if !condition {
            let mut item = JsonMap::new();
            item.insert("code".to_string(), Value::String(code.to_string()));
            item.insert("tool_id".to_string(), Value::String(tool.tool_id.clone()));
            issues.push(item);
        }
    };
    if let Some(roles) = requirements.get("roles").filter(|v| value_is_truthy(v)) {
        let in_roles = match (tool.role.as_deref(), roles.as_array()) {
            (Some(r), Some(arr)) => arr.iter().any(|x| x.as_str() == Some(r)),
            _ => false,
        };
        require("tool_role_incompatible", in_roles);
    }
    if let Some(material) = requirements.get("material").filter(|v| value_is_truthy(v)) {
        let mat_known = known(Some(&tool.materials));
        let target_class = crate::material_classes::resolve_material(material)
            .ok()
            .map(|mc| mc.name);
        let mat_ok = mat_known
            && match &tool.materials.value {
                Value::Array(arr) => {
                    arr.contains(material)
                        || target_class.as_ref().is_some_and(|tc| {
                            let decls: Vec<String> = arr
                                .iter()
                                .filter_map(|v| v.as_str().map(ToString::to_string))
                                .collect();
                            crate::material_classes::row_material_classes(&decls).contains(tc)
                        })
                }
                Value::String(s) => material.as_str().is_some_and(|m| s.contains(m)),
                _ => false,
            };
        require(
            if !mat_known {
                "material_suitability_unknown"
            } else {
                "material_incompatible"
            },
            mat_ok,
        );
    }
    const LIMIT_EPS: f64 = 1e-6;
    for (field, needed_key) in [
        ("max_depth_mm", "depth_mm"),
        ("reach_mm", "reach_mm"),
        ("maximum_doc", "doc_mm"),
        ("maximum_feed", "feed"),
    ] {
        if let Some(needed) = requirements.get(needed_key).filter(|v| !v.is_null()) {
            let limit = tool.limits.get(field);
            let cond = finite(needed)
                && needed.as_f64().is_some_and(|n| n >= 0.0)
                && known(limit)
                && limit.is_some_and(|l| {
                    finite(&l.value)
                        && l.value
                            .as_f64()
                            .is_some_and(|lv| lv + LIMIT_EPS >= needed.as_f64().unwrap())
                });
            require(&format!("{field}_unresolved_or_exceeded"), cond);
        }
    }
    if requirements.contains_key("entry_diameter_mm") {
        let entry = requirements.get("entry_diameter_mm");
        let limit = tool.limits.get("min_bore_mm");
        let cond = entry.is_some_and(finite)
            && known(limit)
            && limit.is_some_and(|l| {
                finite(&l.value)
                    && l.value
                        .as_f64()
                        .is_some_and(|lv| lv > 0.0 && lv <= entry.unwrap().as_f64().unwrap() + LIMIT_EPS)
            });
        require("minimum_bore_unresolved_or_incompatible", cond);
    }
    if let Some(width) = requirements.get("groove_width_mm").filter(|v| !v.is_null()) {
        let cutter = tool.cutting.parameters.get("groove_width_mm");
        let cond = finite(width)
            && known(cutter)
            && cutter.is_some_and(|c| {
                finite(&c.value)
                    && c.value
                        .as_f64()
                        .is_some_and(|cv| cv > 0.0 && cv <= width.as_f64().unwrap() + LIMIT_EPS)
            });
        require("cutting_width_unresolved_or_incompatible", cond);
    }
    require(
        "tool_reference_unresolved",
        known(Some(&tool.reference_point)),
    );
    if requirements
        .get("finite_cutting_geometry")
        .is_some_and(value_is_truthy)
    {
        require(
            "finite_cutting_geometry_unavailable",
            matches!(
                tool.cutting.representation.as_str(),
                "polygon_zr"
                    | "rounded_polygon_zr"
                    | "circle_zr"
                    | "cylinder"
                    | "drill"
                    | "ball"
                    | "flat_end_mill"
            ),
        );
    }
    if requirements
        .get("holder_geometry")
        .is_some_and(value_is_truthy)
    {
        require(
            "noncutting_geometry_unavailable",
            tool.noncutting.representation != "unknown",
        );
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out
}

// py: lathe_cam/tooling.py::_configured @ 43a9040e8b58
pub fn _configured<'a>(
    config: Option<&'a JsonMap<String, Value>>,
    assembly_id: Option<&str>,
    name: &str,
) -> Option<&'a JsonMap<String, Value>> {
    let config = config.filter(|c| !c.is_empty())?;
    let aid = assembly_id.filter(|s| !s.is_empty())?;
    let field = config
        .get("tools")
        .and_then(Value::as_object)?
        .get(aid)
        .and_then(Value::as_object)?
        .get("fields")
        .and_then(Value::as_object)?
        .get(name)
        .and_then(Value::as_object)?;
    let state = field.get("state").and_then(Value::as_str)?;
    if _USABLE.contains(&state) && field.get("value").is_some_and(|v| !v.is_null()) {
        return Some(field);
    }
    None
}

// py: lathe_cam/tooling.py::_stations @ f923b4cd06bc
pub fn _stations(machine: Option<&JsonMap<String, Value>>) -> i64 {
    let raw = machine
        .and_then(|m| m.get("turret"))
        .and_then(Value::as_object)
        .and_then(|t| t.get("stations"))
        .filter(|v| value_is_truthy(v));
    let count = match raw {
        None => 8,
        Some(Value::Number(n)) => n
            .as_i64()
            .or_else(|| n.as_f64().map(|f| f as i64))
            .unwrap_or(8),
        Some(Value::String(s)) => s.trim().parse::<i64>().unwrap_or(8),
        _ => 8,
    };
    if count > 0 {
        count
    } else {
        8
    }
}

// py: lathe_cam/tooling.py::parse_production_tcode @ ecc13c495cce
pub fn parse_production_tcode(token: Option<&Value>, stations: i64) -> JsonMap<String, Value> {
    let raw_str = match token {
        None | Some(Value::Null) => String::new(),
        Some(v) if !value_is_truthy(v) => String::new(),
        Some(v) => py_val_str(Some(v)),
    };
    let text = raw_str.to_uppercase().replace('T', "");
    if text.is_empty() || !text.chars().all(|c| c.is_ascii_digit()) || !matches!(text.len(), 2 | 4)
    {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("incompatible".to_string()),
        );
        out.insert("station".to_string(), Value::Null);
        out.insert(
            "issue".to_string(),
            Value::String("T-code is not a station word".to_string()),
        );
        return out;
    }
    let station: i64 = text[..2].parse().unwrap_or(0);
    let offset: i64 = if text.len() == 4 {
        text[2..].parse().unwrap_or(0)
    } else {
        station
    };
    if station < 1 || station > stations {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("incompatible".to_string()),
        );
        out.insert("station".to_string(), Value::from(station));
        out.insert(
            "issue".to_string(),
            Value::String(format!("station {station} is outside 1-{stations}")),
        );
        return out;
    }
    if offset != station {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("incompatible".to_string()),
        );
        out.insert("station".to_string(), Value::from(station));
        out.insert(
            "issue".to_string(),
            Value::String(format!(
                "T-code offset {offset} does not match station {station}"
            )),
        );
        return out;
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert("status".to_string(), Value::String("valid".to_string()));
    out.insert("station".to_string(), Value::from(station));
    out.insert("issue".to_string(), Value::Null);
    out
}

// py: lathe_cam/tooling.py::validate_production_stations @ 69516525bd7c
pub fn validate_production_stations(
    assignments: &[JsonMap<String, Value>],
    machine: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let stations = _stations(machine);
    let mut seen: std::collections::HashMap<i64, Value> = std::collections::HashMap::new();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    for item in assignments {
        let token = item
            .get("t_code")
            .filter(|v| value_is_truthy(v))
            .or_else(|| item.get("posted_t_code").filter(|v| value_is_truthy(v)))
            .or_else(|| item.get("tool_id").filter(|v| value_is_truthy(v)));
        let parsed = parse_production_tcode(token, stations);
        let station = parsed.get("station").and_then(Value::as_i64);
        let identity = item
            .get("assembly_id")
            .filter(|v| value_is_truthy(v))
            .or_else(|| item.get("tool_id").filter(|v| value_is_truthy(v)))
            .or(token)
            .cloned()
            .unwrap_or(Value::Null);
        if !parsed.get("ok").and_then(Value::as_bool).unwrap_or(false) {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("station_incompatible".to_string()),
            );
            issue.insert("tool".to_string(), identity);
            issue.insert(
                "issue".to_string(),
                parsed.get("issue").cloned().unwrap_or(Value::Null),
            );
            issues.push(issue);
            continue;
        }
        if let Some(st) = station {
            if let Some(previous) = seen.get(&st) {
                if previous != &identity {
                    let mut issue = JsonMap::new();
                    issue.insert(
                        "code".to_string(),
                        Value::String("duplicate_station".to_string()),
                    );
                    issue.insert("station".to_string(), Value::from(st));
                    issue.insert(
                        "tools".to_string(),
                        Value::Array(vec![previous.clone(), identity]),
                    );
                    issues.push(issue);
                }
            } else {
                seen.insert(st, identity);
            }
        }
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out.insert("stations".to_string(), Value::from(stations));
    out
}

// py: lathe_cam/tooling.py::assess_tool_suitability @ 518446033f3c
pub fn assess_tool_suitability(
    operation: &JsonMap<String, Value>,
    catalogue_row: Option<&JsonMap<String, Value>>,
    config: Option<&JsonMap<String, Value>>,
    machine: Option<&JsonMap<String, Value>>,
    phase: &str,
    assigned_stations: Option<&[i64]>,
) -> JsonMap<String, Value> {
    let empty = JsonMap::new();
    let row = catalogue_row.unwrap_or(&empty);
    let assembly_id = row.get("assembly_id").and_then(Value::as_str);
    let role = operation.get("role").and_then(Value::as_str);
    let mut missing: Vec<String> = Vec::new();
    let mut required: Vec<JsonMap<String, Value>> = Vec::new();
    let mut incompatibilities: Vec<JsonMap<String, Value>> = Vec::new();

    let mut gap = |field: &str, reason: &str| {
        if _OPTIONAL_UNSET.contains(&field) && phase != "production_nc" {
            return;
        }
        missing.push(field.to_string());
        let mut r = JsonMap::new();
        r.insert("field".to_string(), Value::String(field.to_string()));
        r.insert("reason".to_string(), Value::String(reason.to_string()));
        required.push(r);
    };

    let mut reject = |code: &str, reason: String| {
        let mut inc = JsonMap::new();
        inc.insert("code".to_string(), Value::String(code.to_string()));
        inc.insert("reason".to_string(), Value::String(reason));
        incompatibilities.push(inc);
    };

    if row.is_empty() {
        let mut req_item = JsonMap::new();
        req_item.insert(
            "field".to_string(),
            Value::String("catalogue_tool".to_string()),
        );
        req_item.insert(
            "reason".to_string(),
            Value::String("no inventory tool was supplied".to_string()),
        );
        let mut inc_item = JsonMap::new();
        inc_item.insert(
            "code".to_string(),
            Value::String("no_candidate".to_string()),
        );
        inc_item.insert(
            "reason".to_string(),
            Value::String("no inventory tool was supplied".to_string()),
        );
        let mut station = JsonMap::new();
        station.insert(
            "status".to_string(),
            Value::String("missing_configuration".to_string()),
        );
        station.insert("issue".to_string(), Value::String("no tool".to_string()));
        return _suitability(
            "missing_configuration",
            Some(operation),
            None,
            vec!["catalogue_tool".to_string()],
            vec![req_item],
            vec![inc_item],
            station,
            false,
            "unknown",
        );
    }

    if let Some(role_s) = role.filter(|s| !s.is_empty()) {
        if row.get("role").and_then(Value::as_str) != Some(role_s) {
            reject(
                "role",
                format!("role {} is not {role_s}", py_val_str(row.get("role"))),
            );
        }
    }

    if let Some(material) = operation.get("material").filter(|v| value_is_truthy(v)) {
        let materials = row
            .get("materials")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        if !materials.is_empty() && !materials.contains(material) {
            reject(
                "material",
                format!(
                    "material {} is not in {}",
                    py_val_str(Some(material)),
                    py_val_str(Some(&Value::Array(materials)))
                ),
            );
        } else if materials.is_empty() {
            let claimed = _configured(config, assembly_id, "material_suitability");
            if claimed.is_none() {
                gap(
                    "material_suitability",
                    "catalogue does not state material suitability",
                );
            } else if claimed.and_then(|c| c.get("value")) != Some(material) {
                reject(
                    "material",
                    format!(
                        "configured material {} is not {}",
                        py_val_str(claimed.and_then(|c| c.get("value"))),
                        py_val_str(Some(material))
                    ),
                );
            }
        }
    }

    let documented_diameter = row.get("drill_dia_mm").filter(|v| !v.is_null());
    let needed_diameter = operation.get("diameter_mm").filter(|v| !v.is_null());
    if let (Some(doc_d), Some(need_d)) =
        (as_f64_opt(documented_diameter), as_f64_opt(needed_diameter))
    {
        let fit = operation
            .get("diameter_fit")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("equal");
        if fit == "pilot" && !(doc_d > 0.0 && doc_d < need_d) {
            reject(
                "diameter",
                format!(
                    "documented drill diameter {} mm cannot pilot a {} mm bore",
                    py_float_repr(doc_d),
                    py_float_repr(need_d)
                ),
            );
        } else if fit == "equal" && (doc_d - need_d).abs() > 1e-6 {
            reject(
                "diameter",
                format!(
                    "documented diameter {} mm does not match {} mm",
                    py_float_repr(doc_d),
                    py_float_repr(need_d)
                ),
            );
        } else if fit == "enter" && doc_d >= need_d {
            reject(
                "diameter",
                format!(
                    "documented bar diameter {} mm cannot enter {} mm",
                    py_float_repr(doc_d),
                    py_float_repr(need_d)
                ),
            );
        }
    }

    let bar = row.get("bar_od_mm").filter(|v| !v.is_null());
    let entry = operation.get("entry_diameter_mm").filter(|v| !v.is_null());
    if let (Some(bar_v), Some(entry_v)) = (as_f64_opt(bar), as_f64_opt(entry)) {
        if bar_v >= entry_v {
            reject(
                "entry",
                format!(
                    "bar OD {} mm cannot enter {} mm",
                    py_val_str(bar),
                    py_val_str(entry)
                ),
            );
        }
    }

    let catalogue_min_bore = row.get("min_bore_mm").filter(|v| !v.is_null());
    let configured_min_bore = _configured(config, assembly_id, "min_bore_mm");
    if let (Some(cmb), Some(ent)) = (as_f64_opt(catalogue_min_bore), as_f64_opt(entry)) {
        if cmb > ent + 1e-9 {
            reject(
                "min_bore",
                format!(
                    "minimum bore {} mm is larger than entry {} mm",
                    py_val_str(catalogue_min_bore),
                    py_val_str(entry)
                ),
            );
        }
    } else if matches!(role, Some("thread_internal" | "bore"))
        && entry.is_some()
        && catalogue_min_bore.is_none()
    {
        if configured_min_bore.is_none() {
            gap(
                "min_bore_mm",
                "installed minimum bore is required before this bar can be proven to enter",
            );
        } else if let (Some(cmb_v), Some(ent)) = (
            as_f64_opt(configured_min_bore.and_then(|c| c.get("value"))),
            as_f64_opt(entry),
        ) {
            if cmb_v > ent + 1e-9 {
                reject(
                    "min_bore",
                    format!(
                        "configured minimum bore {} mm is larger than entry {} mm",
                        py_val_str(configured_min_bore.and_then(|c| c.get("value"))),
                        py_val_str(entry)
                    ),
                );
            }
        }
    }

    let flank = operation.get("flank_angle_deg").filter(|v| !v.is_null());
    let stated_angle = row.get("thread_angle_deg").filter(|v| !v.is_null());
    let configured_angle = _configured(config, assembly_id, "angle_deg");
    let angle = if let Some(ca) = configured_angle {
        as_f64_opt(ca.get("value"))
    } else {
        as_f64_opt(stated_angle)
    };
    if let (Some(fl_v), Some(sa_v)) = (as_f64_opt(flank), as_f64_opt(stated_angle)) {
        if (sa_v - fl_v).abs() > 0.5 {
            reject(
                "flank_angle",
                format!(
                    "catalogue angle {} deg does not match {} deg",
                    py_val_str(stated_angle),
                    py_val_str(flank)
                ),
            );
        }
    } else if let (Some(fl_v), Some(ang_v)) = (as_f64_opt(flank), angle) {
        if (ang_v - fl_v).abs() > 0.5 {
            reject(
                "flank_angle",
                format!(
                    "configured angle {} deg does not match {} deg",
                    py_float_repr(ang_v),
                    py_val_str(flank)
                ),
            );
        }
    }

    let pitch = operation.get("pitch_mm").filter(|v| !v.is_null());
    let pitch_min = _configured(config, assembly_id, "pitch_min_mm");
    let pitch_max = _configured(config, assembly_id, "pitch_max_mm");
    if pitch.is_some() && role.unwrap_or("").starts_with("thread") {
        if pitch_min.is_none() || pitch_max.is_none() {
            gap(
                "pitch_min_mm",
                "pitch range must be configured before the pitch can be proven",
            );
            gap(
                "pitch_max_mm",
                "pitch range must be configured before the pitch can be proven",
            );
        } else if let (Some(p_v), Some(pmin_v), Some(pmax_v)) = (
            as_f64_opt(pitch),
            as_f64_opt(pitch_min.and_then(|c| c.get("value"))),
            as_f64_opt(pitch_max.and_then(|c| c.get("value"))),
        ) {
            if !(pmin_v - 1e-9 <= p_v && p_v <= pmax_v + 1e-9) {
                reject(
                    "pitch",
                    format!(
                        "pitch {} mm is outside {} to {} mm",
                        py_val_str(pitch),
                        py_val_str(pitch_min.and_then(|c| c.get("value"))),
                        py_val_str(pitch_max.and_then(|c| c.get("value")))
                    ),
                );
            }
        }
    }

    let width = operation.get("groove_width_mm").filter(|v| !v.is_null());
    let stated_width = row.get("groove_width_mm").filter(|v| !v.is_null());
    let configured_width = _configured(config, assembly_id, "cutting_width_mm");
    let cutter_width = if let Some(cw) = configured_width {
        as_f64_opt(cw.get("value"))
    } else {
        as_f64_opt(stated_width)
    };
    if let (Some(w_v), Some(sw_v)) = (as_f64_opt(width), as_f64_opt(stated_width)) {
        if sw_v > w_v + 1e-9 {
            reject(
                "cutting_width",
                format!(
                    "cutting width {} mm is wider than {} mm",
                    py_val_str(stated_width),
                    py_val_str(width)
                ),
            );
        }
    } else if width.is_some() && cutter_width.is_none() {
        gap(
            "cutting_width_mm",
            "cutting width is required to prove the groove",
        );
    } else if let (Some(w_v), Some(cw_v)) = (as_f64_opt(width), cutter_width) {
        if cw_v > w_v + 1e-9 {
            reject(
                "cutting_width",
                format!(
                    "configured cutting width {} mm is wider than {} mm",
                    py_float_repr(cw_v),
                    py_val_str(width)
                ),
            );
        }
    }

    let depth = operation.get("depth_mm").filter(|v| !v.is_null());
    if depth.is_some() && role == Some("drill") {
        let configured_depth = _configured(config, assembly_id, "max_depth_mm");
        let limit = row.get("max_depth_mm").filter(|v| !v.is_null());
        if let (Some(lim_v), Some(dep_v)) = (as_f64_opt(limit), as_f64_opt(depth)) {
            if lim_v + 1e-9 < dep_v {
                reject(
                    "depth",
                    format!(
                        "documented drill depth {} mm is shorter than {} mm",
                        py_val_str(limit),
                        py_val_str(depth)
                    ),
                );
            }
        } else if limit.is_none() && configured_depth.is_none() {
            gap("max_depth_mm", "drill depth limit is not established");
        } else if let (Some(cd_v), Some(dep_v)) = (
            as_f64_opt(configured_depth.and_then(|c| c.get("value"))),
            as_f64_opt(depth),
        ) {
            if cd_v + 1e-9 < dep_v {
                reject(
                    "depth",
                    format!(
                        "configured drill depth {} mm is shorter than {} mm",
                        py_val_str(configured_depth.and_then(|c| c.get("value"))),
                        py_val_str(depth)
                    ),
                );
            }
        }
    }

    let reach_need = operation.get("reach_mm").filter(|v| !v.is_null());
    let reach = _configured(config, assembly_id, "reach_mm");
    if reach_need.is_some() {
        if reach.is_none() {
            gap(
                "reach_mm",
                "reach must be configured before access can be proven",
            );
        } else if let (Some(r_v), Some(rn_v)) = (
            as_f64_opt(reach.and_then(|c| c.get("value"))),
            as_f64_opt(reach_need),
        ) {
            if r_v + 1e-9 < rn_v {
                reject(
                    "reach",
                    format!(
                        "reach {} mm is shorter than {} mm",
                        py_val_str(reach.and_then(|c| c.get("value"))),
                        py_val_str(reach_need)
                    ),
                );
            }
        }
    }

    if operation
        .get("holder_clearance")
        .is_some_and(value_is_truthy)
    {
        let holder = _configured(config, assembly_id, "holder_clearance_envelope");
        if holder.is_none()
            && !row.get("holder_polygon").is_some_and(value_is_truthy)
            && !row.get("holder_zr_mm").is_some_and(value_is_truthy)
        {
            gap(
                "holder_clearance_envelope",
                "holder clearance must be configured before clearance can be proven",
            );
        }
    }

    if role.unwrap_or("").starts_with("thread") {
        let kind = _configured(config, assembly_id, "profile_kind");
        if kind.is_none() {
            gap("profile_kind", "explicit flat_tip or round_tip is required");
        } else if kind.and_then(|k| k.get("value")).and_then(Value::as_str) == Some("round_tip") {
            if _configured(config, assembly_id, "tip_radius_mm").is_none() {
                gap("tip_radius_mm", "round tip radius is required");
            }
            if _configured(config, assembly_id, "profile_height_mm").is_none() {
                gap("profile_height_mm", "profile height is required");
            }
        } else if _configured(config, assembly_id, "tip_flat_mm").is_none() {
            gap("tip_flat_mm", "flat tip width is required");
            if _configured(config, assembly_id, "profile_height_mm").is_none() {
                gap("profile_height_mm", "profile height is required");
            }
        } else if _configured(config, assembly_id, "profile_height_mm").is_none() {
            gap("profile_height_mm", "profile height is required");
        }
        if angle.is_none() {
            gap("angle_deg", "included angle is required to build the tip");
        }
        if _configured(config, assembly_id, "holder_clearance_envelope").is_none()
            && _configured(config, assembly_id, "cutting_polygon").is_none()
            && !row.get("holder_polygon").is_some_and(value_is_truthy)
        {
            gap(
                "holder_clearance_envelope",
                "holder envelope is required to prove clearance",
            );
        }
    }

    let station_field = _configured(config, assembly_id, "turret_station");
    let tcode_field = _configured(config, assembly_id, "t_code");
    let mut station_report = JsonMap::new();
    station_report.insert(
        "status".to_string(),
        Value::String("missing_configuration".to_string()),
    );
    station_report.insert("station".to_string(), Value::Null);
    station_report.insert(
        "issue".to_string(),
        Value::String("turret station is not configured".to_string()),
    );

    if let Some(sf) = station_field {
        let station = sf
            .get("value")
            .and_then(|v| {
                v.as_i64()
                    .or_else(|| v.as_f64().map(|f| f as i64))
                    .or_else(|| v.as_str().and_then(|s| s.parse::<i64>().ok()))
            })
            .unwrap_or(0);
        station_report.insert("station".to_string(), Value::from(station));
        let st_count = _stations(machine);
        let fallback_tok = Value::String(format!("{station:02}"));
        let tok_ref = tcode_field
            .and_then(|tc| tc.get("value"))
            .unwrap_or(&fallback_tok);
        let parsed = parse_production_tcode(Some(tok_ref), st_count);
        let assigned_set: HashSet<i64> = assigned_stations
            .map(|s| s.iter().copied().collect())
            .unwrap_or_default();
        if station < 1 || station > st_count {
            let issue_msg = format!("station {station} is outside 1-{st_count}");
            station_report = JsonMap::new();
            station_report.insert(
                "status".to_string(),
                Value::String("incompatible".to_string()),
            );
            station_report.insert("station".to_string(), Value::from(station));
            station_report.insert("issue".to_string(), Value::String(issue_msg.clone()));
            reject("station", issue_msg);
        } else if !assigned_set.is_empty() && assigned_set.contains(&station) {
            let issue_msg = format!("station {station} is already assigned");
            station_report = JsonMap::new();
            station_report.insert(
                "status".to_string(),
                Value::String("incompatible".to_string()),
            );
            station_report.insert("station".to_string(), Value::from(station));
            station_report.insert("issue".to_string(), Value::String(issue_msg.clone()));
            reject("station", issue_msg);
        } else if tcode_field.is_none() {
            station_report = JsonMap::new();
            station_report.insert(
                "status".to_string(),
                Value::String("missing_configuration".to_string()),
            );
            station_report.insert("station".to_string(), Value::from(station));
            station_report.insert(
                "issue".to_string(),
                Value::String("T-code is not configured".to_string()),
            );
        } else if !parsed.get("ok").and_then(Value::as_bool).unwrap_or(false)
            || parsed.get("station").and_then(Value::as_i64) != Some(station)
        {
            let issue_msg = parsed
                .get("issue")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or("T-code does not match station")
                .to_string();
            station_report = JsonMap::new();
            station_report.insert(
                "status".to_string(),
                Value::String("incompatible".to_string()),
            );
            station_report.insert("station".to_string(), Value::from(station));
            station_report.insert("issue".to_string(), Value::String(issue_msg.clone()));
            reject("station", issue_msg);
        } else {
            station_report = JsonMap::new();
            station_report.insert("status".to_string(), Value::String("valid".to_string()));
            station_report.insert("station".to_string(), Value::from(station));
            station_report.insert("issue".to_string(), Value::Null);
        }
    }

    let (mut status, mut cam) = if !incompatibilities.is_empty() {
        ("incompatible", false)
    } else if !missing.is_empty() {
        (
            if assembly_id.is_some_and(|s| !s.is_empty()) {
                "compatible_after_configuration"
            } else {
                "missing_configuration"
            },
            false,
        )
    } else {
        let consumed_names = [
            "reach_mm",
            "pitch_min_mm",
            "pitch_max_mm",
            "profile_kind",
            "tip_flat_mm",
            "tip_radius_mm",
            "profile_height_mm",
            "holder_clearance_envelope",
            "cutting_width_mm",
            "material_suitability",
            "angle_deg",
        ];
        let states: Vec<&str> = consumed_names
            .iter()
            .filter_map(|name| _configured(config, assembly_id, name))
            .filter_map(|field| field.get("state").and_then(Value::as_str))
            .collect();
        if states.is_empty() || states.iter().any(|&s| s == "assumed") {
            ("insufficient_physical_evidence", true)
        } else {
            ("compatible", true)
        }
    };

    if phase == "production_nc"
        && station_report.get("status").and_then(Value::as_str) != Some("valid")
    {
        if station_report.get("status").and_then(Value::as_str) == Some("incompatible") {
            status = "incompatible";
            cam = false;
        } else {
            status = "missing_configuration";
            if !missing.iter().any(|m| m == "turret_station") {
                missing.push("turret_station".to_string());
                let mut req_item = JsonMap::new();
                req_item.insert(
                    "field".to_string(),
                    Value::String("turret_station".to_string()),
                );
                req_item.insert(
                    "reason".to_string(),
                    station_report.get("issue").cloned().unwrap_or(Value::Null),
                );
                required.push(req_item);
            }
            cam = false;
        }
    }

    let evidence = if status == "insufficient_physical_evidence" {
        "assumed"
    } else if !missing.is_empty() {
        "unknown"
    } else {
        "measured"
    };
    _suitability(
        status,
        Some(operation),
        assembly_id,
        missing,
        required,
        incompatibilities,
        station_report,
        cam,
        evidence,
    )
}

// py: lathe_cam/tooling.py::_suitability @ fa7ab3da0f83
#[allow(clippy::too_many_arguments)]
pub fn _suitability(
    status: &str,
    operation: Option<&JsonMap<String, Value>>,
    assembly_id: Option<&str>,
    missing: Vec<String>,
    required: Vec<JsonMap<String, Value>>,
    incompatibilities: Vec<JsonMap<String, Value>>,
    station: JsonMap<String, Value>,
    cam_usable: bool,
    evidence: &str,
) -> JsonMap<String, Value> {
    let nc_allowed = station.get("status").and_then(Value::as_str) == Some("valid") && cam_usable;
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert("cam_usable".to_string(), Value::Bool(cam_usable));
    out.insert("nc_allowed".to_string(), Value::Bool(nc_allowed));
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out.insert(
        "required_capability".to_string(),
        Value::Object(operation.cloned().unwrap_or_default()),
    );
    out.insert(
        "candidate".to_string(),
        assembly_id
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "missing_configuration".to_string(),
        Value::Array(missing.into_iter().map(Value::String).collect()),
    );
    out.insert(
        "incompatibility".to_string(),
        Value::Array(incompatibilities.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "required_configuration".to_string(),
        Value::Array(required.into_iter().map(Value::Object).collect()),
    );
    out.insert("station_assignment".to_string(), Value::Object(station));
    out.insert(
        "evidence_floor".to_string(),
        Value::String(evidence.to_string()),
    );
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::part_grooves::_groove;
    use crate::resource_adapters::adapt_tool;

    fn grooving_blade_3mm() -> ToolContract {
        let row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "groover-3mm",
            "role": "od_groove",
            "groove_width_mm": 3.0,
            "max_depth_mm": 10.0,
            "reach_mm": 20.0,
            "min_bore_mm": 12.0,
            "materials": ["steel"],
            "reference_point": "tip_center",
            "cutting_polygon": [[-1.5, 0.0], [1.5, 0.0], [1.5, 10.0], [-1.5, 10.0]],
            "holder_zr_mm": [[-2.0, 10.0], [2.0, 10.0], [2.0, 30.0], [-2.0, 30.0]]
        }))
        .unwrap();
        adapt_tool(&row, "test", "verified", None, None)
    }

    #[test]
    fn relief_groove_float_subtraction_and_3mm_blade_fit_pt011907() {
        // Reproduce PT-011907: 3.0 mm DIN 509 Form E relief groove where IEEE-754 subtraction
        // `z1 - z0` across a power-of-two exponent boundary drops below 3.0 (e.g. 2.9999999999999964
        // or PT-011907's 2.999999999999993 = 3.0 - 7.1e-15).
        let z_wall = -31.999999999999989_f64;
        let width = 3.0_f64;
        let z_other = z_wall - width;
        assert!(z_wall - z_other < 3.0, "expected IEEE-754 float subtraction drift < 3.0");

        let mut cyl = JsonMap::new();
        cyl.insert("feature_id".to_string(), Value::String("cyl:0".to_string()));
        cyl.insert(
            "points_zr".to_string(),
            serde_json::json!([[z_wall, 10.0], [-57.0, 10.0]]),
        );
        let mut wall = JsonMap::new();
        wall.insert("feature_id".to_string(), Value::String("wall:0".to_string()));
        let groove = _groove(&cyl, &wall, (z_wall, 10.0), width, 9.7, "relief_groove", JsonMap::new())
            .expect("_groove must succeed");
        assert_eq!(
            groove.get("width_mm").and_then(Value::as_f64),
            Some(3.0),
            "_groove must preserve exact requested width_mm without float subtraction drift"
        );

        let tool = grooving_blade_3mm();
        // Direct regression: even when caller passes drifted 2.999999999999993, evaluate_tool_requirements passes.
        let mut req_drifted = JsonMap::new();
        req_drifted.insert("material".to_string(), Value::String("steel".to_string()));
        req_drifted.insert("groove_width_mm".to_string(), Value::from(2.999999999999993_f64));
        req_drifted.insert("depth_mm".to_string(), Value::from(10.0 + 1e-12));
        req_drifted.insert("reach_mm".to_string(), Value::from(20.0 + 1e-12));
        req_drifted.insert("entry_diameter_mm".to_string(), Value::from(12.0 - 1e-12));
        let eval_ok = evaluate_tool_requirements(&tool, &req_drifted);
        assert_eq!(
            eval_ok.get("ok").and_then(Value::as_bool),
            Some(true),
            "3.0 mm blade must fit 3.0 mm relief groove within 1e-6 float tolerance: {eval_ok:?}"
        );

        // Genuine mismatch (blade 3.0 mm > groove 2.95 mm) must still be rejected.
        let mut req_narrow = JsonMap::new();
        req_narrow.insert("material".to_string(), Value::String("steel".to_string()));
        req_narrow.insert("groove_width_mm".to_string(), Value::from(2.95_f64));
        let eval_fail = evaluate_tool_requirements(&tool, &req_narrow);
        assert_eq!(eval_fail.get("ok").and_then(Value::as_bool), Some(false));
        let codes: Vec<&str> = eval_fail
            .get("issues")
            .and_then(Value::as_array)
            .unwrap()
            .iter()
            .filter_map(|i| i.as_object()?.get("code")?.as_str())
            .collect();
        assert!(
            codes.contains(&"cutting_width_unresolved_or_incompatible"),
            "expected cutting_width_unresolved_or_incompatible, got {codes:?}"
        );
    }
}
