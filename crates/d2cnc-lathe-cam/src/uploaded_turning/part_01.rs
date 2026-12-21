//! Part 01 of `lathe_cam/uploaded_turning.py` (32 functions).

use std::collections::BTreeSet;

use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::corner_deviations::{
    corner_options, corner_specs_for_tool, groove_corner_specs, outline_clears, public_deviations,
    CornerJoin,
};
use crate::face_recess::{
    bar_numbers, choose_recess_tool, face_pocket_fit, overhang_access, recess,
};
use crate::groove_fit::{
    apply_width_tolerances, blade_fits, minimum_free_gap, plunge_count, width_deviation,
};
use crate::iso_tooling::{decode_holder, decode_insert, nominal_tool_geometry};
use crate::machine::load_machine;
use crate::material_classes::materials_match;
use crate::physical_setup::{load_configuration, set_quantity_owned};
use crate::procurable_tools::{tool_rows_arc, tool_rows_by_id_arc};
use crate::tapping::{select_tap_hole_tools, tap_tool_geometry};
use crate::tool_availability::{purchase_cost, tier_rank};
use crate::tooling::assess_tool_suitability;

use super::part_02::_arc_finisher_fits;
use super::part_03::{_holder_polygon, unresolved_blocker};
use super::{
    axial_hooks, dist2, f_id, fmt_g, poly_from_val, poly_to_val, provisional_defaults,
    provisional_val, pts_zr, val_f64, FACE_GROOVE_MOUTH_MAX_MM, GROOVE_BAR_BORE_CLEARANCE_MM,
    GROOVE_BAR_ENTRY_MARGIN_MM, GROOVE_BAR_WALL_CLEARANCE_MM, PARTING_BORE_OVERLAP_MM, SCHEMA,
    _BASIS, _REFUSED, _SOURCE,
};

#[derive(Debug, Clone, Default)]
pub struct SelectToolsOptions {
    pub tolerance_grade: String,
    pub internal_corner_radius_max_mm: f64,
    pub sharp_internal_corners_required: bool,
    pub general_tolerance: Option<String>,
    pub tapping_threads: Vec<JsonMap<String, Value>>,
    pub hole_preferences: Option<JsonMap<String, Value>>,
    pub stock_front_z: Option<f64>,
}

impl SelectToolsOptions {
    pub fn default_opts() -> Self {
        Self {
            tolerance_grade: "standard".to_string(),
            internal_corner_radius_max_mm: 0.4,
            sharp_internal_corners_required: false,
            general_tolerance: None,
            tapping_threads: Vec::new(),
            hole_preferences: None,
            stock_front_z: None,
        }
    }
}

fn source_edges_set(feature: &JsonMap<String, Value>) -> BTreeSet<String> {
    feature
        .get("source_edges")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .map(Value::to_string)
        .collect()
}

// py: lathe_cam/uploaded_turning.py::groove_bar_offset @ e3b0cecf365f
pub fn groove_bar_offset(tool: &JsonMap<String, Value>) -> (Option<f64>, Option<f64>) {
    let shank_v = _quantity(tool, "shank_diameter_mm");
    let depth = val_f64(_quantity(tool, "max_groove_depth_mm").as_ref());
    let Some(shank) = val_f64(shank_v.as_ref()) else {
        return (None, depth);
    };
    let stated = tool
        .get("bar_geometry")
        .and_then(Value::as_object)
        .and_then(|b| val_f64(b.get("f_mm")))
        .filter(|&x| x != 0.0)
        .or_else(|| {
            tool.get("procurement")
                .and_then(Value::as_object)
                .and_then(|p| val_f64(p.get("f_mm")))
                .filter(|&x| x != 0.0)
        });
    let offset = if let Some(st) = stated {
        st
    } else if let Some(d) = depth {
        let mut off = d + shank / 2.0 + GROOVE_BAR_WALL_CLEARANCE_MM;
        if let Some(minimum) = val_f64(_quantity(tool, "min_bore_mm").as_ref()) {
            off = off.min(minimum - shank / 2.0 - GROOVE_BAR_ENTRY_MARGIN_MM);
        }
        off
    } else {
        let code = format!("S{:02}K-SCLCR-06", shank as i64);
        let dec = decode_holder(Some(&code));
        val_f64(dec.get("f_mm"))
            .filter(|&x| x != 0.0)
            .unwrap_or(shank / 2.0 + 1.0)
    };
    let allowed = offset - shank / 2.0 - GROOVE_BAR_WALL_CLEARANCE_MM;
    let out_depth = match depth {
        None => Some(allowed),
        Some(d) => Some(d.min(allowed)),
    };
    (Some(offset), out_depth)
}

// py: lathe_cam/uploaded_turning.py::_stamp @ 76ea3352723d
pub fn _stamp(field: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut stamped = field.clone();
    _stamp_in_place(&mut stamped);
    stamped
}

/// `_stamp` on a field that is replaced by its stamped copy (`_stamp_config`): the same keys, values and order
/// (an existing `evidence_status` keeps its position, a new one goes last, as in the Python dict copy).
fn _stamp_in_place(field: &mut JsonMap<String, Value>) {
    let state = field.get("state").cloned().unwrap_or(Value::Null);
    field.insert("evidence_status".to_string(), state);
}

/// Stamp each object value of a section in place; non-object values are dropped (as before).
fn _stamp_section(section: &mut JsonMap<String, Value>) {
    section.retain(|_, v| v.is_object());
    for v in section.values_mut() {
        if let Some(m) = v.as_object_mut() {
            _stamp_in_place(m);
        }
    }
}

// py: lathe_cam/uploaded_turning.py::_stamp_config @ 52b07ad44f46
// The stamp is made in place: Python builds new dicts, but no caller keeps the unstamped ones (both callers
// return the stamped config and drop the old value), so the result is the same without a copy of each field and
// of the whole config.
pub fn _stamp_config(config: &mut JsonMap<String, Value>) {
    if let Some(Value::Object(tools)) = config.get_mut("tools") {
        for tool_val in tools.values_mut() {
            if let Some(tool) = tool_val.as_object_mut() {
                if let Some(Value::Object(fields)) = tool.get_mut("fields") {
                    for f in fields.values_mut() {
                        if let Some(fm) = f.as_object_mut() {
                            _stamp_in_place(fm);
                        }
                    }
                }
                match tool.get_mut("limits") {
                    Some(Value::Object(lims)) => _stamp_section(lims),
                    _ => {
                        tool.insert("limits".to_string(), Value::Object(JsonMap::new()));
                    }
                }
            }
        }
    }
    for section in ["machine", "setup", "provisional"] {
        match config.get_mut(section) {
            Some(Value::Object(sec)) => _stamp_section(sec),
            _ => {
                config.insert(section.to_string(), Value::Object(JsonMap::new()));
            }
        }
    }
}

// py: lathe_cam/uploaded_turning.py::_limit @ 5be9518f6922
pub fn _limit(
    value: Value,
    unit: Option<&str>,
    basis: &str,
    source: &str,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("value".to_string(), value);
    out.insert(
        "unit".to_string(),
        unit.map(|u| Value::String(u.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert("state".to_string(), Value::String("assumed".to_string()));
    out.insert(
        "evidence_status".to_string(),
        Value::String("assumed".to_string()),
    );
    out.insert("basis".to_string(), Value::String(basis.to_string()));
    out.insert("source".to_string(), Value::String(source.to_string()));
    out
}

// py: lathe_cam/uploaded_turning.py::_set_development_quantity @ 6b64dc4eea55
pub fn _set_development_quantity(
    config: &mut JsonMap<String, Value>,
    path: &str,
    value: Value,
    state: &str,
    source: &str,
    basis: &str,
) -> ScResult<()> {
    let names: Vec<&str> = path.split('.').collect();
    let field = if names.first() == Some(&"tools") && names.len() >= 3 {
        config
            .get_mut("tools")
            .and_then(Value::as_object_mut)
            .and_then(|t| t.get_mut(names[1]))
            .and_then(Value::as_object_mut)
            .and_then(|t| t.get_mut("fields"))
            .and_then(Value::as_object_mut)
            .and_then(|f| f.get_mut(names[2]))
            .and_then(Value::as_object_mut)
    } else if names.len() >= 2 {
        config
            .get_mut(names[0])
            .and_then(Value::as_object_mut)
            .and_then(|s| s.get_mut(names[1]))
            .and_then(Value::as_object_mut)
    } else {
        None
    };
    let field = field.ok_or_else(|| ScError::KeyError(path.to_string()))?;
    field.insert("value".to_string(), value);
    field.insert("state".to_string(), Value::String(state.to_string()));
    field.insert(
        "evidence_status".to_string(),
        Value::String(state.to_string()),
    );
    field.insert("source".to_string(), Value::String(source.to_string()));
    field.insert("basis".to_string(), Value::String(basis.to_string()));
    Ok(())
}

/// The live tool `config["tools"][assembly_id]` (Python keeps a reference to it in the loop of
/// `development_configuration`); an empty map when it is not there.
fn _live_tool<'a>(
    config: &'a JsonMap<String, Value>,
    assembly_id: &str,
    empty: &'a JsonMap<String, Value>,
) -> &'a JsonMap<String, Value> {
    config
        .get("tools")
        .and_then(Value::as_object)
        .and_then(|t| t.get(assembly_id))
        .and_then(Value::as_object)
        .unwrap_or(empty)
}

fn _field_str<'a>(tool: &'a JsonMap<String, Value>, field: &str, key: &str) -> Option<&'a str> {
    tool.get("fields")
        .and_then(Value::as_object)
        .and_then(|f| f.get(field))
        .and_then(Value::as_object)
        .and_then(|f| f.get(key))
        .and_then(Value::as_str)
}

// py: lathe_cam/uploaded_turning.py::development_configuration @ ccbe68f7abd7
// The tool is read from the live config at each use (no clone of each tool): Python's loop variable `tool` is
// a reference to the same dict, so each read sees the changes made before it, as here.
pub fn development_configuration(
    machine: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let loaded;
    let machine = match machine.filter(|m| !m.is_empty()) {
        Some(m) => m,
        None => {
            loaded = load_machine(&crate::machine::default_machine_id())?;
            &loaded
        }
    };
    let all_rows = tool_rows_arc(machine)?;
    let mut catalogue_machine = machine.clone();
    catalogue_machine.insert(
        "assemblies".to_string(),
        Value::Array(all_rows.iter().cloned().map(Value::Object).collect()),
    );
    let mut config = load_configuration(Some(&catalogue_machine))?;
    let rows = tool_rows_by_id_arc(machine)?;
    let assembly_ids: Vec<String> = config
        .get("tools")
        .and_then(Value::as_object)
        .map(|t| t.keys().cloned().collect())
        .unwrap_or_default();

    let empty_tool = JsonMap::new();
    for assembly_id in assembly_ids {
        let empty_row = JsonMap::new();
        let row = rows.get(&assembly_id).unwrap_or(&empty_row);
        let role = row.get("role").and_then(Value::as_str).unwrap_or("");
        let unknown_internal_shank = matches!(role, "bore" | "groove_internal")
            && _quantity(
                _live_tool(&config, &assembly_id, &empty_tool),
                "shank_diameter_mm",
            )
            .is_none();

        for name in ["projection_mm", "reach_mm", "centre_height_mm"] {
            let unknown = _field_str(
                _live_tool(&config, &assembly_id, &empty_tool),
                name,
                "state",
            ) == Some("unknown");
            if unknown {
                if name == "reach_mm" && unknown_internal_shank {
                    continue;
                }
                let val = if name == "reach_mm" && role == "bore" {
                    provisional_val("bore_reach_mm")
                } else {
                    provisional_val(name)
                };
                _set_development_quantity(
                    &mut config,
                    &format!("tools.{assembly_id}.{name}"),
                    val,
                    "assumed",
                    _SOURCE,
                    _BASIS,
                )?;
            }
        }
        if _field_str(
            _live_tool(&config, &assembly_id, &empty_tool),
            "reference_point",
            "state",
        ) == Some("unknown")
        {
            _set_development_quantity(
                &mut config,
                &format!("tools.{assembly_id}.reference_point"),
                provisional_val("reference_point"),
                "assumed",
                _SOURCE,
                _BASIS,
            )?;
        }
        if _field_str(
            _live_tool(&config, &assembly_id, &empty_tool),
            "hand",
            "state",
        ) == Some("unknown")
        {
            if let Some(orient) = row.get("orientation").and_then(Value::as_str) {
                if matches!(orient, "right_hand" | "left_hand") {
                    _set_development_quantity(
                        &mut config,
                        &format!("tools.{assembly_id}.hand"),
                        Value::String(orient.to_string()),
                        "assumed",
                        &format!("machine.assemblies.{assembly_id}.orientation"),
                        "catalogue_hand",
                    )?;
                }
            }
        }

        let mut limits: JsonMap<String, Value> = JsonMap::new();

        if matches!(role, "thread_external" | "thread_internal") {
            let code = row
                .get("insert_code")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or_else(|| row.get("insert_iso").and_then(Value::as_str));
            let trapezoidal = val_f64(row.get("profile_angle_deg")) == Some(30.0)
                || val_f64(row.get("thread_angle_deg")) == Some(30.0)
                || decode_insert(code)
                    .get("thread_form")
                    .and_then(Value::as_str)
                    == Some("trapezoidal");
            if !trapezoidal || row.get("pitch_range_mm").is_some_and(|v| !v.is_null()) {
                let pr = row
                    .get("pitch_range_mm")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(vec![Value::from(0.5), Value::from(3.0)]));
                limits.insert(
                    "pitch_range_mm".to_string(),
                    Value::Object(_limit(pr, Some("mm"), _BASIS, _SOURCE)),
                );
            }
            if role == "thread_internal" {
                let shank = val_f64(row.get("bar_od_mm"))
                    .filter(|&x| x != 0.0)
                    .or_else(|| {
                        val_f64(
                            _quantity(
                                _live_tool(&config, &assembly_id, &empty_tool),
                                "shank_diameter_mm",
                            )
                            .as_ref(),
                        )
                    });
                let minimum = if row.get("min_bore_mm").is_some_and(|v| !v.is_null()) {
                    row.get("min_bore_mm").cloned()
                } else {
                    shank.map(|s| Value::from(s + 2.0))
                };
                if let Some(min_v) = minimum {
                    limits.insert(
                        "min_bore_mm".to_string(),
                        Value::Object(_limit(min_v, Some("mm"), _BASIS, _SOURCE)),
                    );
                }
                let reach = if let Some(rv) = row.get("reach_mm") {
                    rv.clone()
                } else {
                    Value::from(shank.map(|s| 4.0 * s).unwrap_or(40.0))
                };
                limits.insert(
                    "reach_mm".to_string(),
                    Value::Object(_limit(reach.clone(), Some("mm"), _BASIS, _SOURCE)),
                );
                if _field_str(
                    _live_tool(&config, &assembly_id, &empty_tool),
                    "reach_mm",
                    "basis",
                ) == Some(_BASIS)
                {
                    _set_development_quantity(
                        &mut config,
                        &format!("tools.{assembly_id}.reach_mm"),
                        reach,
                        "assumed",
                        _SOURCE,
                        _BASIS,
                    )?;
                }
            }
            for name in [
                "max_rpm",
                "maximum_feed",
                "maximum_doc",
                "max_depth_mm",
                "reach_mm",
                "pitch_range_mm",
            ] {
                if let Some(rv) = row.get(name) {
                    let unit_str = if name == "max_rpm" {
                        "rpm".to_string()
                    } else if name == "maximum_feed" {
                        row.get("maximum_feed_unit")
                            .and_then(Value::as_str)
                            .unwrap_or("mm/rev")
                            .to_string()
                    } else {
                        "mm".to_string()
                    };
                    let src = format!("machine.assemblies.{assembly_id}.{name}");
                    limits.insert(
                        name.to_string(),
                        Value::Object(_limit(rv.clone(), Some(&unit_str), "catalogue_limit", &src)),
                    );
                    if _live_tool(&config, &assembly_id, &empty_tool)
                        .get("fields")
                        .and_then(Value::as_object)
                        .is_some_and(|f| f.contains_key(name))
                    {
                        _set_development_quantity(
                            &mut config,
                            &format!("tools.{assembly_id}.{name}"),
                            rv.clone(),
                            "assumed",
                            &src,
                            "catalogue_limit",
                        )?;
                    }
                }
            }
        }

        if let Some(gw) = val_f64(row.get("groove_width_mm")) {
            limits.insert(
                "groove_width_mm".to_string(),
                Value::Object(_limit(
                    Value::from(gw),
                    Some("mm"),
                    "catalogue_insert_designation",
                    &format!("machine.assemblies.{assembly_id}.groove_width_mm"),
                )),
            );
        }
        if let Some(dd) = val_f64(row.get("drill_dia_mm")) {
            limits.insert(
                "drill_dia_mm".to_string(),
                Value::Object(_limit(
                    Value::from(dd),
                    Some("mm"),
                    "catalogue_insert_designation",
                    &format!("machine.assemblies.{assembly_id}.drill_dia_mm"),
                )),
            );
        }
        let shank_field_val = _live_tool(&config, &assembly_id, &empty_tool)
            .get("fields")
            .and_then(Value::as_object)
            .and_then(|f| f.get("shank_diameter_mm"))
            .and_then(Value::as_object)
            .and_then(|f| val_f64(f.get("value")));
        if role == "bore" {
            if let Some(sv) = shank_field_val {
                let clr = val_f64(Some(&provisional_val("min_bore_clearance_mm"))).unwrap_or(2.0);
                limits.insert(
                    "min_bore_mm".to_string(),
                    Value::Object(_limit(Value::from(sv + clr), Some("mm"), _BASIS, _SOURCE)),
                );
                limits.insert(
                    "maximum_doc".to_string(),
                    Value::Object(_limit(
                        provisional_val("maximum_doc_mm"),
                        Some("mm"),
                        _BASIS,
                        _SOURCE,
                    )),
                );
            }
        }
        if matches!(role, "groove_external" | "groove_internal") {
            let stated = val_f64(row.get("max_groove_depth_mm"));
            let val = stated
                .map(Value::from)
                .unwrap_or_else(|| provisional_val("max_groove_depth_mm"));
            let basis = if stated.is_some() {
                "catalogue_insert_designation"
            } else {
                _BASIS
            };
            let src = if stated.is_some() {
                format!("machine.assemblies.{assembly_id}.max_groove_depth_mm")
            } else {
                _SOURCE.to_string()
            };
            limits.insert(
                "max_groove_depth_mm".to_string(),
                Value::Object(_limit(val, Some("mm"), basis, &src)),
            );
            limits.insert(
                "holder_standoff_mm".to_string(),
                Value::Object(_limit(
                    provisional_val("holder_standoff_mm"),
                    Some("mm"),
                    _BASIS,
                    _SOURCE,
                )),
            );
        }
        if role == "partoff" {
            limits.insert(
                "reach_mm".to_string(),
                Value::Object(_limit(
                    provisional_val("parting_reach_mm"),
                    Some("mm"),
                    _BASIS,
                    _SOURCE,
                )),
            );
        }
        if matches!(role, "drill" | "center_drill") {
            limits.insert(
                "max_depth_mm".to_string(),
                Value::Object(_limit(
                    provisional_val("drill_max_depth_mm"),
                    Some("mm"),
                    _BASIS,
                    &format!(
                        "{_SOURCE}; catalogue says the 40 mm figure is not an established limit"
                    ),
                )),
            );
            limits.insert(
                "point_angle_deg".to_string(),
                Value::Object(_limit(
                    provisional_val("drill_point_angle_deg"),
                    Some("deg"),
                    _BASIS,
                    _SOURCE,
                )),
            );
        }
        if role == "bore" {
            let nominal = nominal_tool_geometry(row);
            let decoded = shank_field_val
                .map(|s| decode_holder(Some(&format!("S{:02}K-SCLCR-06", s as i64))))
                .unwrap_or_default();
            let row_min = row
                .get("min_bore_mm")
                .filter(|v| !v.is_null() && val_f64(Some(v)).is_none_or(|x| x != 0.0));
            let minimum = row_min
                .cloned()
                .or_else(|| {
                    nominal
                        .get("min_bore_mm")
                        .filter(|v| !v.is_null() && val_f64(Some(v)).is_none_or(|x| x != 0.0))
                        .cloned()
                })
                .or_else(|| {
                    decoded
                        .get("min_bore_mm")
                        .filter(|v| !v.is_null() && val_f64(Some(v)).is_none_or(|x| x != 0.0))
                        .cloned()
                });
            if let Some(min_v) = minimum {
                let basis = if row_min.is_none() {
                    "ISO_5609"
                } else {
                    "standard_catalogue"
                };
                let src = row
                    .get("source")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .unwrap_or("iso_tooling");
                limits.insert(
                    "min_bore_mm".to_string(),
                    Value::Object(_limit(min_v, Some("mm"), basis, src)),
                );
            }
            if let Some(sv) = shank_field_val {
                let cur_reach = config
                    .get("tools")
                    .and_then(Value::as_object)
                    .and_then(|t| t.get(&assembly_id))
                    .and_then(Value::as_object)
                    .and_then(|t| t.get("fields"))
                    .and_then(Value::as_object)
                    .and_then(|f| f.get("reach_mm"))
                    .and_then(Value::as_object)
                    .and_then(|f| val_f64(f.get("value")))
                    .unwrap_or(80.0);
                let row_reach = val_f64(row.get("reach_mm"))
                    .filter(|&x| x != 0.0)
                    .unwrap_or(4.0 * sv);
                let reach = cur_reach.min(row_reach);
                if let Some(rf) = config
                    .get_mut("tools")
                    .and_then(Value::as_object_mut)
                    .and_then(|t| t.get_mut(&assembly_id))
                    .and_then(Value::as_object_mut)
                    .and_then(|t| t.get_mut("fields"))
                    .and_then(Value::as_object_mut)
                    .and_then(|f| f.get_mut("reach_mm"))
                    .and_then(Value::as_object_mut)
                {
                    rf.insert("value".to_string(), Value::from(reach));
                }
                limits.insert(
                    "max_depth_mm".to_string(),
                    Value::Object(_limit(Value::from(reach), Some("mm"), _BASIS, _SOURCE)),
                );
            } else if let Some(rr) = row.get("reach_mm").filter(|v| !v.is_null()) {
                let src = row
                    .get("source")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .map(ToString::to_string)
                    .unwrap_or_else(|| format!("machine.assemblies.{assembly_id}"));
                limits.insert(
                    "reach_mm".to_string(),
                    Value::Object(_limit(rr.clone(), Some("mm"), "standard_catalogue", &src)),
                );
            }
        }
        if role == "groove_internal" {
            let shank = val_f64(
                _quantity(
                    _live_tool(&config, &assembly_id, &empty_tool),
                    "shank_diameter_mm",
                )
                .as_ref(),
            );
            let minimum = row
                .get("min_bore_mm")
                .filter(|v| !v.is_null() && val_f64(Some(v)).is_none_or(|x| x != 0.0))
                .cloned()
                .or_else(|| shank.map(|s| Value::from(s + GROOVE_BAR_BORE_CLEARANCE_MM)));
            let reach = row
                .get("reach_mm")
                .filter(|v| !v.is_null() && val_f64(Some(v)).is_none_or(|x| x != 0.0))
                .cloned()
                .or_else(|| shank.map(|s| Value::from(4.0 * s)));
            if let Some(m) = minimum {
                limits.insert(
                    "min_bore_mm".to_string(),
                    Value::Object(_limit(m, Some("mm"), _BASIS, _SOURCE)),
                );
            }
            if let Some(r) = reach {
                limits.insert(
                    "reach_mm".to_string(),
                    Value::Object(_limit(r, Some("mm"), _BASIS, _SOURCE)),
                );
            }
        }
        if assembly_id == "groove_mgmn" {
            let pr = provisional_val("parting_reach_mm");
            if let Some(Value::Object(m)) = limits.get_mut("max_groove_depth_mm") {
                m.insert("value".to_string(), pr.clone());
            }
            if let Some(Value::Object(m)) = limits.get_mut("holder_standoff_mm") {
                m.insert("value".to_string(), pr);
            }
        }
        if let Some(tool_mut) = config
            .get_mut("tools")
            .and_then(Value::as_object_mut)
            .and_then(|t| t.get_mut(&assembly_id))
            .and_then(Value::as_object_mut)
        {
            if matches!(
                assembly_id.as_str(),
                "drill_udrill_20" | "groove_tdc_internal"
            ) {
                tool_mut.insert(
                    "development_materials".to_string(),
                    Value::Array(vec![
                        Value::String("mild_steel".to_string()),
                        Value::String("steel".to_string()),
                    ]),
                );
            }
            if row.get("stocked") == Some(&Value::Bool(false)) {
                tool_mut.insert("procurement".to_string(), Value::Object(row.clone()));
            }
            if row
                .get("drill_depth_basis")
                .is_some_and(|v| !v.is_null() && v != &Value::Bool(false))
            {
                tool_mut.insert("drill_geometry".to_string(), Value::Object(row.clone()));
            }
            if let Some(tier) = row.get("tool_tier").filter(|v| !v.is_null()) {
                tool_mut.insert("tool_tier".to_string(), tier.clone());
            }
            if let Some(lc) = row.get("layout_code").filter(|v| !v.is_null()) {
                tool_mut.insert("layout_code".to_string(), lc.clone());
            }
            if let Some(ts) = row.get("tool_side").filter(|v| !v.is_null()) {
                tool_mut.insert("tool_side".to_string(), ts.clone());
            }
            let nom_tip = nominal_tool_geometry(row)
                .get("tip_direction")
                .and_then(Value::as_i64)
                .or_else(|| row.get("d2o_tip_direction").and_then(Value::as_i64))
                .or_else(|| row.get("tip_direction").and_then(Value::as_i64));
            if let Some(td) = nom_tip {
                tool_mut.insert("tip_direction".to_string(), Value::from(td));
            }
        }
        let copy_cat = row.get("stocked") == Some(&Value::Bool(false))
            || row
                .get("centre_cutting")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            || row
                .get("drill_depth_basis")
                .is_some_and(|v| !v.is_null() && v != &Value::Bool(false))
            || matches!(role, "ream" | "pilot_drill")
            || row.get("tool_kind").and_then(Value::as_str) == Some("centre_drill")
            || row.get("source").and_then(Value::as_str) == Some("d2o_inventory");
        if copy_cat {
            let source = row
                .get("source")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .map(ToString::to_string)
                .unwrap_or_else(|| format!("machine.assemblies.{assembly_id}"));
            for name in [
                "drill_dia_mm",
                "max_depth_mm",
                "point_angle_deg",
                "min_bore_mm",
                "groove_width_mm",
                "max_groove_depth_mm",
                "reach_mm",
                "flute_length_mm",
                "actual_shank_mm",
                "lead_length_mm",
                "reaming_allowance_mm",
                "projection_mm",
                "finish_reach_mm",
            ] {
                if let Some(rv) = row.get(name).filter(|v| !v.is_null()) {
                    let unit = if name.ends_with("mm") { "mm" } else { "deg" };
                    limits.insert(
                        name.to_string(),
                        Value::Object(_limit(
                            rv.clone(),
                            Some(unit),
                            "standard_catalogue",
                            &source,
                        )),
                    );
                }
            }
            for name in ["projection_mm", "reach_mm"] {
                if name == "reach_mm" && unknown_internal_shank {
                    continue;
                }
                let truthy = |k: &str| -> Option<Value> {
                    row.get(k)
                        .filter(|v| !v.is_null() && val_f64(Some(v)).is_none_or(|x| x != 0.0))
                        .cloned()
                };
                let chosen = (if name == "projection_mm" {
                    truthy("projection_mm")
                } else {
                    None
                })
                .or_else(|| truthy("reach_mm"))
                .or_else(|| truthy("flute_length_mm"))
                .or_else(|| truthy("max_depth_mm"))
                .unwrap_or_else(|| provisional_val(name));
                if let Some(f) = config
                    .get_mut("tools")
                    .and_then(Value::as_object_mut)
                    .and_then(|t| t.get_mut(&assembly_id))
                    .and_then(Value::as_object_mut)
                    .and_then(|t| t.get_mut("fields"))
                    .and_then(Value::as_object_mut)
                    .and_then(|fs| fs.get_mut(name))
                    .and_then(Value::as_object_mut)
                {
                    f.insert("value".to_string(), chosen);
                }
            }
        }
        if let Some(tool_mut) = config
            .get_mut("tools")
            .and_then(Value::as_object_mut)
            .and_then(|t| t.get_mut(&assembly_id))
            .and_then(Value::as_object_mut)
        {
            tool_mut.insert("limits".to_string(), Value::Object(limits));
        }

        let holder_env_state = config
            .get("tools")
            .and_then(Value::as_object)
            .and_then(|t| t.get(&assembly_id))
            .and_then(Value::as_object)
            .and_then(|t| t.get("fields"))
            .and_then(Value::as_object)
            .and_then(|f| f.get("holder_clearance_envelope"))
            .and_then(Value::as_object)
            .and_then(|f| f.get("state"))
            .and_then(Value::as_str);
        if role == "tap" && holder_env_state == Some("unknown") {
            let holder_id = row.get("holder_id").and_then(Value::as_str).unwrap_or("");
            let holder_row = rows
                .get(holder_id)
                .ok_or_else(|| ScError::KeyError(holder_id.to_string()))?;
            let (_cutter, holder) = tap_tool_geometry(row, holder_row)?;
            let dim_src = row
                .get("dimension_source")
                .and_then(Value::as_str)
                .unwrap_or(_SOURCE);
            _set_development_quantity(
                &mut config,
                &format!("tools.{assembly_id}.holder_clearance_envelope"),
                poly_to_val(&holder),
                "assumed",
                dim_src,
                _BASIS,
            )?;
        }
        if role == "bore" {
            let bg = bar_numbers(row);
            if let Some(tool_mut) = config
                .get_mut("tools")
                .and_then(Value::as_object_mut)
                .and_then(|t| t.get_mut(&assembly_id))
                .and_then(Value::as_object_mut)
            {
                tool_mut.insert("bar_geometry".to_string(), Value::Object(bg));
            }
        }
        let envelope = {
            let tool_for_env = _live_tool(&config, &assembly_id, &empty_tool);
            if _field_str(tool_for_env, "holder_clearance_envelope", "state") == Some("unknown") {
                _holder_polygon(tool_for_env, Some(role))?
            } else {
                None
            }
        };
        {
            if let Some(envelope) = envelope {
                _set_development_quantity(
                    &mut config,
                    &format!("tools.{assembly_id}.holder_clearance_envelope"),
                    envelope,
                    "assumed",
                    _SOURCE,
                    _BASIS,
                )?;
            }
        }
    }

    for name in ["x_offset_mm", "z_offset_mm"] {
        let st = config
            .get("setup")
            .and_then(Value::as_object)
            .and_then(|s| s.get(name))
            .and_then(Value::as_object)
            .and_then(|f| f.get("state"))
            .and_then(Value::as_str);
        if st == Some("unknown") {
            _set_development_quantity(
                &mut config,
                &format!("setup.{name}"),
                provisional_val(name),
                "assumed",
                _SOURCE,
                _BASIS,
            )?;
        }
    }
    let mut provisional = JsonMap::new();
    for (name, value) in provisional_defaults() {
        let unit = if name.ends_with("_mm") {
            Some("mm")
        } else if name.ends_with("_deg") {
            Some("deg")
        } else {
            None
        };
        provisional.insert(
            name.to_string(),
            Value::Object(_limit(value, unit, _BASIS, _SOURCE)),
        );
    }
    config.insert("provisional".to_string(), Value::Object(provisional));
    config.insert(
        "schema_version".to_string(),
        Value::String(SCHEMA.to_string()),
    );
    config.insert("qualifications".to_string(), Value::Object(JsonMap::new()));
    _stamp_config(&mut config);
    Ok(config)
}

// py: lathe_cam/uploaded_turning.py::replace_assumption @ ab3a39c3346c
// The config is taken by value: Python returns a new config that shares the unchanged parts, and its callers
// replace the old one (`config = replace_assumption(config, ...)`), so the old value is not read again.
pub fn replace_assumption(
    config: JsonMap<String, Value>,
    path: &str,
    value: &Value,
) -> ScResult<JsonMap<String, Value>> {
    let mut updated = set_quantity_owned(config, path, value, "assumed", _SOURCE, Some(_BASIS))?;
    updated.insert("qualifications".to_string(), Value::Object(JsonMap::new()));
    _stamp_config(&mut updated);
    Ok(updated)
}

// py: lathe_cam/uploaded_turning.py::_materials_match @ 0fbf46c2b0b5
pub fn _materials_match(row: &JsonMap<String, Value>, material: &Value) -> bool {
    materials_match(row, material)
}

// py: lathe_cam/uploaded_turning.py::_role_suitability @ ce9c32627e53
pub fn _role_suitability(
    config: &JsonMap<String, Value>,
    machine: Option<&JsonMap<String, Value>>,
    role: &str,
    material: &Value,
    extra: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut op = JsonMap::new();
    op.insert("role".to_string(), Value::String(role.to_string()));
    op.insert("material".to_string(), material.clone());
    if let Some(ex) = extra {
        for (k, v) in ex {
            op.insert(k.clone(), v.clone());
        }
    }
    let rows: Vec<&JsonMap<String, Value>> = machine
        .and_then(|m| m.get("assemblies"))
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .filter(|r| r.get("role").and_then(Value::as_str) == Some(role))
        .collect();
    if rows.is_empty() {
        return assess_tool_suitability(&op, None, Some(config), machine, "planning", None);
    }
    let ranked: Vec<JsonMap<String, Value>> = rows
        .into_iter()
        .map(|row| assess_tool_suitability(&op, Some(row), Some(config), machine, "planning", None))
        .collect();
    let order = |status: &str| -> usize {
        match status {
            "compatible" => 0,
            "insufficient_physical_evidence" => 1,
            "compatible_after_configuration" => 2,
            "missing_configuration" => 3,
            "incompatible" => 4,
            _ => 5,
        }
    };
    py_sorted_by_key(
        &ranked,
        |item| order(item.get("status").and_then(Value::as_str).unwrap_or("")),
        false,
    )
    .into_iter()
    .next()
    .cloned()
    .unwrap_or_default()
}

// py: lathe_cam/uploaded_turning.py::through_tool_coolant @ 905d4286fb6f
pub fn through_tool_coolant(machine: Option<&JsonMap<String, Value>>) -> bool {
    machine
        .and_then(|m| m.get("capabilities"))
        .and_then(Value::as_object)
        .and_then(|c| c.get("through_tool_coolant"))
        == Some(&Value::Bool(true))
}

// py: lathe_cam/uploaded_turning.py::_axis_pin_radius @ f101f1cfede5
pub fn _axis_pin_radius(polygon: Option<&[(f64, f64)]>, height: f64) -> f64 {
    let Some(points) = polygon else {
        return 0.0;
    };
    if points.is_empty() || height <= 0.0 || !height.is_finite() {
        return 0.0;
    }
    let mut edges: Vec<((f64, f64), (f64, f64))> = Vec::with_capacity(points.len());
    for i in 0..points.len() {
        edges.push((points[i], points[(i + 1) % points.len()]));
    }
    let mut levels: BTreeSet<PyFloat> = BTreeSet::new();
    levels.insert(PyFloat(0.0));
    levels.insert(PyFloat(height));
    for &(z, _) in points {
        if 0.0 < z && z < height {
            levels.insert(PyFloat(z));
        }
    }
    let mut best = 0.0_f64;
    for PyFloat(level) in levels {
        let mut radii: Vec<f64> = Vec::new();
        for &((z0, r0), (z1, r1)) in &edges {
            if z0.min(z1) - 1e-12 <= level && level <= z0.max(z1) + 1e-12 {
                if (z1 - z0).abs() <= 1e-12 {
                    radii.push(r0);
                    radii.push(r1);
                } else {
                    radii.push(r0 + (r1 - r0) * (level - z0) / (z1 - z0));
                }
            }
        }
        if let Some(min_r) = radii.into_iter().reduce(f64::min) {
            best = best.max(min_r);
        }
    }
    best
}

// py: lathe_cam/uploaded_turning.py::external_station_fits @ a1a2fea52908
pub fn external_station_fits(
    row: &JsonMap<String, Value>,
    machine: Option<&JsonMap<String, Value>>,
    roles: Option<&[&str]>,
) -> bool {
    let allowed = roles.unwrap_or(&["od_rough", "od_finish", "face"]);
    let hint = row
        .get("station_hint")
        .and_then(Value::as_str)
        .unwrap_or("");
    let station = machine
        .and_then(|m| m.get("turret"))
        .and_then(Value::as_object)
        .and_then(|t| t.get("external_shank_mm"))
        .and_then(Value::as_array);
    let row_role = row.get("role").and_then(Value::as_str).unwrap_or("");
    let Some(station) = station.filter(|s| !s.is_empty()) else {
        return true;
    };
    if !allowed.contains(&row_role) || !hint.starts_with("external_") {
        return true;
    }
    let parts: Vec<&str> = hint["external_".len()..].split('x').collect();
    if parts.len() != 2 {
        return true;
    }
    let (Ok(height), Ok(width)) = (parts[0].parse::<f64>(), parts[1].parse::<f64>()) else {
        return true;
    };
    let (Some(sh), Some(sw)) = (val_f64(station.first()), val_f64(station.get(1))) else {
        return true;
    };
    (height - sh).abs() < 1e-6 && (width - sw).abs() < 1e-6
}

// py: lathe_cam/uploaded_turning.py::_candidates @ 78d295c195a3
pub fn _candidates(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    role: &str,
    material: &Value,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let rows = tool_rows_by_id_arc(machine)?;
    let mut chosen: Vec<JsonMap<String, Value>> = Vec::new();
    let empty_row = JsonMap::new();
    if let Some(tools) = config.get("tools").and_then(Value::as_object) {
        for (assembly_id, tool_val) in tools {
            let Some(tool) = tool_val.as_object() else {
                continue;
            };
            let row = rows.get(assembly_id).unwrap_or(&empty_row);
            let row_role = row.get("role").and_then(Value::as_str).unwrap_or("");
            if row_role != role || row_role.starts_with("thread") {
                continue;
            }
            if row.get("custom").and_then(Value::as_bool).unwrap_or(false) {
                continue;
            }
            let std_str = row.get("standard").and_then(Value::as_str).unwrap_or("");
            let basis_str = row
                .get("geometry_basis")
                .and_then(Value::as_str)
                .unwrap_or("");
            if (!std_str.is_empty() || !basis_str.is_empty())
                && {
                    let desc = format!("{std_str} {basis_str}").to_lowercase();
                    desc.contains("custom")
                        || desc.contains("shop-ground")
                        || desc.contains("provisional_ground_edge")
                }
            {
                continue;
            }
            if !external_station_fits(row, Some(machine), None) {
                continue;
            }
            if row
                .get("coolant_through_required")
                .and_then(Value::as_bool)
                .unwrap_or(false)
                && !through_tool_coolant(Some(machine))
            {
                continue;
            }
            if !_materials_match(row, material) {
                let mut dev_row = JsonMap::new();
                dev_row.insert(
                    "materials".to_string(),
                    tool.get("development_materials")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                if !_materials_match(&dev_row, material) {
                    continue;
                }
            }
            if matches!(role, "bore" | "groove_internal")
                && ["shank_diameter_mm", "reach_mm", "holder_clearance_envelope"]
                    .iter()
                    .any(|n| _quantity(tool, n).is_none())
            {
                continue;
            }
            chosen.push(tool.clone());
        }
    }
    Ok(py_sorted_by_key(
        &chosen,
        |tool| {
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            (
                tier_rank(Some(tool)),
                aid.starts_with("od_cat_") || aid.starts_with("bore_cat_"),
                aid.starts_with("inv_"),
                PyFloat(purchase_cost(Some(tool))),
            )
        },
        false,
    )
    .into_iter()
    .cloned()
    .collect())
}

// py: lathe_cam/uploaded_turning.py::_quantity @ 7086ca470789
pub fn _quantity(tool: &JsonMap<String, Value>, name: &str) -> Option<Value> {
    let usable = |s: Option<&str>| matches!(s, Some("assumed" | "measured" | "verified"));
    let field = tool
        .get("fields")
        .and_then(Value::as_object)
        .and_then(|f| f.get(name))
        .and_then(Value::as_object);
    let chosen = match field {
        Some(f)
            if usable(f.get("state").and_then(Value::as_str))
                || usable(f.get("evidence_status").and_then(Value::as_str)) =>
        {
            Some(f)
        }
        _ => tool
            .get("limits")
            .and_then(Value::as_object)
            .and_then(|l| l.get(name))
            .and_then(Value::as_object),
    };
    let f = chosen?;
    if !usable(f.get("evidence_status").and_then(Value::as_str))
        && !usable(f.get("state").and_then(Value::as_str))
    {
        return None;
    }
    f.get("value").filter(|v| !v.is_null()).cloned()
}

// py: lathe_cam/uploaded_turning.py::select_tools @ f1538bf29146
pub fn select_tools(
    features: &mut [JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    material: &Value,
    machine: Option<&JsonMap<String, Value>>,
    opts: &SelectToolsOptions,
) -> ScResult<JsonMap<String, Value>> {
    let loaded;
    let machine = match machine.filter(|m| !m.is_empty()) {
        Some(m) => m,
        None => {
            loaded = load_machine(&crate::machine::default_machine_id())?;
            &loaded
        }
    };
    let mut width_options = JsonMap::new();
    if let Some(ref gt) = opts.general_tolerance {
        width_options.insert("general_tolerance".to_string(), Value::String(gt.clone()));
    }
    let width_warnings = apply_width_tolerances(features, Some(&Value::Object(width_options)))?;
    let mut width_deviations: Vec<JsonMap<String, Value>> = Vec::new();

    let hooks = axial_hooks()?;
    let hole_feats = _hole_features(features);
    let mut issues = (hooks.axial_profile_blockers)(&hole_feats);
    if !issues.is_empty() {
        for f in features.iter() {
            let openings: Vec<i64> = f
                .get("openings")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_i64)
                .collect();
            if matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "centre_hole")
            ) && openings == [-1]
            {
                issues.push((hooks.second_setup_blocker)(&[f_id(f).to_string()], None));
            }
        }
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("tools".to_string(), Value::Object(JsonMap::new()));
        out.insert(
            "blockers".to_string(),
            Value::Array(issues.into_iter().map(Value::Object).collect()),
        );
        out.insert("dimensions".to_string(), Value::Array(Vec::new()));
        return Ok(out);
    }

    let mut c_opts = JsonMap::new();
    c_opts.insert(
        "internal_corner_radius_max_mm".to_string(),
        Value::from(opts.internal_corner_radius_max_mm),
    );
    c_opts.insert(
        "sharp_internal_corners_required".to_string(),
        Value::Bool(opts.sharp_internal_corners_required),
    );
    let (allowance, strict) = corner_options(&c_opts)?;
    let mut corner_specs: Vec<JsonMap<String, Value>> = Vec::new();
    let mut finish_by_feature: IndexMap<String, String> = IndexMap::new();
    let mut selected: JsonMap<String, Value> = JsonMap::new();
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();

    let kinds: BTreeSet<String> = features
        .iter()
        .filter_map(|f| {
            f.get("kind")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    let refused_hit: Vec<Value> = kinds
        .iter()
        .filter(|k| _REFUSED.contains(&k.as_str()))
        .cloned()
        .map(Value::String)
        .collect();
    if !refused_hit.is_empty()
        || features.iter().any(|f| {
            f.get("kind")
                .and_then(Value::as_str)
                .unwrap_or("")
                .starts_with("thread")
        })
    {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("unsupported_geometry".to_string()),
        );
        b.insert("kinds".to_string(), Value::Array(refused_hit));
        blockers.push(b);
    }
    for feature in features.iter() {
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(unresolved_blocker(feature));
        }
    }
    if !blockers.is_empty() {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("tools".to_string(), Value::Object(JsonMap::new()));
        out.insert(
            "blockers".to_string(),
            Value::Array(blockers.into_iter().map(Value::Object).collect()),
        );
        out.insert("dimensions".to_string(), Value::Array(Vec::new()));
        return Ok(out);
    }

    let all_rows = tool_rows_arc(machine)?;
    let rows = tool_rows_by_id_arc(machine)?;

    let needs_od = features.iter().any(|f| {
        f.get("side").and_then(Value::as_str) == Some("od")
            && matches!(
                f.get("kind").and_then(Value::as_str),
                Some("cylinder" | "taper" | "chamfer" | "shoulder")
            )
    });
    let needs_face = features
        .iter()
        .any(|f| f.get("side").and_then(Value::as_str) == Some("radial_wall"));

    if needs_od || needs_face {
        let mut pool = _candidates(config, machine, "od_rough", material)?;
        if pool.is_empty() {
            pool = _candidates(config, machine, "face", material)?;
        }
        if pool.is_empty() {
            pool = _candidates(config, machine, "od_finish", material)?;
        }
        if pool.is_empty() {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("no_compatible_od_tool".to_string()),
            );
            b.insert("material".to_string(), material.clone());
            b.insert(
                "tool_role".to_string(),
                Value::String("od_rough".to_string()),
            );
            b.insert(
                "suitability".to_string(),
                Value::Object(_role_suitability(
                    config,
                    Some(machine),
                    "od_rough",
                    material,
                    None,
                )),
            );
            blockers.push(b);
        } else {
            selected.insert("external".to_string(), Value::Object(pool[0].clone()));
            let mut finish_pool: Vec<JsonMap<String, Value>> = Vec::new();
            for tool in _candidates(config, machine, "od_finish", material)? {
                let aid = tool
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let Some(row) = rows.get(aid) else {
                    continue;
                };
                let nominal = nominal_tool_geometry(row);
                if nominal
                    .get("cutting_polygon_zr_mm")
                    .is_some_and(|v| !v.is_null())
                    && val_f64(nominal.get("nose_radius_mm")).is_some_and(|r| r > 0.0)
                    && (row.get("stocked") != Some(&Value::Bool(false))
                        || row.get("source").and_then(Value::as_str) == Some("standard catalogue"))
                {
                    finish_pool.push(tool);
                }
            }
            finish_pool = py_sorted_by_key(
                &finish_pool,
                |tool| {
                    (
                        tier_rank(Some(tool)),
                        _quantity(tool, "hand").and_then(|v| v.as_str().map(ToString::to_string))
                            == Some("left_hand".to_string()),
                    )
                },
                false,
            )
            .into_iter()
            .cloned()
            .collect();
            let mut corners = _sharp_external_corners(features);
            let mut fitting: Vec<(JsonMap<String, Value>, Vec<JsonMap<String, Value>>)> =
                Vec::new();
            for tool in &finish_pool {
                let aid = tool
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let nominal = nominal_tool_geometry(&rows[aid]);
                let poly = poly_from_val(nominal.get("cutting_polygon_zr_mm")).unwrap_or_default();
                let nose = val_f64(nominal.get("nose_radius_mm")).unwrap_or(0.0);
                let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
                if !corners.is_empty() && !strict {
                    if let Ok(specs) =
                        corner_specs_for_tool(&corners, &poly, nose, allowance, aid, excess)
                    {
                        fitting.push((tool.clone(), specs));
                    }
                } else if corners.is_empty() || !strict {
                    fitting.push((tool.clone(), Vec::new()));
                }
            }

            let by_corner = |corners_in: &[CornerJoin]| -> (
                IndexMap<String, String>,
                Vec<JsonMap<String, Value>>,
                Vec<CornerJoin>,
            ) {
                let mut assigned: IndexMap<String, String> = IndexMap::new();
                let mut specs_out: Vec<JsonMap<String, Value>> = Vec::new();
                let mut unavailable: Vec<CornerJoin> = Vec::new();
                for corner in corners_in {
                    let mut matched = false;
                    for tool in &finish_pool {
                        let aid = tool
                            .get("assembly_id")
                            .and_then(Value::as_str)
                            .unwrap_or("");
                        let nominal = nominal_tool_geometry(&rows[aid]);
                        let poly =
                            poly_from_val(nominal.get("cutting_polygon_zr_mm")).unwrap_or_default();
                        let nose = val_f64(nominal.get("nose_radius_mm")).unwrap_or(0.0);
                        let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
                        let Ok(specs) = corner_specs_for_tool(
                            std::slice::from_ref(corner),
                            &poly,
                            nose,
                            allowance,
                            aid,
                            excess,
                        ) else {
                            continue;
                        };
                        let ids: Vec<String> = specs[0]
                            .get("source_feature_ids")
                            .and_then(Value::as_array)
                            .into_iter()
                            .flatten()
                            .filter_map(|v| v.as_str().map(ToString::to_string))
                            .collect();
                        if ids
                            .iter()
                            .any(|fid| assigned.get(fid).is_some_and(|prev| prev != aid))
                        {
                            continue;
                        }
                        for fid in ids {
                            assigned.insert(fid, aid.to_string());
                        }
                        specs_out.extend(specs);
                        matched = true;
                        break;
                    }
                    if !matched {
                        unavailable.push(corner.clone());
                    }
                }
                (assigned, specs_out, unavailable)
            };

            if !corners.is_empty()
                && !strict
                && !fitting.is_empty()
                && fitting[0].0.get("assembly_id") != finish_pool[0].get("assembly_id")
                && fitting[0]
                    .0
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .starts_with("od_cat_")
            {
                let (assigned, assigned_specs, unavailable) = by_corner(&corners);
                if unavailable.is_empty() {
                    finish_by_feature.extend(assigned);
                    fitting = vec![(finish_pool[0].clone(), assigned_specs)];
                }
            }

            if !corners.is_empty() && !strict && fitting.is_empty() {
                let (assigned, assigned_specs, unavailable) = by_corner(&corners);
                finish_by_feature.extend(assigned);
                if unavailable.is_empty() {
                    fitting.push((finish_pool[0].clone(), assigned_specs));
                } else {
                    corners = unavailable;
                }
            }

            if !corners.is_empty() && !finish_pool.is_empty() && fitting.is_empty() {
                let minimum = finish_pool
                    .iter()
                    .filter_map(|t| {
                        let aid = t.get("assembly_id").and_then(Value::as_str)?;
                        val_f64(nominal_tool_geometry(&rows[aid]).get("nose_radius_mm"))
                    })
                    .fold(f64::INFINITY, f64::min);
                for (a, b, point) in &corners {
                    let a_pts = pts_zr(a);
                    let b_pts = pts_zr(b);
                    let before = a_pts[a_pts.len() - 2];
                    let after = b_pts[1];
                    let back_facing = before.1 > point.1 + 1e-7;
                    let undercut = before.0 < point.0 - 1e-7 || after.0 > point.0 + 1e-7;
                    let u = (before.0 - point.0, before.1 - point.1);
                    let v = (after.0 - point.0, after.1 - point.1);
                    let lu = sc_py::py_hypot(u.0, u.1);
                    let lv = sc_py::py_hypot(v.0, v.1);
                    let cosine = ((u.0 * v.0 + u.1 * v.1) / lu / lv).clamp(-1.0, 1.0);
                    let angle = cosine.acos().to_degrees();
                    let narrow = angle < 90.0 - 1e-6;
                    let mut local_radius = lu.min(lv) * (angle / 2.0).to_radians().tan();
                    local_radius = local_radius.min(if strict { 0.0 } else { allowance });
                    let geometry_desc = if undercut {
                        "back-facing undercut".to_string()
                    } else if narrow {
                        "narrow angled relief".to_string()
                    } else if back_facing && angle <= 91.0 {
                        "back-facing 90-degree shoulder".to_string()
                    } else if back_facing {
                        format!("back-facing wall (a {angle:.0} degree corner)")
                    } else {
                        "concave profile shoulder".to_string()
                    };
                    let mut requirement = if undercut {
                        "a qualified external undercut tool".to_string()
                    } else if narrow {
                        "a qualified narrow profiling tool and a collision-checked cut path"
                            .to_string()
                    } else if back_facing {
                        "a left-hand SVJBL-2525M-16 / VBMT160402 assembly".to_string()
                    } else {
                        "a standard finishing assembly".to_string()
                    };
                    let mut segment_too_short = false;
                    let mut body_unreachable = false;
                    let mut tool_conflict = false;
                    if !strict && minimum <= allowance + 1e-9 {
                        let corner_ref = (a.clone(), b.clone(), *point);
                        for tool in &finish_pool {
                            let aid = tool
                                .get("assembly_id")
                                .and_then(Value::as_str)
                                .unwrap_or("");
                            let nominal = nominal_tool_geometry(&rows[aid]);
                            let poly = poly_from_val(nominal.get("cutting_polygon_zr_mm"))
                                .unwrap_or_default();
                            let nose = val_f64(nominal.get("nose_radius_mm")).unwrap_or(0.0);
                            if nose > allowance + 1e-9 {
                                continue;
                            }
                            let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
                            match corner_specs_for_tool(
                                std::slice::from_ref(&corner_ref),
                                &poly,
                                nose,
                                allowance,
                                aid,
                                excess,
                            ) {
                                Ok(_) => tool_conflict = true,
                                Err(err) => {
                                    let msg = err.message();
                                    if msg.contains("does not fit the adjacent profile segment") {
                                        segment_too_short = true;
                                    } else if msg.contains("cannot reach the corner") {
                                        body_unreachable = true;
                                    }
                                }
                            }
                        }
                    }
                    let limit_str = if strict {
                        " with sharp internal corners required.".to_string()
                    } else if minimum <= allowance + 1e-9 {
                        if tool_conflict {
                            format!(
                                ". The smallest nose radius ({} mm) fits this corner individually, but conflicts with another corner's assigned finishing tool.",
                                fmt_g(minimum),
                            )
                        } else if segment_too_short {
                            format!(
                                ". An insert body reaches the corner, but an adjacent profile segment ({} mm) is shorter than the smallest available nose radius ({} mm) requires.",
                                fmt_g(lu.min(lv)),
                                fmt_g(minimum),
                            )
                        } else if body_unreachable {
                            format!(
                                ". The smallest nose radius ({} mm) fits; no insert body reaches the corner.",
                                fmt_g(minimum),
                            )
                        } else {
                            format!(
                                ". The smallest nose radius ({} mm) fits the allowance, but corner geometry could not be resolved.",
                                fmt_g(minimum),
                            )
                        }
                    } else {
                        ".".to_string()
                    };
                    let detail = if undercut {
                        "profile_undercut_tool_unavailable"
                    } else if narrow {
                        "profile_angled_relief_tool_unavailable"
                    } else if back_facing {
                        "profile_back_shoulder_tool_unavailable"
                    } else if strict {
                        "profile_sharp_corner_required"
                    } else {
                        "profile_corner_tool_unavailable"
                    };
                    let mut reach: Option<(JsonMap<String, Value>, Vec<JsonMap<String, Value>>)> =
                        None;
                    if after.0 > point.0 + 1e-7 && !strict {
                        let rec = recess(features, a, b, *point);
                        let (choice, attempts) =
                            choose_recess_tool(&rec, features, &all_rows, material, allowance);
                        if let Some(ch) = choice {
                            let caid = ch.get("assembly_id").and_then(Value::as_str).unwrap_or("");
                            let crole = ch.get("role").and_then(Value::as_str).unwrap_or("");
                            requirement = format!(
                                "the {caid} {crole} tool, which reaches it; its cut path is not planned yet"
                            );
                        }
                        reach = Some((rec, attempts));
                    }
                    let req_nose = if strict { 0.0 } else { allowance };
                    let mut vals = JsonMap::new();
                    vals.insert("required_nose_radius_mm".to_string(), Value::from(req_nose));
                    vals.insert(
                        "available_min_nose_radius_mm".to_string(),
                        Value::from(minimum),
                    );
                    vals.insert("design_radius_mm".to_string(), Value::from(0.0));
                    vals.insert("allowance_radius_mm".to_string(), Value::from(req_nose));
                    vals.insert("corner_z_mm".to_string(), Value::from(point.0));
                    vals.insert("corner_diameter_mm".to_string(), Value::from(2.0 * point.1));
                    if narrow {
                        vals.insert(
                            "relief_angle_deg".to_string(),
                            Value::from(py_round(angle, 6)),
                        );
                        vals.insert(
                            "local_nose_radius_limit_mm".to_string(),
                            Value::from(local_radius),
                        );
                    }
                    if let Some((ref rec, _)) = reach {
                        vals.insert(
                            "recess_width_mm".to_string(),
                            rec.get("width_mm").cloned().unwrap_or(Value::Null),
                        );
                        vals.insert(
                            "recess_depth_mm".to_string(),
                            rec.get("depth_mm").cloned().unwrap_or(Value::Null),
                        );
                    }
                    let mut blocker = JsonMap::new();
                    blocker.insert(
                        "code".to_string(),
                        Value::String("profile_corner_tool_unavailable".to_string()),
                    );
                    blocker.insert("detail".to_string(), Value::String(detail.to_string()));
                    blocker.insert(
                        "feature_ids".to_string(),
                        Value::Array(vec![
                            Value::String(f_id(a).to_string()),
                            Value::String(f_id(b).to_string()),
                        ]),
                    );
                    blocker.insert(
                        "message".to_string(),
                        Value::String(format!(
                            "The {geometry_desc} at Z{}, R{} needs {requirement}. No compatible complete insert fits the {} mm radius allowance{limit_str}",
                            fmt_g(point.0),
                            fmt_g(point.1),
                            fmt_g(allowance),
                        )),
                    );
                    blocker.insert("required_nose_radius_mm".to_string(), Value::from(req_nose));
                    blocker.insert(
                        "available_min_nose_radius_mm".to_string(),
                        Value::from(minimum),
                    );
                    blocker.insert(
                        "tool_role".to_string(),
                        Value::String("od_finish".to_string()),
                    );
                    blocker.insert("values".to_string(), Value::Object(vals));
                    if let Some((_, attempts)) = reach {
                        blocker.insert(
                            "tool_attempts".to_string(),
                            Value::Array(attempts.into_iter().map(Value::Object).collect()),
                        );
                    }
                    blocker.insert(
                        "corner_zr_mm".to_string(),
                        Value::Array(vec![Value::from(point.0), Value::from(point.1)]),
                    );
                    blockers.push(blocker);
                }
            } else if finish_pool.is_empty() {
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("no_compatible_od_finish_tool".to_string()),
                );
                b.insert("material".to_string(), material.clone());
                b.insert(
                    "tool_role".to_string(),
                    Value::String("od_finish".to_string()),
                );
                blockers.push(b);
            } else {
                let (default_fin, specs) = fitting.into_iter().next().unwrap();
                let default_aid = default_fin
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                selected.insert(
                    "external_finish".to_string(),
                    Value::Object(default_fin.clone()),
                );
                corner_specs = specs;
                let config_tools = config.get("tools").and_then(Value::as_object);
                for spec in &corner_specs {
                    let tid = spec.get("tool_id").and_then(Value::as_str).unwrap_or("");
                    if let Some(sfids) = spec.get("source_feature_ids").and_then(Value::as_array) {
                        for fid_v in sfids {
                            if let Some(fid) = fid_v.as_str() {
                                finish_by_feature.insert(fid.to_string(), tid.to_string());
                            }
                        }
                    }
                    if tid != default_aid {
                        if let Some(t) = config_tools.and_then(|ct| ct.get(tid)) {
                            selected.insert(format!("external_finish:{tid}"), t.clone());
                        }
                    }
                }
                for feature in features.iter() {
                    if feature.get("profile_kind").and_then(Value::as_str) != Some("arc")
                        || feature.get("side").and_then(Value::as_str) != Some("od")
                    {
                        continue;
                    }
                    for tool in &finish_pool {
                        let aid = tool
                            .get("assembly_id")
                            .and_then(Value::as_str)
                            .unwrap_or("");
                        let nominal = nominal_tool_geometry(&rows[aid]);
                        let q_nose = val_f64(_quantity(tool, "nose_radius_mm").as_ref());
                        let nom_nose = val_f64(nominal.get("nose_radius_mm"));
                        if nom_nose.is_some()
                            && nom_nose == q_nose
                            && _arc_finisher_fits(feature, features, &nominal)?
                        {
                            finish_by_feature.insert(f_id(feature).to_string(), aid.to_string());
                            if aid != default_aid {
                                selected.insert(
                                    format!("external_finish:{aid}"),
                                    Value::Object(tool.clone()),
                                );
                            }
                            break;
                        }
                    }
                }
                for (feature_id, tool) in _end_clear_finishers(
                    features,
                    &finish_pool,
                    &rows,
                    &finish_by_feature,
                    &default_fin,
                ) {
                    let aid = tool
                        .get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string();
                    finish_by_feature.insert(feature_id, aid.clone());
                    if aid != default_aid {
                        selected.insert(format!("external_finish:{aid}"), Value::Object(tool));
                    }
                }
            }
        }
    }

    let max_all_z = features
        .iter()
        .flat_map(pts_zr)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);

    for feature in features.iter() {
        let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
        if kind == "face_groove" {
            let mut fits: Vec<JsonMap<String, Value>> = Vec::new();
            let mut attempts: Vec<JsonMap<String, Value>> = Vec::new();
            let mut assumed: BTreeSet<String> = BTreeSet::new();
            for tool in _candidates(config, machine, "groove_face", material)? {
                let aid = tool
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                let empty_r = JsonMap::new();
                let row = tool
                    .get("procurement")
                    .and_then(Value::as_object)
                    .or_else(|| rows.get(&aid))
                    .unwrap_or(&empty_r);
                let (reason, numbers) = face_pocket_fit(features, feature, row);
                let mut att = JsonMap::new();
                att.insert("assembly_id".to_string(), Value::String(aid.clone()));
                att.insert(
                    "reason".to_string(),
                    reason
                        .map(|r| Value::String(r.to_string()))
                        .unwrap_or(Value::Null),
                );
                att.insert("values".to_string(), Value::Object(numbers.clone()));
                attempts.push(att);
                if reason.is_none() {
                    fits.push(tool);
                }
                if numbers.keys().any(|n| n.starts_with("assumed_")) {
                    assumed.insert(aid);
                }
            }
            if fits.is_empty() {
                let r_in = val_f64(feature.get("r_in_mm")).unwrap_or(0.0);
                let r_out = val_f64(feature.get("r_out_mm")).unwrap_or(0.0);
                let depth = val_f64(feature.get("depth_mm")).unwrap_or(0.0);
                let mut vals = JsonMap::new();
                vals.insert("inner_diameter_mm".to_string(), Value::from(2.0 * r_in));
                vals.insert("outer_diameter_mm".to_string(), Value::from(2.0 * r_out));
                vals.insert("depth_mm".to_string(), Value::from(depth));
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "feature_id".to_string(),
                    Value::String(f_id(feature).to_string()),
                );
                b.insert(
                    "detail".to_string(),
                    Value::String("face_groove_tool_unavailable".to_string()),
                );
                b.insert(
                    "tool_role".to_string(),
                    Value::String("groove_face".to_string()),
                );
                b.insert(
                    "message".to_string(),
                    Value::String(format!(
                        "The face pocket from \u{00d8}{} to \u{00d8}{} mm, {} mm deep, needs a face grooving tool that fits it.",
                        fmt_g(2.0 * r_in),
                        fmt_g(2.0 * r_out),
                        fmt_g(depth),
                    )),
                );
                b.insert("values".to_string(), Value::Object(vals));
                b.insert(
                    "tool_attempts".to_string(),
                    Value::Array(attempts.into_iter().map(Value::Object).collect()),
                );
                blockers.push(b);
                continue;
            }
            let chosen = fits
                .into_iter()
                .min_by_key(|tool| {
                    let aid = tool
                        .get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string();
                    let gw = val_f64(_quantity(tool, "groove_width_mm").as_ref()).unwrap_or(0.0);
                    (
                        tier_rank(Some(tool)),
                        assumed.contains(&aid),
                        PyFloat(purchase_cost(Some(tool))),
                        PyFloat(-gw),
                        aid,
                    )
                })
                .unwrap();
            selected.insert(
                format!("groove_face:{}", f_id(feature)),
                Value::Object(chosen),
            );
            continue;
        }
        if kind == "groove" {
            let role = if feature.get("side").and_then(Value::as_str) == Some("od") {
                "groove_external"
            } else {
                "groove_internal"
            };
            if let Some(overhang) = groove_overhang(features, feature) {
                let mut message = format!(
                    "The groove reaches under a \u{00d8}{} mm ring of the part ({} mm long). A radial groove blade cannot enter under it. ",
                    fmt_g(overhang.0),
                    fmt_g(overhang.1),
                );
                let floor_r = val_f64(feature.get("radius_mm")).unwrap_or(0.0);
                let mut vals = JsonMap::new();
                vals.insert(
                    "groove_z0_mm".to_string(),
                    feature.get("z0_mm").cloned().unwrap_or(Value::Null),
                );
                vals.insert(
                    "groove_z1_mm".to_string(),
                    feature.get("z1_mm").cloned().unwrap_or(Value::Null),
                );
                vals.insert("floor_diameter_mm".to_string(), Value::from(2.0 * floor_r));
                vals.insert(
                    "entry_diameter_mm".to_string(),
                    feature
                        .get("entry_diameter_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                vals.insert("overhang_diameter_mm".to_string(), Value::from(overhang.0));
                vals.insert("overhang_length_mm".to_string(), Value::from(overhang.1));
                let access = overhang_access(features, feature, overhang, &all_rows, material);
                let mut attempts: Vec<JsonMap<String, Value>> = Vec::new();
                if let Some((reach, att, best)) = access {
                    attempts = att;
                    for (k, v) in reach {
                        vals.insert(k, v);
                    }
                    if let Some((best_row, best_r)) = best {
                        let label = best_row
                            .get("holder_sku")
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                            .or_else(|| best_row.get("assembly_id").and_then(Value::as_str))
                            .unwrap_or("");
                        if best_r > floor_r + 1e-6 {
                            vals.insert(
                                "no_access_from_diameter_mm".to_string(),
                                Value::from(2.0 * floor_r),
                            );
                            vals.insert(
                                "no_access_to_diameter_mm".to_string(),
                                Value::from(py_round(2.0 * best_r, 4)),
                            );
                            message.push_str(&format!(
                                "The {label} face grooving tool reaches the pocket from \u{00d8}{} to \u{00d8}{} mm. From \u{00d8}{} to \u{00d8}{} mm no tool reaches it: the face grooving tool body meets the \u{00d8}{} mm part diameter above the ring.",
                                fmt_g(2.0 * best_r),
                                fmt_g(overhang.0),
                                fmt_g(2.0 * floor_r),
                                fmt_g(2.0 * best_r),
                                fmt_g(2.0 * best_r),
                            ));
                        } else {
                            message.push_str(&format!(
                                "The {label} face grooving tool reaches the full pocket; its cut path is not planned yet."
                            ));
                        }
                    } else {
                        message.push_str("No face grooving tool fits the pocket under it.");
                    }
                } else {
                    message.push_str("It needs an axial (face) grooving tool.");
                }
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "feature_id".to_string(),
                    feature.get("feature_id").cloned().unwrap_or(Value::Null),
                );
                b.insert(
                    "detail".to_string(),
                    Value::String("groove_under_overhang".to_string()),
                );
                b.insert(
                    "tool_role".to_string(),
                    Value::String("groove_face".to_string()),
                );
                b.insert("message".to_string(), Value::String(message));
                b.insert("values".to_string(), Value::Object(vals));
                if !attempts.is_empty() {
                    b.insert(
                        "tool_attempts".to_string(),
                        Value::Array(attempts.into_iter().map(Value::Object).collect()),
                    );
                }
                blockers.push(b);
                continue;
            }
            let pool = _candidates(config, machine, role, material)?;
            let feat_w = val_f64(feature.get("width_mm")).unwrap_or(0.0);
            let tol_hi = feature
                .get("width_tolerance_mm")
                .and_then(Value::as_array)
                .and_then(|a| val_f64(a.get(1)))
                .unwrap_or(0.0);
            let maximum_width = feat_w + tol_hi;
            let gap = minimum_free_gap(features, feature);
            let clearance = if (gap - maximum_width).abs() <= 1e-8 {
                0.0
            } else {
                0.01
            };
            let feat_depth = val_f64(feature.get("depth_mm")).unwrap_or(0.0);
            let rf_z0 = val_f64(feature.get("root_fillet_z0_mm")).unwrap_or(0.0);
            let rf_z1 = val_f64(feature.get("root_fillet_z1_mm")).unwrap_or(0.0);
            let mut fit: Vec<JsonMap<String, Value>> = pool
                .iter()
                .filter(|tool| {
                    let gw_v = _quantity(tool, "groove_width_mm");
                    let Some(gw) = val_f64(gw_v.as_ref()) else {
                        return false;
                    };
                    let Some(max_d) = val_f64(_quantity(tool, "max_groove_depth_mm").as_ref())
                    else {
                        return false;
                    };
                    let nose_r = val_f64(_quantity(tool, "nose_radius_mm").as_ref()).unwrap_or(0.0);
                    let delta_0 = (rf_z0 - nose_r).max(0.0);
                    let delta_1 = (rf_z1 - nose_r).max(0.0);
                    let fillet_clearance_ok = (delta_0 <= 1e-7 && delta_1 <= 1e-7)
                        || (gw + delta_0 + delta_1 <= feat_w + 1e-9);
                    gw <= maximum_width + 1e-9
                        && fillet_clearance_ok
                        && blade_fits(gw_v.as_ref().unwrap(), gap, clearance)
                        && max_d + 1e-9 >= feat_depth
                })
                .cloned()
                .collect();
            if role == "groove_internal" {
                let entry_dia = val_f64(feature.get("entry_diameter_mm")).unwrap_or(0.0);
                let z0 = val_f64(feature.get("z0_mm")).unwrap_or(0.0);
                let needed_reach = (z0 - max_all_z).abs();
                fit.retain(|t| {
                    let Some(min_bore) = val_f64(_quantity(t, "min_bore_mm").as_ref()) else {
                        return false;
                    };
                    let Some(reach) = val_f64(_quantity(t, "reach_mm").as_ref()) else {
                        return false;
                    };
                    let (_, bar_depth) = groove_bar_offset(t);
                    min_bore <= entry_dia
                        && bar_depth.is_none_or(|d| d + 1e-9 >= feat_depth)
                        && reach >= needed_reach
                });
            }
            if fit.is_empty() {
                let widths: Vec<f64> = pool
                    .iter()
                    .filter_map(|t| val_f64(_quantity(t, "groove_width_mm").as_ref()))
                    .map(PyFloat)
                    .collect::<BTreeSet<_>>()
                    .into_iter()
                    .map(|p| p.0)
                    .collect();
                let blades_str = if widths.is_empty() {
                    "none".to_string()
                } else {
                    widths
                        .iter()
                        .map(|&w| fmt_g(w))
                        .collect::<Vec<_>>()
                        .join(", ")
                };
                let mut vals = JsonMap::new();
                vals.insert(
                    "groove_width_mm".to_string(),
                    feature.get("width_mm").cloned().unwrap_or(Value::Null),
                );
                vals.insert(
                    "groove_depth_mm".to_string(),
                    feature.get("depth_mm").cloned().unwrap_or(Value::Null),
                );
                vals.insert("free_gap_mm".to_string(), Value::from(gap));
                vals.insert(
                    "narrowest_blade_mm".to_string(),
                    widths
                        .first()
                        .copied()
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
                let mut extra_suit = JsonMap::new();
                extra_suit.insert(
                    "groove_width_mm".to_string(),
                    feature.get("width_mm").cloned().unwrap_or(Value::Null),
                );
                extra_suit.insert(
                    "depth_mm".to_string(),
                    feature.get("depth_mm").cloned().unwrap_or(Value::Null),
                );
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "message".to_string(),
                    Value::String(format!(
                        "The {role} tool must fit the {} mm gap with 0.01 mm clearance and {} mm depth. Available blade widths: {blades_str} mm.",
                        fmt_g(gap),
                        fmt_g(feat_depth),
                    )),
                );
                b.insert(
                    "feature_id".to_string(),
                    feature.get("feature_id").cloned().unwrap_or(Value::Null),
                );
                b.insert(
                    "width_mm".to_string(),
                    feature.get("width_mm").cloned().unwrap_or(Value::Null),
                );
                b.insert(
                    "depth_mm".to_string(),
                    feature.get("depth_mm").cloned().unwrap_or(Value::Null),
                );
                b.insert(
                    "detail".to_string(),
                    Value::String("groove_tool_unavailable".to_string()),
                );
                b.insert("tool_role".to_string(), Value::String(role.to_string()));
                b.insert("values".to_string(), Value::Object(vals));
                b.insert(
                    "suitability".to_string(),
                    Value::Object(_role_suitability(
                        config,
                        Some(machine),
                        role,
                        material,
                        Some(&extra_suit),
                    )),
                );
                blockers.push(b);
            } else {
                let chosen = fit
                    .into_iter()
                    .min_by_key(|tool| {
                        let gw =
                            val_f64(_quantity(tool, "groove_width_mm").as_ref()).unwrap_or(1.0);
                        (
                            tier_rank(Some(tool)),
                            PyFloat(purchase_cost(Some(tool))),
                            plunge_count(feat_w, gw),
                            PyFloat((feat_w - gw).abs()),
                            tool.get("procurement").is_some_and(|p| !p.is_null()),
                        )
                    })
                    .unwrap();
                let chosen_w =
                    val_f64(_quantity(&chosen, "groove_width_mm").as_ref()).unwrap_or(0.0);
                selected.insert(format!("groove:{}", f_id(feature)), Value::Object(chosen));
                if let Some(dev) = width_deviation(feature, chosen_w) {
                    width_deviations.push(dev);
                }
            }
        }
    }

    let (blade_specs, blade_issues) = groove_blade_corners(features, &selected, allowance, strict);
    corner_specs.extend(blade_specs);
    blockers.extend(blade_issues);

    let hole_feats2 = _hole_features(features);
    let (mut hole_tools, mut hole_blockers, mut hole) = (hooks.select_hole_tools)(
        &hole_feats2,
        config,
        machine,
        material,
        0.0,
        &opts.tolerance_grade,
        opts.hole_preferences.as_ref(),
        opts.general_tolerance.as_deref(),
        opts.stock_front_z,
    )?;
    if !opts.tapping_threads.is_empty() {
        let (ht, hb, h) = select_tap_hole_tools(
            &opts.tapping_threads,
            features,
            config,
            machine,
            material,
            (hole_tools, hole_blockers, hole),
        )?;
        hole_tools = ht;
        hole_blockers = hb;
        hole = h;
    }
    for (k, v) in &hole_tools {
        selected.insert(k.clone(), v.clone());
    }
    blockers.extend(hole_blockers.iter().cloned());
    if let Some(ref h) = hole {
        if hole_blockers.is_empty() {
            let (bore_specs, bore_issues) =
                (hooks.step_corner_specs)(features, &hole_tools, h, machine, allowance, strict)?;
            corner_specs.extend(bore_specs);
            blockers.extend(bore_issues);
        }
    }

    let mut dimensions: Vec<JsonMap<String, Value>> = Vec::new();
    for (duty, tool_val) in &selected {
        let Some(tool) = tool_val.as_object() else {
            continue;
        };
        let aid = tool.get("assembly_id").cloned().unwrap_or(Value::Null);
        for group_key in ["fields", "limits"] {
            if let Some(group) = tool.get(group_key).and_then(Value::as_object) {
                for (name, field_val) in group {
                    let Some(field) = field_val.as_object() else {
                        continue;
                    };
                    if field.get("value").is_some_and(|v| !v.is_null()) {
                        let mut dim = JsonMap::new();
                        dim.insert("duty".to_string(), Value::String(duty.clone()));
                        dim.insert("assembly_id".to_string(), aid.clone());
                        dim.insert("name".to_string(), Value::String(name.clone()));
                        for (fk, fv) in field {
                            dim.insert(fk.clone(), fv.clone());
                        }
                        dimensions.push(dim);
                    }
                }
            }
        }
    }

    let mut devs = public_deviations(&corner_specs);
    let relief_blades = crate::part_grooves::groove_blades(&all_rows, material);
    crate::part_grooves::annotate_corner_relief_availability(&mut devs, features, &relief_blades);
    devs.extend(width_deviations);
    devs.extend(_size_deviations(hole.as_ref()));

    let mut fbf_map = JsonMap::new();
    for (k, v) in finish_by_feature {
        fbf_map.insert(k, Value::String(v));
    }

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(blockers.is_empty()));
    out.insert("tools".to_string(), Value::Object(selected));
    out.insert(
        "blockers".to_string(),
        Value::Array(blockers.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "dimensions".to_string(),
        Value::Array(dimensions.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "hole".to_string(),
        hole.map(Value::Object).unwrap_or(Value::Null),
    );
    out.insert(
        "corner_specs".to_string(),
        Value::Array(corner_specs.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "deviations".to_string(),
        Value::Array(devs.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "warnings".to_string(),
        Value::Array(width_warnings.into_iter().map(Value::Object).collect()),
    );
    out.insert("finish_by_feature".to_string(), Value::Object(fbf_map));
    Ok(out)
}

// py: lathe_cam/uploaded_turning.py::_end_clear_finishers @ a96b9e278b0f
pub fn _end_clear_finishers(
    features: &[JsonMap<String, Value>],
    finish_pool: &[JsonMap<String, Value>],
    rows: &IndexMap<String, JsonMap<String, Value>>,
    finish_by_feature: &IndexMap<String, String>,
    default: &JsonMap<String, Value>,
) -> IndexMap<String, JsonMap<String, Value>> {
    let clears = |tool: &JsonMap<String, Value>, feature: &JsonMap<String, Value>| -> bool {
        let Some(aid) = tool.get("assembly_id").and_then(Value::as_str) else {
            return false;
        };
        let Some(row) = rows.get(aid) else {
            return false;
        };
        let nominal = nominal_tool_geometry(row);
        let Some(polygon) = poly_from_val(nominal.get("cutting_polygon_zr_mm")) else {
            return false;
        };
        let Some(radius) = val_f64(nominal.get("nose_radius_mm")) else {
            return false;
        };
        if radius <= 0.0 {
            return false;
        }
        let pts = pts_zr(feature);
        if pts.is_empty() {
            return false;
        }
        let r = pts[0].1;
        let mut zs: BTreeSet<PyFloat> = BTreeSet::new();
        zs.insert(PyFloat(pts[0].0));
        zs.insert(PyFloat(pts[pts.len() - 1].0));
        zs.into_iter().all(|PyFloat(z)| {
            let mut spec = JsonMap::new();
            spec.insert(
                "centre_zr".to_string(),
                Value::Array(vec![Value::from(z), Value::from(r + radius)]),
            );
            outline_clears(&spec, &polygon, radius, features, "od")
        })
    };
    let default_aid = default.get("assembly_id").and_then(Value::as_str);
    let mut out: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for feature in features {
        let points = pts_zr(feature);
        let fid = f_id(feature);
        if feature.get("side").and_then(Value::as_str) != Some("od")
            || feature.get("kind").and_then(Value::as_str) != Some("cylinder")
            || points.len() != 2
            || (points[0].1 - points[1].1).abs() > 1e-7
            || finish_by_feature.contains_key(fid)
        {
            continue;
        }
        if clears(default, feature) {
            continue;
        }
        if let Some(tool) = finish_pool.iter().find(|t| {
            t.get("assembly_id").and_then(Value::as_str) != default_aid && clears(t, feature)
        }) {
            out.insert(fid.to_string(), tool.clone());
        }
    }
    out
}

// py: lathe_cam/uploaded_turning.py::_open_axial_limits @ ee119b06de34
pub fn _open_axial_limits(
    feature: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> [f64; 2] {
    let pts = pts_zr(feature);
    let radius = pts[0].1;
    let (lo, hi) = if pts[0].0 <= pts[pts.len() - 1].0 {
        (pts[0].0, pts[pts.len() - 1].0)
    } else {
        (pts[pts.len() - 1].0, pts[0].0)
    };
    let my_id = f_id(feature);
    let mut above_lo: Vec<f64> = Vec::new();
    let mut above_hi: Vec<f64> = Vec::new();
    for other in features {
        if f_id(other) == my_id && other == feature {
            continue;
        }
        if !matches!(
            other.get("side").and_then(Value::as_str),
            Some("od" | "radial_wall")
        ) {
            continue;
        }
        let op = pts_zr(other);
        for w in op.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a.1.max(b.1) <= radius + 1e-7 {
                continue;
            }
            let (z0, z1) = if a.1.min(b.1) > radius + 1e-7 {
                if a.0 <= b.0 {
                    (a.0, b.0)
                } else {
                    (b.0, a.0)
                }
            } else {
                let (low, high) = if a.1 < b.1 { (a, b) } else { (b, a) };
                let cross = low.0 + (radius - low.1) * (high.0 - low.0) / (high.1 - low.1);
                if cross <= high.0 {
                    (cross, high.0)
                } else {
                    (high.0, cross)
                }
            };
            if z1 > hi + 1e-7 {
                above_hi.push(z0.max(hi));
            }
            if z0 < lo - 1e-7 {
                above_lo.push(z1.min(lo));
            }
        }
    }
    let lim_lo = above_lo.into_iter().reduce(f64::max).unwrap_or(lo - 1000.0);
    let lim_hi = above_hi.into_iter().reduce(f64::min).unwrap_or(hi + 1000.0);
    [lim_lo, lim_hi]
}

// py: lathe_cam/uploaded_turning.py::_sharp_external_corners @ 3ccdfeddd01b
pub fn _sharp_external_corners(features: &[JsonMap<String, Value>]) -> Vec<CornerJoin> {
    let mut excluded = _groove_owned(features);
    if let Ok(hooks) = axial_hooks() {
        excluded.extend((hooks.internal_walls)(features));
    }
    let filtered: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| !excluded.contains(f_id(f)))
        .cloned()
        .collect();
    concave_joins(&filtered, "od")
}

// py: lathe_cam/uploaded_turning.py::groove_owned_features @ 44c56b81bf9c
pub fn groove_owned_features(
    features: &[JsonMap<String, Value>],
    groove: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let source = source_edges_set(groove);
    let gid = f_id(groove);
    let gside = groove.get("side").and_then(Value::as_str);
    features
        .iter()
        .filter(|f| {
            f_id(f) != gid
                && f.get("kind").and_then(Value::as_str) != Some("groove")
                && !source.is_disjoint(&source_edges_set(f))
                && (f.get("side").and_then(Value::as_str) == Some("radial_wall")
                    || (f.get("side").and_then(Value::as_str) == gside
                        && (f.get("kind").and_then(Value::as_str) == Some("cylinder")
                            || f.get("profile_kind").and_then(Value::as_str) == Some("arc"))))
        })
        .cloned()
        .collect()
}

// py: lathe_cam/uploaded_turning.py::concave_joins @ 933e3171ccce
pub fn concave_joins(features: &[JsonMap<String, Value>], side: &str) -> Vec<CornerJoin> {
    let mut segments: Vec<(&JsonMap<String, Value>, (f64, f64), (f64, f64))> = Vec::new();
    for f in features {
        if f.get("recognition").and_then(Value::as_str) != Some("recognized")
            || f.get("kind").and_then(Value::as_str) == Some("groove")
        {
            continue;
        }
        let fside = f.get("side").and_then(Value::as_str).unwrap_or("");
        if fside != side && fside != "radial_wall" {
            continue;
        }
        let pts = pts_zr(f);
        if pts.len() < 2 {
            continue;
        }
        if f.get("profile_kind").and_then(Value::as_str) == Some("arc") {
            segments.push((f, pts[0], pts[pts.len() - 1]));
        } else {
            for w in pts.windows(2) {
                segments.push((f, w[0], w[1]));
            }
        }
    }
    let tangent =
        |feature: &JsonMap<String, Value>, a: (f64, f64), b: (f64, f64), end: bool| -> (f64, f64) {
            if feature.get("profile_kind").and_then(Value::as_str) == Some("arc") {
                let p = if end { b } else { a };
                let c = feature
                    .get("center_zr_mm")
                    .and_then(Value::as_array)
                    .map(|arr| {
                        (
                            val_f64(arr.first()).unwrap_or(0.0),
                            val_f64(arr.get(1)).unwrap_or(0.0),
                        )
                    })
                    .unwrap_or((0.0, 0.0));
                let sign = if val_f64(feature.get("sweep_rad")).unwrap_or(0.0) > 0.0 {
                    1.0
                } else {
                    -1.0
                };
                return (sign * (c.1 - p.1), sign * (p.0 - c.0));
            }
            (b.0 - a.0, b.1 - a.1)
        };
    let mut corners: Vec<CornerJoin> = Vec::new();
    for &(f, a, b) in &segments {
        for &(other, c, d) in &segments {
            if dist2(b, c) > 1e-7 || (std::ptr::eq(f, other) && a == c) {
                continue;
            }
            let u = tangent(f, a, b, true);
            let v = tangent(other, c, d, false);
            if u.0 * v.1 - u.1 * v.0 < -1e-9 * sc_py::py_hypot(u.0, u.1) * sc_py::py_hypot(v.0, v.1)
            {
                corners.push((f.clone(), other.clone(), b));
            }
        }
    }
    corners
}

// py: lathe_cam/uploaded_turning.py::groove_blade_corners @ 36d964d72e41
pub fn groove_blade_corners(
    features: &[JsonMap<String, Value>],
    selected: &JsonMap<String, Value>,
    allowance: f64,
    strict: bool,
) -> (Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    let by_id: IndexMap<String, &JsonMap<String, Value>> =
        features.iter().map(|f| (f_id(f).to_string(), f)).collect();
    let mut specs: Vec<JsonMap<String, Value>> = Vec::new();
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    for (key, tool_val) in selected {
        let Some(tool) = tool_val.as_object() else {
            continue;
        };
        let Some(gid) = key.strip_prefix("groove:") else {
            continue;
        };
        let Some(&groove) = by_id.get(gid) else {
            continue;
        };
        let radius = val_f64(_quantity(tool, "nose_radius_mm").as_ref()).filter(|&x| x != 0.0);
        let width = val_f64(_quantity(tool, "groove_width_mm").as_ref()).filter(|&x| x != 0.0);
        let (Some(radius), Some(width)) = (radius, width) else {
            continue;
        };
        if groove.get("kind").and_then(Value::as_str) != Some("groove") {
            continue;
        }
        let sign = if groove.get("side").and_then(Value::as_str) == Some("id") {
            -1.0
        } else {
            1.0
        };
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let tool_role = if sign < 0.0 {
            "groove_internal"
        } else {
            "groove_external"
        };
        let owned = groove_owned_features(features, groove);
        let gside_str = groove.get("side").and_then(Value::as_str).unwrap_or("od");
        let sharp_corners = concave_joins(&owned, gside_str);
        // When the groove already models root fillets >= the blade nose radius on every corner
        // (no sharp concave joins and no under-sized root fillet arcs), the blade produces the
        // modeled groove geometry with zero corner deviation — even under strict mode (d2o#2352).
        let rf_z0 = val_f64(groove.get("root_fillet_z0_mm"));
        let rf_z1 = val_f64(groove.get("root_fillet_z1_mm"));
        let undersized_fillet = [rf_z0, rf_z1]
            .into_iter()
            .flatten()
            .any(|rf| rf > 0.0 && rf < radius - 1e-7);
        if sharp_corners.is_empty() && !undersized_fillet {
            continue;
        }
        if strict || radius > allowance + 1e-9 {
            let allow_eff = if strict { 0.0 } else { allowance };
            let mut vals = JsonMap::new();
            vals.insert("nose_radius_mm".to_string(), Value::from(radius));
            vals.insert("allowance_mm".to_string(), Value::from(allow_eff));
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert(
                "detail".to_string(),
                Value::String("groove_corner_radius_not_allowed".to_string()),
            );
            b.insert(
                "tool_role".to_string(),
                Value::String(tool_role.to_string()),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(vec![Value::String(f_id(groove).to_string())]),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "The {aid} blade leaves its {} mm nose radius in the groove corners; the request allows {} mm.",
                    fmt_g(radius),
                    fmt_g(allow_eff),
                )),
            );
            b.insert("values".to_string(), Value::Object(vals));
            blockers.push(b);
            continue;
        }
        if !sharp_corners.is_empty() {
            match groove_corner_specs(groove, &owned, width, radius, sign, allowance, aid) {
                Ok(sp) => specs.extend(sp),
                Err(exc) => {
                    let mut vals = JsonMap::new();
                    vals.insert("nose_radius_mm".to_string(), Value::from(radius));
                    let mut b = JsonMap::new();
                    b.insert(
                        "code".to_string(),
                        Value::String("tool_missing_for_feature".to_string()),
                    );
                    b.insert(
                        "detail".to_string(),
                        Value::String("groove_corner_unreachable".to_string()),
                    );
                    b.insert(
                        "tool_role".to_string(),
                        Value::String(tool_role.to_string()),
                    );
                    b.insert(
                        "feature_ids".to_string(),
                        Value::Array(vec![Value::String(f_id(groove).to_string())]),
                    );
                    b.insert(
                        "message".to_string(),
                        Value::String(format!(
                            "The {aid} blade cannot make the groove corner: {}.",
                            exc.message()
                        )),
                    );
                    b.insert("values".to_string(), Value::Object(vals));
                    blockers.push(b);
                }
            }
        }
    }
    (specs, blockers)
}

// py: lathe_cam/uploaded_turning.py::_size_deviations @ 833aee92e37d
pub fn _size_deviations(hole: Option<&JsonMap<String, Value>>) -> Vec<JsonMap<String, Value>> {
    let empty = JsonMap::new();
    let h = hole.unwrap_or(&empty);
    let runs: Vec<&JsonMap<String, Value>> = match h.get("runs").and_then(Value::as_array) {
        Some(arr) if !arr.is_empty() => arr
            .iter()
            .filter_map(|r| r.as_object()?.get("hole")?.as_object())
            .collect(),
        _ => vec![h],
    };
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    for run_hole in runs {
        if let Some(changes) = run_hole.get("size_changes").and_then(Value::as_array) {
            for ch_val in changes {
                if let Some(ch) = ch_val.as_object() {
                    let mut row = JsonMap::new();
                    row.insert(
                        "kind".to_string(),
                        Value::String("drilled_bore_size".to_string()),
                    );
                    for (k, v) in ch {
                        row.insert(k.clone(), v.clone());
                    }
                    out.push(row);
                }
            }
        }
    }
    out
}

// py: lathe_cam/uploaded_turning.py::_used_paths @ 87852ba59430
pub fn _used_paths(selection: &JsonMap<String, Value>) -> Vec<String> {
    let mut paths: BTreeSet<String> = BTreeSet::new();
    if let Some(tools) = selection.get("tools").and_then(Value::as_object) {
        for tool_val in tools.values() {
            let Some(tool) = tool_val.as_object() else {
                continue;
            };
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            if let Some(fields) = tool.get("fields").and_then(Value::as_object) {
                for (name, field_val) in fields {
                    if field_val
                        .as_object()
                        .and_then(|f| f.get("value"))
                        .is_some_and(|v| !v.is_null())
                    {
                        paths.insert(format!("tools.{aid}.{name}"));
                    }
                }
            }
            paths.insert("setup.x_offset_mm".to_string());
            paths.insert("setup.z_offset_mm".to_string());
        }
    }
    paths.into_iter().collect()
}

// py: lathe_cam/uploaded_turning.py::groove_overhang @ 15ce1bbb0506
pub fn groove_overhang(
    features: &[JsonMap<String, Value>],
    groove: &JsonMap<String, Value>,
) -> Option<(f64, f64)> {
    if groove.get("side").and_then(Value::as_str) != Some("od") {
        return None;
    }
    let gz0 = val_f64(groove.get("z0_mm"))?;
    let gz1 = val_f64(groove.get("z1_mm"))?;
    let entry = val_f64(groove.get("entry_diameter_mm"))? / 2.0;
    let (lo, hi) = if gz0 <= gz1 { (gz0, gz1) } else { (gz1, gz0) };
    let mut found: Option<(f64, f64)> = None;
    for feature in features {
        if feature.get("side").and_then(Value::as_str) != Some("id") {
            continue;
        }
        let pts = pts_zr(feature);
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let z0 = lo.max(a.0.min(b.0));
            let z1 = hi.min(a.0.max(b.0));
            if z1 - z0 > 1e-6 && a.1.min(b.1) > entry + 1e-6 {
                let radius = a.1.min(b.1);
                if found.is_none_or(|(d, _)| radius < d / 2.0) {
                    found = Some((2.0 * radius, z1 - z0));
                }
            }
        }
    }
    found
}

// py: lathe_cam/uploaded_turning.py::face_groove_collars @ ef93dcfaa0fe
pub fn face_groove_collars(features: &[JsonMap<String, Value>]) -> IndexMap<String, f64> {
    let mut tops: IndexMap<String, f64> = IndexMap::new();
    for groove in features {
        if groove.get("kind").and_then(Value::as_str) != Some("face_groove") {
            continue;
        }
        let (Some(z0), Some(z1)) = (val_f64(groove.get("z0_mm")), val_f64(groove.get("z1_mm")))
        else {
            continue;
        };
        let top = z0.max(z1);
        let source = source_edges_set(groove);
        let gid = f_id(groove);
        for f in features {
            let points = pts_zr(f);
            if f_id(f) != gid
                && f.get("kind").and_then(Value::as_str) == Some("cylinder")
                && f.get("side").and_then(Value::as_str) == Some("od")
                && points.len() == 2
                && !source.is_disjoint(&source_edges_set(f))
                && points[0].0.max(points[1].0) > top + 1e-6
            {
                tops.insert(f_id(f).to_string(), top);
            }
        }
    }
    tops
}

// py: lathe_cam/uploaded_turning.py::face_groove_mouths @ 100c39f03153
pub fn face_groove_mouths(
    features: &[JsonMap<String, Value>],
) -> IndexMap<String, JsonMap<String, Value>> {
    let mut mouths: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for groove in features {
        if groove.get("kind").and_then(Value::as_str) != Some("face_groove") {
            continue;
        }
        let Some(gz1) = val_f64(groove.get("z1_mm")) else {
            continue;
        };
        let gz0 = val_f64(groove.get("z0_mm")).unwrap_or(gz1);
        let top = gz0.max(gz1);
        let r_in = val_f64(groove.get("r_in_mm")).unwrap_or(0.0);
        let r_out = val_f64(groove.get("r_out_mm")).unwrap_or(0.0);
        let mut inner: Option<Value> = None;
        let mut outer: Option<Value> = None;
        let mut fids: Vec<Value> = Vec::new();
        for f in features {
            let points = pts_zr(f);
            if f.get("kind").and_then(Value::as_str) != Some("chamfer") || points.len() != 2 {
                continue;
            }
            let (low, high) = if points[0].0 <= points[1].0 {
                (points[0], points[1])
            } else {
                (points[1], points[0])
            };
            if high.0 - low.0 > FACE_GROOVE_MOUTH_MAX_MM + 1e-9
                || high.0 <= top + 1e-7
                || (low.0 - top).abs() > 1e-6
                || (high.1 - low.1).abs() > FACE_GROOVE_MOUTH_MAX_MM + 1e-9
            {
                continue;
            }
            if (low.1 - r_in).abs() < 1e-6 && high.1 < r_in - 1e-7 && inner.is_none() {
                inner = Some(Value::Array(vec![
                    Value::Array(vec![Value::from(high.0), Value::from(high.1)]),
                    Value::Array(vec![Value::from(low.0), Value::from(low.1)]),
                ]));
            } else if (low.1 - r_out).abs() < 1e-6 && high.1 > r_out + 1e-7 && outer.is_none() {
                outer = Some(Value::Array(vec![
                    Value::Array(vec![Value::from(low.0), Value::from(low.1)]),
                    Value::Array(vec![Value::from(high.0), Value::from(high.1)]),
                ]));
            } else {
                continue;
            }
            fids.push(Value::String(f_id(f).to_string()));
        }
        if !fids.is_empty() {
            let mut found = JsonMap::new();
            found.insert("inner".to_string(), inner.unwrap_or(Value::Null));
            found.insert("outer".to_string(), outer.unwrap_or(Value::Null));
            found.insert("feature_ids".to_string(), Value::Array(fids));
            mouths.insert(f_id(groove).to_string(), found);
        }
    }
    mouths
}

// py: lathe_cam/uploaded_turning.py::_face_groove_parts @ adfc617cadd2
pub fn _face_groove_parts(features: &[JsonMap<String, Value>]) -> BTreeSet<String> {
    let collars = face_groove_collars(features);
    let mut parts: BTreeSet<String> = face_groove_mouths(features)
        .values()
        .flat_map(|m| {
            m.get("feature_ids")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_str().map(ToString::to_string))
        })
        .collect();
    for groove in features {
        if groove.get("kind").and_then(Value::as_str) == Some("face_groove") {
            let source = source_edges_set(groove);
            let gid = f_id(groove);
            for f in features {
                let fid = f_id(f);
                if fid != gid
                    && f.get("kind").and_then(Value::as_str) != Some("groove")
                    && !source.is_disjoint(&source_edges_set(f))
                    && !collars.contains_key(fid)
                {
                    parts.insert(fid.to_string());
                }
            }
        }
    }
    parts
}

// py: lathe_cam/uploaded_turning.py::_hole_features @ c52a62014bc6
pub fn _hole_features(features: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    let parts = _face_groove_parts(features);
    features
        .iter()
        .filter(|f| !parts.contains(f_id(f)))
        .cloned()
        .collect()
}

// py: lathe_cam/uploaded_turning.py::clip_face_groove_collars @ e17ba7ce982b
pub fn clip_face_groove_collars(
    features: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let tops = face_groove_collars(features);
    features
        .iter()
        .map(|f| {
            let fid = f_id(f);
            if let Some(&top) = tops.get(fid) {
                let pts = pts_zr(f);
                if pts.len() == 2 {
                    let ((za, r), (zb, _)) = (pts[0], pts[1]);
                    let clipped = if za > zb {
                        vec![(za, r), (top, r)]
                    } else {
                        vec![(top, r), (zb, r)]
                    };
                    let mut out = f.clone();
                    out.insert(
                        "points_zr".to_string(),
                        Value::Array(
                            clipped
                                .into_iter()
                                .map(|(z, rad)| {
                                    Value::Array(vec![Value::from(z), Value::from(rad)])
                                })
                                .collect(),
                        ),
                    );
                    return out;
                }
            }
            f.clone()
        })
        .collect()
}

// py: lathe_cam/uploaded_turning.py::_groove_owned @ be90544a13c9
pub fn _groove_owned(features: &[JsonMap<String, Value>]) -> BTreeSet<String> {
    let mut owned: BTreeSet<String> = BTreeSet::new();
    let collars = face_groove_collars(features);
    let mouths = face_groove_mouths(features);
    for groove in features {
        let kind = groove.get("kind").and_then(Value::as_str).unwrap_or("");
        if kind == "face_groove" {
            let source = source_edges_set(groove);
            let gid = f_id(groove);
            for f in features {
                let fid = f_id(f);
                if fid != gid
                    && f.get("kind").and_then(Value::as_str) != Some("groove")
                    && !source.is_disjoint(&source_edges_set(f))
                    && !collars.contains_key(fid)
                {
                    owned.insert(fid.to_string());
                }
            }
            if let Some(m) = mouths.get(gid) {
                if let Some(arr) = m.get("feature_ids").and_then(Value::as_array) {
                    for v in arr {
                        if let Some(s) = v.as_str() {
                            owned.insert(s.to_string());
                        }
                    }
                }
            }
            continue;
        }
        if kind != "groove" {
            continue;
        }
        let source = source_edges_set(groove);
        let gside = groove.get("side").and_then(Value::as_str);
        let floor = features.iter().find(|feature| {
            feature.get("kind").and_then(Value::as_str) == Some("cylinder")
                && feature.get("side").and_then(Value::as_str) == gside
                && !source.is_disjoint(&source_edges_set(feature))
        });
        let Some(floor) = floor else {
            continue;
        };
        if pts_zr(floor).is_empty() {
            continue;
        }
        owned.insert(f_id(floor).to_string());
        for feature in features {
            let fside = feature.get("side").and_then(Value::as_str);
            let is_wall = fside == Some("radial_wall");
            let is_root_arc = fside == gside
                && feature.get("profile_kind").and_then(Value::as_str) == Some("arc");
            if (is_wall || is_root_arc) && !source.is_disjoint(&source_edges_set(feature)) {
                owned.insert(f_id(feature).to_string());
            }
        }
    }
    owned
}

// py: lathe_cam/uploaded_turning.py::_cutoff_wall @ af8630ad2a76
pub fn _cutoff_wall(features: &[JsonMap<String, Value>]) -> Option<JsonMap<String, Value>> {
    features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("radial_wall")
                && f.get("recognition").and_then(Value::as_str) == Some("recognized")
                && !pts_zr(f).is_empty()
        })
        .min_by(|a, b| pts_zr(a)[0].0.total_cmp(&pts_zr(b)[0].0))
        .cloned()
}

// py: lathe_cam/uploaded_turning.py::parting_depth @ 7f62779bd6d0
pub fn parting_depth(
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
) -> Option<(JsonMap<String, Value>, f64, f64)> {
    let wall = _cutoff_wall(features)?;
    let inner = pts_zr(&wall)
        .into_iter()
        .map(|p| p.1)
        .fold(f64::INFINITY, f64::min);
    let stop = if inner > 1e-6 {
        (inner - PARTING_BORE_OVERLAP_MM).max(0.0)
    } else {
        0.0
    };
    let stock_r = val_f64(stock.get("radius_mm"))?;
    Some((wall, stock_r - stop, inner))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::load_machine;
    use serde_json::json;

    fn json_obj(v: Value) -> JsonMap<String, Value> {
        v.as_object().cloned().unwrap()
    }

    fn stepped_od_features(step_height_mm: f64) -> Vec<JsonMap<String, Value>> {
        let r0 = 5.5;
        let r1 = r0 + step_height_mm;
        vec![
            json_obj(json!({
                "feature_id": "profile:section:0:4",
                "recognition": "recognized",
                "kind": "plane",
                "side": "radial_wall",
                "points_zr": [[0.0, 0.0], [0.0, r0]]
            })),
            json_obj(json!({
                "feature_id": "profile:section:0:5",
                "recognition": "recognized",
                "kind": "cylinder",
                "side": "od",
                "diameter_min_mm": 2.0 * r0,
                "diameter_max_mm": 2.0 * r0,
                "points_zr": [[0.0, r0], [-12.0, r0]]
            })),
            json_obj(json!({
                "feature_id": "profile:section:0:6",
                "recognition": "recognized",
                "kind": "plane",
                "side": "radial_wall",
                "points_zr": [[-12.0, r0], [-12.0, r1]]
            })),
            json_obj(json!({
                "feature_id": "profile:section:0:7",
                "recognition": "recognized",
                "kind": "cylinder",
                "side": "od",
                "diameter_min_mm": 2.0 * r1,
                "diameter_max_mm": 2.0 * r1,
                "points_zr": [[-12.0, r1], [-24.0, r1]]
            })),
        ]
    }

    #[test]
    fn pt010784_select_tools_accepts_exact_0p20mm_step_and_distinguishes_short_segment_vs_body_reach()
    {
        crate::init_runtime_hooks();
        let machine = load_machine(&crate::machine::default_machine_id()).unwrap();
        let config = development_configuration(Some(&machine)).unwrap();
        let material = json!({"grade": "1.4112", "iso_group": "M", "hardness_hb": 250.0});
        let opts = SelectToolsOptions::default_opts();

        // 1. PT-010784 exact 0.20 mm step (Ø11.0 -> Ø11.4 at Z = -12) must succeed with R0.2 tool.
        let mut exact_feats = stepped_od_features(0.20);
        let exact_res = select_tools(&mut exact_feats, &config, &material, Some(&machine), &opts)
            .expect("select_tools on exact 0.20 mm step");
        assert_eq!(
            exact_res.get("ok"),
            Some(&Value::Bool(true)),
            "exact 0.20 mm OD step must succeed with R0.2 finish tool, blockers: {:?}",
            exact_res.get("blockers")
        );
        let ext_fin = exact_res["tools"]["external_finish"]
            .as_object()
            .expect("external_finish selected");
        let nose_r = _quantity(ext_fin, "nose_radius_mm")
            .and_then(|v| val_f64(Some(&v)))
            .unwrap_or(0.0);
        assert!(
            (nose_r - 0.2).abs() <= 1e-6,
            "expected R0.2 finish insert for 0.20 mm step, got {nose_r}"
        );

        // 2. Truly short 0.05 mm step (< R0.2): body reaches, only segment length fails (Bug 1C).
        let mut short_feats = stepped_od_features(0.05);
        let short_res = select_tools(&mut short_feats, &config, &material, Some(&machine), &opts)
            .expect("select_tools on 0.05 mm step");
        assert_eq!(short_res.get("ok"), Some(&Value::Bool(false)));
        let short_blocker = short_res["blockers"]
            .as_array()
            .unwrap()
            .iter()
            .find(|b| b["code"] == "profile_corner_tool_unavailable")
            .expect("expected profile_corner_tool_unavailable for 0.05 mm step");
        let short_msg = short_blocker["message"].as_str().unwrap();
        assert!(
            short_msg.contains("An insert body reaches the corner")
                && short_msg.contains("shorter than the smallest available nose radius"),
            "short-segment blocker must report segment-length limit, not body reach failure; got: {short_msg}"
        );
        assert!(
            !short_msg.contains("no insert body reaches the corner"),
            "short-segment blocker must not claim no insert body reaches the corner; got: {short_msg}"
        );

        // 3. Genuine body-unreachable corner (narrow 20-deg angled relief with 5 mm walls):
        //    segment lengths are plenty (> 5 mm), so body collision genuinely blocks reach.
        let mut narrow_feats = vec![
            json_obj(json!({
                "feature_id": "profile:section:0:1",
                "recognition": "recognized",
                "kind": "cylinder",
                "side": "od",
                "diameter_min_mm": 11.0,
                "diameter_max_mm": 11.0,
                "points_zr": [[0.0, 5.5], [-12.0, 5.5]]
            })),
            json_obj(json!({
                "feature_id": "profile:section:0:2",
                "recognition": "recognized",
                "kind": "taper",
                "side": "od",
                "diameter_min_mm": 11.0,
                "diameter_max_mm": 14.5,
                "points_zr": [[-12.0, 5.5], [-7.301536896, 7.210100717]]
            })),
        ];
        let narrow_res =
            select_tools(&mut narrow_feats, &config, &material, Some(&machine), &opts)
                .expect("select_tools on narrow 20-deg relief");
        assert_eq!(narrow_res.get("ok"), Some(&Value::Bool(false)));
        let narrow_blocker = narrow_res["blockers"]
            .as_array()
            .unwrap()
            .iter()
            .find(|b| b["code"] == "profile_corner_tool_unavailable")
            .expect("expected profile_corner_tool_unavailable for narrow relief");
        let narrow_msg = narrow_blocker["message"].as_str().unwrap();
        assert!(
            narrow_msg.contains("no insert body reaches the corner"),
            "genuine body-unreachable corner must still report body reach failure; got: {narrow_msg}"
        );
    }
}
