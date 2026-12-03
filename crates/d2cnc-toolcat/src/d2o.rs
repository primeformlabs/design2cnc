//! The D2O names of a catalogue row: its D2O tool category and its params in the D2O spec names
//! (d2o#1114, #1157). Ported 1:1 from `tool_catalogue/d2o.py`.

use sc_py::{py_format, IndexMap, JsonMap, PyFormatValue, Value};

fn category_lookup(family: &str) -> Option<&'static str> {
    match family {
        "turning_insert" => Some("turning_insert"),
        "grooving_insert" => Some("grooving_insert"),
        "threading_insert" => Some("threading_insert"),
        "milling_insert" => Some("milling_insert"),
        "u_drill_insert" => Some("u_drill_insert"),
        "external_turning_holder" => Some("turning_holder"),
        "grooving_holder" => Some("grooving_holder"),
        "threading_holder" => Some("threading_holder"),
        "boring_bar" => Some("boring_bar"),
        "u_drill" => Some("lathe_drill"),
        "knurling_tool" => Some("knurling_tool"),
        "twist_drill" => Some("drill_bit"),
        "spot_drill" => Some("spot_drill"),
        "centre_drill" => Some("centre_drill"),
        "flat_bottom_drill" => Some("drill_bit"),
        "morse_taper_reamer" => Some("reamer"),
        "step_drill" => Some("step_drill"),
        "reamer" => Some("reamer"),
        "tap" => Some("tap"),
        "end_mill" => Some("end_mill"),
        "ball_end_mill" => Some("end_mill"),
        "corner_radius_end_mill" => Some("end_mill"),
        "roughing_end_mill" => Some("end_mill"),
        "shoulder_mill" => Some("indexable_end_mill"),
        "high_feed_mill" => Some("indexable_end_mill"),
        "face_mill" => Some("face_mill"),
        "thread_mill" => Some("thread_mill"),
        "chamfer_mill" => Some("chamfer_mill"),
        "t_slot_cutter" => Some("t_slot_cutter"),
        "dovetail_cutter" => Some("dovetail_cutter"),
        "boring_head" => Some("boring_head"),
        "boring_bar_sleeve" => Some("lathe_socket"),
        "morse_sleeve" => Some("lathe_socket"),
        "drill_chuck" => Some("lathe_socket"),
        "drill_arbor" => Some("lathe_socket"),
        "er_collet_chuck" => Some("lathe_socket"),
        "bt40_holder" => Some("tool_holder"),
        "er_collet" => Some("collet"),
        _ => None,
    }
}

fn end_type_lookup(family: &str) -> Option<&'static str> {
    match family {
        "end_mill" => Some("Flat"),
        "ball_end_mill" => Some("Ball"),
        "corner_radius_end_mill" => Some("Corner radius"),
        "roughing_end_mill" => Some("Roughing"),
        _ => None,
    }
}

fn length_class_lookup(value: &str) -> Option<&'static str> {
    match value {
        "stub" => Some("Stub"),
        "jobber" => Some("Jobber"),
        "long" => Some("Long series"),
        "extra_long" => Some("Extra long"),
        _ => None,
    }
}

fn tap_type_lookup(value: &str) -> Option<&'static str> {
    match value {
        "spiral_point" => Some("Spiral point"),
        "spiral_flute" => Some("Spiral flute"),
        "forming" => Some("Forming"),
        _ => None,
    }
}

fn coating_lookup(value: &str) -> Option<&'static str> {
    match value {
        "TiN" => Some("TiN"),
        "TiCN" => Some("TiCN"),
        "TiAlN" => Some("TiAlN"),
        "PVD TiAlN" => Some("TiAlN"),
        "AlTiN" => Some("AlTiN"),
        "DLC" => Some("DLC"),
        _ => None,
    }
}

fn application_lookup(value: &str) -> Option<&'static str> {
    match value {
        "P" => Some("P (steel)"),
        "M" => Some("M (stainless)"),
        "K" => Some("K (cast iron)"),
        "N" => Some("N (non-ferrous)"),
        "S" => Some("S (superalloys)"),
        "H" => Some("H (hardened)"),
        _ => None,
    }
}

fn holder_type_lookup(value: &str) -> Option<&'static str> {
    match value {
        "er_chuck" => Some("ER collet chuck"),
        "side_lock" => Some("Side lock"),
        "shell_mill_arbor" => Some("Shell mill arbor"),
        "drill_chuck" => Some("Drill chuck"),
        "tapping" => Some("Tapping"),
        _ => None,
    }
}

fn is_nose_radius(family: &str) -> bool {
    matches!(
        family,
        "turning_insert" | "grooving_insert" | "u_drill_insert"
    )
}

fn py_val_eq(a: &Value, b: &Value) -> bool {
    if a == b {
        return true;
    }
    match (a.as_f64(), b.as_f64()) {
        (Some(fa), Some(fb)) => fa == fb,
        _ => false,
    }
}

// py: tool_catalogue/d2o.py::category @ 7b72498ab17c
pub fn category(family: &str) -> &'static str {
    category_lookup(family).unwrap_or("other")
}

// py: tool_catalogue/d2o.py::_number @ 649a9e6ea932
pub fn _number(value: &Value) -> String {
    if let Some(n) = value.as_number() {
        if n.is_f64() {
            let f = n.as_f64().unwrap_or(0.0);
            return py_format("g", PyFormatValue::Float(f)).unwrap_or_else(|_| format!("{f}"));
        }
        if let Some(i) = n.as_i64() {
            return i.to_string();
        }
        if let Some(u) = n.as_u64() {
            return u.to_string();
        }
    }
    if let Some(s) = value.as_str() {
        return s.to_string();
    }
    value.to_string()
}

// py: tool_catalogue/d2o.py::_tool_material @ 8f54e3209985
pub fn _tool_material(row: &Value) -> Option<&'static str> {
    let text = row.get("tool_material").and_then(Value::as_str)?;
    if text == "carbide" {
        let item_kind = row.get("item_kind").and_then(Value::as_str).unwrap_or("");
        return Some(if item_kind == "solid" {
            "Solid carbide"
        } else {
            "Carbide"
        });
    }
    match text {
        "HSS" => Some("HSS"),
        "HSS-Co" => Some("HSS-Co"),
        "HSS-E" => Some("HSS-Co"),
        _ => None,
    }
}

// py: tool_catalogue/d2o.py::specs @ 741b7ad0ee81
pub fn specs(row: &Value) -> JsonMap<String, Value> {
    let family = row.get("family").and_then(Value::as_str).unwrap_or("");
    let params_map = row.get("params").and_then(Value::as_object);

    let mut rename: IndexMap<&'static str, &'static str> = IndexMap::new();
    rename.insert("insert_code", "iso_code");
    rename.insert("holder_code", "iso_code");
    rename.insert("bar_code", "iso_code");
    rename.insert("profile_angle_deg", "profile_angle");
    rename.insert("flute_length_mm", "length_of_cut_mm");
    rename.insert("pockets", "insert_pockets");

    match family {
        "reamer" => {
            rename.insert("lead_angle_deg", "point_angle_deg");
        }
        "step_drill" => {
            rename.insert("d1_mm", "diameter_mm");
        }
        "boring_bar_sleeve" => {
            rename.insert("outer_diameter_mm", "shank_diameter_mm");
        }
        "er_collet" => {
            rename.insert("er_size", "system");
            rename.insert("nominal_mm", "size_mm");
        }
        "external_turning_holder" => {
            rename.insert("shank_height_mm", "shank_mm");
        }
        _ => {}
    }

    if is_nose_radius(family) {
        rename.insert("corner_radius_mm", "nose_radius_mm");
    }
    let item_kind = row.get("item_kind").and_then(Value::as_str).unwrap_or("");
    if item_kind == "holder" || item_kind == "holding" {
        rename.insert("insert_seat", "insert_iso_code");
    }

    let mut out: JsonMap<String, Value> = JsonMap::new();
    if let Some(params) = params_map {
        for (name, value) in params {
            let new_name = rename
                .get(name.as_str())
                .copied()
                .unwrap_or_else(|| name.as_str());
            out.insert(new_name.to_string(), value.clone());
        }

        if out.contains_key("length_class") {
            out.shift_remove("length_class");
            if let Some(lc) = params.get("length_class").and_then(Value::as_str) {
                if let Some(mapped) = length_class_lookup(lc) {
                    out.insert(
                        "length_class".to_string(),
                        Value::String(mapped.to_string()),
                    );
                }
            }
        }
        if out.contains_key("tap_type") {
            if let Some(tt) = params.get("tap_type").and_then(Value::as_str) {
                let mapped = tap_type_lookup(tt).unwrap_or(tt);
                out.insert("tap_type".to_string(), Value::String(mapped.to_string()));
            }
        }
        if let (Some(pmin), Some(pmax)) = (params.get("pitch_min_mm"), params.get("pitch_max_mm")) {
            out.insert(
                "pitch_range".to_string(),
                Value::String(format!("{}-{}", _number(pmin), _number(pmax))),
            );
        }
        if family == "twist_drill" {
            if let Some(shank) = params.get("shank").and_then(Value::as_str) {
                out.insert(
                    "shank".to_string(),
                    Value::String(
                        if shank == "straight" {
                            "Straight"
                        } else {
                            "Taper (MT)"
                        }
                        .to_string(),
                    ),
                );
            }
        }
        if let Some(end_type) = end_type_lookup(family) {
            out.insert("end_type".to_string(), Value::String(end_type.to_string()));
        }
        if family == "grooving_holder" {
            if let (Some(wmin), Some(wmax)) =
                (params.get("width_min_mm"), params.get("width_max_mm"))
            {
                if !wmax.is_null() && py_val_eq(wmin, wmax) {
                    out.insert("width_mm".to_string(), wmin.clone());
                }
            }
        }
        if family == "bt40_holder" {
            out.insert("taper".to_string(), Value::String("BT40".to_string()));
            if let Some(ht) = params.get("type").and_then(Value::as_str) {
                if let Some(mapped) = holder_type_lookup(ht) {
                    out.insert("holder_type".to_string(), Value::String(mapped.to_string()));
                }
            }
        }
        if family == "morse_sleeve" {
            let outer = params.get("outer").and_then(Value::as_str).unwrap_or("");
            let inner = params.get("inner").and_then(Value::as_str).unwrap_or("");
            out.insert(
                "taper".to_string(),
                Value::String(format!("{outer}-{inner}")),
            );
        }
        if family == "drill_arbor" {
            let tfrom = params
                .get("taper_from")
                .and_then(Value::as_str)
                .unwrap_or("");
            let tto = params.get("taper_to").and_then(Value::as_str).unwrap_or("");
            out.insert("taper".to_string(), Value::String(format!("{tfrom}-{tto}")));
        }
    }

    if matches!(
        family,
        "u_drill"
            | "boring_bar_sleeve"
            | "morse_sleeve"
            | "drill_chuck"
            | "drill_arbor"
            | "er_collet_chuck"
    ) && !out.contains_key("iso_code")
    {
        if let Some(oc) = row.get("order_code") {
            out.insert("iso_code".to_string(), oc.clone());
        }
    }
    if item_kind == "insert" {
        if let Some(groups) = row.get("material_groups").and_then(Value::as_array) {
            if groups.len() == 1 {
                if let Some(g) = groups[0].as_str() {
                    if let Some(app) = application_lookup(g) {
                        out.insert("application".to_string(), Value::String(app.to_string()));
                    }
                }
            }
        }
    }
    if item_kind == "solid" || item_kind == "insert" {
        if let Some(material) = _tool_material(row) {
            out.insert(
                "tool_material".to_string(),
                Value::String(material.to_string()),
            );
        }
        let coating_val = row.get("coating");
        let coating = match coating_val {
            None | Some(Value::Null) => Some("Uncoated"),
            Some(Value::String(s)) => coating_lookup(s.as_str()),
            _ => None,
        };
        if let Some(c) = coating {
            out.insert("coating".to_string(), Value::String(c.to_string()));
        }
    }
    out
}
