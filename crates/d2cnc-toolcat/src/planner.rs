//! Lathe planner rows from the market catalogue (step-classifier#158 part 2, d2o#1156).
//! Ported 1:1 from `tool_catalogue/planner.py`.

use crate::catalogue;
use sc_py::{
    py_format, py_int, py_max_by_key, py_min_by_key, py_round, py_sorted_by_key, BTreeSet,
    IndexMap, JsonMap, PyFloat, PyFormatValue, Value,
};

pub const SOURCE: &str = "standard catalogue";
pub const MORSE_SOCKET: &str = "OD40-MT4";
pub const MORSE_SOCKET_TAPER: &str = "MT4";
pub const MIN_SLEEVE_SHANK_MM: f64 = 2.5;

fn materials_for_group(g: &str) -> &'static [&'static str] {
    match g {
        "P" => &["mild_steel", "steel", "carbon_steel"],
        "M" => &["stainless_steel", "stainless"],
        "K" => &["cast_iron"],
        "N" => &["aluminium", "non_ferrous", "brass", "copper"],
        _ => &[],
    }
}

pub fn bar_socket(shank: i64) -> Option<&'static str> {
    match shank {
        8 => Some("LML-40-08"),
        12 => Some("LML-40-12"),
        16 => Some("LML-40-16"),
        20 => Some("LML-40-20"),
        25 => Some("LML-40-25"),
        32 => Some("LML-40-32"),
        _ => None,
    }
}

const BAR_SOCKET_SIZES: &[i64] = &[8, 12, 16, 20, 25, 32];

fn straight_drill_std(standard: &str) -> Option<&'static str> {
    match standard {
        "DIN 338" => Some("DIN338"),
        "DIN 340" => Some("DIN340"),
        "DIN 6537" => Some("DIN6537"),
        _ => None,
    }
}

fn chipbreaker_spec(name: &str) -> (&'static str, &'static str, f64, f64) {
    match name {
        "finishing" => ("od_finish", "finish", 0.5, 0.2),
        "polished" => ("od_finish", "polished_positive", 1.0, 0.2),
        "medium" => ("od_rough", "medium", 3.0, 0.4),
        "roughing" => ("od_rough", "roughing", 5.0, 0.6),
        _ => ("od_rough", "medium", 3.0, 0.4),
    }
}

fn v_str<'a>(v: &'a Value, key: &str) -> &'a str {
    v.get(key).and_then(Value::as_str).unwrap_or("")
}

fn v_f64(v: &Value, key: &str) -> f64 {
    v.get(key).and_then(Value::as_f64).unwrap_or(0.0)
}

fn v_i64(v: &Value, key: &str) -> i64 {
    v.get(key).and_then(Value::as_i64).unwrap_or(0)
}

fn v_groups(v: &Value) -> Vec<String> {
    v.get("material_groups")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(String::from))
                .collect()
        })
        .unwrap_or_default()
}

fn fmt_g(x: f64) -> String {
    py_format("g", PyFormatValue::Float(x)).unwrap_or_else(|_| format!("{x}"))
}

fn fmt_g_val(v: &Value) -> String {
    if let Some(n) = v.as_number() {
        if n.is_f64() {
            return fmt_g(n.as_f64().unwrap_or(0.0));
        }
        if let Some(i) = n.as_i64() {
            return i.to_string();
        }
        if let Some(u) = n.as_u64() {
            return u.to_string();
        }
    }
    v.as_str()
        .map(String::from)
        .unwrap_or_else(|| v.to_string())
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

fn fkey3(v: f64) -> u64 {
    let r = py_round(v, 3);
    let n = if r == 0.0 { 0.0 } else { r };
    n.to_bits()
}

// py: tool_catalogue/planner.py::_materials @ 45563d4c7255
pub fn _materials(groups: &[String]) -> Vec<String> {
    let mut set: BTreeSet<String> = BTreeSet::new();
    for g in groups {
        for &m in materials_for_group(g) {
            set.insert(m.to_string());
        }
    }
    set.into_iter().collect()
}

// py: tool_catalogue/planner.py::_rows @ 5a433f486a13
pub fn _rows(family: &str) -> Vec<Value> {
    catalogue()
        .get("rows")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter(|r| v_str(r, "family") == family)
                .cloned()
                .collect()
        })
        .unwrap_or_default()
}

// py: tool_catalogue/planner.py::_base @ 5ff92a8b6be9
pub fn _base(
    aid: String,
    role: &str,
    price: i64,
    ids: Vec<String>,
    groups: &[String],
    fields: Vec<(&str, Value)>,
) -> Value {
    let mut m = JsonMap::new();
    m.insert("assembly_id".to_string(), Value::String(aid));
    m.insert("role".to_string(), Value::String(role.to_string()));
    m.insert("stocked".to_string(), Value::Bool(false));
    m.insert("source".to_string(), Value::String(SOURCE.to_string()));
    m.insert("price_inr".to_string(), Value::from(price));
    m.insert(
        "catalogue_ids".to_string(),
        Value::Array(ids.into_iter().map(Value::String).collect()),
    );
    m.insert(
        "materials".to_string(),
        Value::Array(_materials(groups).into_iter().map(Value::String).collect()),
    );
    m.insert(
        "orientation".to_string(),
        Value::String("right_hand".to_string()),
    );
    m.insert(
        "dimension_basis".to_string(),
        Value::String(
            "tool_catalogue (step-classifier#158); typical sizes, confirm with the supplier"
                .to_string(),
        ),
    );
    for (k, v) in fields {
        m.insert(k.to_string(), v);
    }
    Value::Object(m)
}

// py: tool_catalogue/planner.py::_inserts @ 2dc61ae3641e
pub fn _inserts(family: &str, seat: &str, match_pairs: &[(&str, Value)]) -> Vec<Value> {
    _rows(family)
        .into_iter()
        .filter(|r| {
            let Some(p) = r.get("params") else {
                return false;
            };
            if p.get("insert_seat").and_then(Value::as_str) != Some(seat) {
                return false;
            }
            match_pairs.iter().all(|(k, v)| {
                p.get(*k)
                    .map(|pv| py_val_eq(pv, v))
                    .unwrap_or_else(|| v.is_null())
            })
        })
        .collect()
}

// py: tool_catalogue/planner.py::threading_rows @ 61ec1a71c2ee
pub fn threading_rows() -> Vec<Value> {
    let mut rows = Vec::new();
    let thread_holders = _rows("threading_holder");
    let thread_inserts = _rows("threading_insert");

    let mut holders: IndexMap<(String, String), &Value> = IndexMap::new();
    for r in &thread_holders {
        let Some(p) = r.get("params") else {
            continue;
        };
        if v_str(p, "side") == "external"
            && p.get("shank_height_mm").and_then(Value::as_i64) == Some(25)
        {
            holders.insert(
                (
                    v_str(p, "insert_size").to_string(),
                    v_str(p, "hand").to_string(),
                ),
                r,
            );
        }
    }
    for insert in &thread_inserts {
        let Some(p) = insert.get("params") else {
            continue;
        };
        let key = (
            v_str(p, "insert_size").to_string(),
            v_str(p, "hand").to_string(),
        );
        if v_str(p, "side") != "external"
            || !holders.contains_key(&key)
            || !matches!(v_str(p, "profile"), "metric60" | "bsp55" | "tr30")
        {
            continue;
        }
        let holder = holders[&key];
        let hp = holder.get("params").unwrap();
        let full = p
            .get("full_profile")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let pitch = if full {
            let pm = p.get("pitch_mm").cloned().unwrap_or(Value::Null);
            Value::Array(vec![pm.clone(), pm])
        } else {
            Value::Array(vec![
                p.get("pitch_min_mm").cloned().unwrap_or(Value::Null),
                p.get("pitch_max_mm").cloned().unwrap_or(Value::Null),
            ])
        };
        let code = v_str(p, "insert_code").replace(' ', "");
        let aid = format!("thread_ext_cat_{}", code.to_lowercase().replace('.', "p"));
        let price = v_i64(holder, "price_inr") + v_i64(insert, "price_inr");
        let orient = if v_str(p, "hand") == "L" {
            "left_hand"
        } else {
            "right_hand"
        };
        rows.push(_base(
            aid,
            "thread_external",
            price,
            vec![
                v_str(holder, "id").to_string(),
                v_str(insert, "id").to_string(),
            ],
            &v_groups(insert),
            vec![
                ("holder_sku", Value::from(v_str(hp, "holder_code"))),
                ("insert_code", Value::from(code)),
                ("station_hint", Value::from("external_25x25")),
                ("shank_mm", Value::from(25_i64)),
                (
                    "profile_angle_deg",
                    p.get("profile_angle_deg").cloned().unwrap_or(Value::Null),
                ),
                ("pitch_range_mm", pitch),
                (
                    "tip_width_mm",
                    p.get("tip_width_mm").cloned().unwrap_or(Value::Null),
                ),
                ("orientation", Value::from(orient)),
            ],
        ));
    }

    let bars: Vec<&Value> = thread_holders
        .iter()
        .filter(|r| {
            r.get("params").map_or(false, |p| {
                v_str(p, "side") == "internal"
                    && bar_socket(v_i64(p, "shank_diameter_mm")).is_some()
            })
        })
        .collect();
    for bar in bars {
        let b = bar.get("params").unwrap();
        let b_isize = v_str(b, "insert_size");
        let b_hand = v_str(b, "hand");
        let b_sd = v_i64(b, "shank_diameter_mm");
        for insert in &thread_inserts {
            let Some(p) = insert.get("params") else {
                continue;
            };
            if v_str(p, "side") != "internal"
                || v_str(p, "insert_size") != b_isize
                || v_str(p, "profile") != "metric60"
                || v_str(p, "hand") != b_hand
            {
                continue;
            }
            let full = p
                .get("full_profile")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let pitch = if full {
                let pm = p.get("pitch_mm").cloned().unwrap_or(Value::Null);
                Value::Array(vec![pm.clone(), pm])
            } else {
                Value::Array(vec![
                    p.get("pitch_min_mm").cloned().unwrap_or(Value::Null),
                    p.get("pitch_max_mm").cloned().unwrap_or(Value::Null),
                ])
            };
            let code = v_str(p, "insert_code").replace(' ', "");
            let kind = if v_str(bar, "tool_material") == "carbide" {
                "carbide"
            } else {
                "steel"
            };
            let aid = format!(
                "thread_int_cat_{kind}_d{b_sd}_{}",
                code.to_lowercase().replace('.', "p")
            );
            let price = v_i64(bar, "price_inr") + v_i64(insert, "price_inr");
            let orient = if v_str(p, "hand") == "L" {
                "left_hand"
            } else {
                "right_hand"
            };
            let oh = b.get("max_overhang_mm").cloned().unwrap_or(Value::Null);
            let pang = p.get("profile_angle_deg").cloned().unwrap_or(Value::Null);
            rows.push(_base(
                aid,
                "thread_internal",
                price,
                vec![
                    v_str(bar, "id").to_string(),
                    v_str(insert, "id").to_string(),
                ],
                &v_groups(insert),
                vec![
                    ("holder_sku", Value::from(v_str(b, "holder_code"))),
                    ("insert_code", Value::from(code)),
                    ("station_hint", Value::from("boring_block")),
                    ("socket", Value::from(bar_socket(b_sd).unwrap())),
                    ("bar_od_mm", Value::from(b_sd)),
                    ("shank_mm", Value::from(b_sd)),
                    (
                        "min_bore_mm",
                        b.get("min_bore_mm").cloned().unwrap_or(Value::Null),
                    ),
                    ("reach_mm", oh.clone()),
                    ("max_depth_mm", oh),
                    ("profile_angle_deg", pang.clone()),
                    ("thread_angle_deg", pang),
                    ("pitch_range_mm", pitch),
                    ("shank_material", Value::from(kind)),
                    ("orientation", Value::from(orient)),
                ],
            ));
        }
    }
    rows
}

// py: tool_catalogue/planner.py::boring_rows @ 3d6db562da1a
pub fn boring_rows() -> Vec<Value> {
    let mut rows = Vec::new();
    let all_groups: Vec<String> = ["P", "M", "K", "N"]
        .iter()
        .map(|s| (*s).to_string())
        .collect();
    for bar in _rows("boring_bar") {
        let Some(b) = bar.get("params") else {
            continue;
        };
        let b_sd = v_i64(b, "shank_diameter_mm");
        if v_str(b, "hand") != "R" || bar_socket(b_sd).is_none() {
            continue;
        }
        let seat = v_str(b, "insert_seat");
        let inserts: Vec<Value> = _inserts("turning_insert", seat, &[])
            .into_iter()
            .filter(|i| {
                let cr = i
                    .get("params")
                    .and_then(|p| p.get("corner_radius_mm"))
                    .and_then(Value::as_f64);
                let mg = v_groups(i);
                cr == Some(0.4) && mg.len() == 1 && mg[0] == "P"
            })
            .collect();
        if inserts.is_empty() {
            continue;
        }
        let insert = &inserts[0];
        let st = v_str(b, "shank_type");
        let material = match st {
            "E" => "carbide",
            "damped" => "damped steel",
            _ => "steel",
        };
        let aid = format!(
            "bore_cat_{}_d{b_sd}_{}",
            st.to_lowercase(),
            seat.to_lowercase()
        );
        let price = v_i64(&bar, "price_inr") + v_i64(insert, "price_inr");
        let oh = b.get("max_overhang_mm").cloned().unwrap_or(Value::Null);
        let oh_ratio = v_f64(b, "max_overhang_mm") / (b_sd as f64);
        rows.push(_base(
            aid,
            "bore",
            price,
            vec![
                v_str(&bar, "id").to_string(),
                v_str(insert, "id").to_string(),
            ],
            &all_groups,
            vec![
                (
                    "insert_code",
                    Value::from(v_str(insert.get("params").unwrap(), "insert_code")),
                ),
                ("holder_sku", Value::from(v_str(b, "bar_code"))),
                ("bar_od_mm", Value::from(b_sd)),
                ("shank_mm", Value::from(b_sd)),
                (
                    "min_bore_mm",
                    b.get("min_bore_mm").cloned().unwrap_or(Value::Null),
                ),
                (
                    "f_mm",
                    b.get("tip_offset_mm").cloned().unwrap_or(Value::Null),
                ),
                ("reach_mm", oh.clone()),
                ("max_depth_mm", oh),
                ("socket", Value::from(bar_socket(b_sd).unwrap())),
                ("reduction_sleeve", Value::Null),
                ("nose_radius_mm", Value::from(0.4_f64)),
                ("substrate", Value::from("carbide")),
                ("shank_material", Value::from(material)),
                ("max_overhang_ratio", Value::from(oh_ratio)),
            ],
        ));
    }
    rows
}

// py: tool_catalogue/planner.py::grooving_rows @ 63a594c68b34
pub fn grooving_rows() -> Vec<Value> {
    let mut rows = Vec::new();
    for holder in _rows("grooving_holder") {
        let Some(h) = holder.get("params") else {
            continue;
        };
        let hand = h.get("hand").and_then(Value::as_str).unwrap_or("R");
        let curve = h.get("curve_hand").and_then(Value::as_str).unwrap_or("B");
        if hand != "R" || curve != "B" {
            continue;
        }
        let seat = v_str(h, "insert_seat");
        let inserts = _inserts(
            "grooving_insert",
            seat,
            &[("profile", Value::from("square"))],
        );
        let Some(insert) = inserts.last() else {
            continue;
        };
        let ip = insert.get("params").unwrap();
        let w_val = ip.get("width_mm").cloned().unwrap_or(Value::Null);
        let w_f = w_val.as_f64().unwrap_or(0.0);
        let radius_val = ip.get("corner_radius_mm").cloned().unwrap_or(Value::Null);
        let price = v_i64(&holder, "price_inr") + v_i64(insert, "price_inr");
        let ids = vec![
            v_str(&holder, "id").to_string(),
            v_str(insert, "id").to_string(),
        ];
        let code = v_str(ip, "insert_code").to_string();
        let tag = format!("w{}", fmt_g_val(&w_val)).replace('.', "p");
        let op = v_str(h, "operation");
        let groups = v_groups(insert);

        if op == "groove_internal" {
            let sd = v_i64(h, "shank_diameter_mm");
            if let Some(sock) = bar_socket(sd) {
                let hc = v_str(h, "holder_code");
                let maker = if hc.starts_with("MGIV") {
                    String::new()
                } else {
                    format!("_{}", hc.replace(' ', "").replace('-', "").to_lowercase())
                };
                let aid = format!("groove_id_cat_{tag}_d{sd}{maker}");
                rows.push(_base(
                    aid,
                    "groove_internal",
                    price,
                    ids,
                    &groups,
                    vec![
                        ("groove_width_mm", w_val),
                        ("bar_od_mm", Value::from(sd)),
                        ("shank_mm", Value::from(sd)),
                        (
                            "min_bore_mm",
                            h.get("min_bore_mm").cloned().unwrap_or(Value::Null),
                        ),
                        (
                            "max_groove_depth_mm",
                            h.get("max_depth_mm").cloned().unwrap_or(Value::Null),
                        ),
                        (
                            "reach_mm",
                            h.get("max_overhang_mm").cloned().unwrap_or(Value::Null),
                        ),
                        ("socket", Value::from(sock)),
                        ("nose_radius_mm", radius_val),
                        ("insert_code", Value::from(code)),
                        ("holder_sku", Value::from(hc)),
                    ],
                ));
            }
        } else if op == "part_off" {
            let sh = v_i64(h, "shank_height_mm");
            let blade = match h.get("blade_thickness_mm") {
                Some(v) if !v.is_null() && v.as_f64().unwrap_or(0.0) != 0.0 => v.clone(),
                _ => Value::from(py_round(0.8 * w_f, 2)),
            };
            let aid = format!("partoff_cat_{tag}_h{sh}");
            rows.push(_base(
                aid,
                "partoff",
                price,
                ids,
                &groups,
                vec![
                    ("insert_code", Value::from(code)),
                    ("holder_sku", Value::from(v_str(h, "holder_code"))),
                    ("substrate", Value::from("carbide")),
                    ("shank_mm", Value::from(25_i64)),
                    ("groove_width_mm", w_val),
                    ("blade_thickness_mm", blade),
                    ("nose_radius_mm", radius_val),
                    (
                        "maximum_cut_diameter_mm",
                        h.get("max_part_off_diameter_mm")
                            .cloned()
                            .unwrap_or(Value::Null),
                    ),
                    (
                        "reach_mm",
                        h.get("max_depth_mm").cloned().unwrap_or(Value::Null),
                    ),
                    ("station_hint", Value::from("external_25x25")),
                ],
            ));
        } else if op == "groove_face" {
            let tip_to_shank = h.get("tip_to_shank_mm").filter(|v| !v.is_null());
            let max_d_val = h.get("max_depth_mm").cloned().unwrap_or(Value::Null);
            let fmin_val = h.get("first_cut_min_mm").cloned().unwrap_or(Value::Null);
            let fmax_val = h.get("first_cut_max_mm").cloned().unwrap_or(Value::Null);
            let maker = if tip_to_shank.is_some() {
                format!("_lg123_ar{}", fmt_g_val(&max_d_val))
            } else {
                String::new()
            };
            let aid = format!(
                "groove_face_cat_{tag}_d{}_{}{maker}",
                fmt_g_val(&fmin_val),
                fmt_g_val(&fmax_val)
            );
            let mut fields = vec![
                ("groove_width_mm", w_val),
                ("max_groove_depth_mm", max_d_val),
                ("first_cut_diameter_min_mm", fmin_val),
                ("first_cut_diameter_max_mm", fmax_val),
                ("shank_mm", Value::from(25_i64)),
                ("insert_code", Value::from(code)),
                ("nose_radius_mm", radius_val),
                ("holder_sku", Value::from(v_str(h, "holder_code"))),
            ];
            if let Some(tts) = tip_to_shank {
                fields.push(("tip_to_shank_mm", tts.clone()));
                fields.push((
                    "shank_width_mm",
                    h.get("shank_width_mm").cloned().unwrap_or(Value::Null),
                ));
            }
            rows.push(_base(aid, "groove_face", price, ids, &groups, fields));
        }
    }
    rows
}

// py: tool_catalogue/planner.py::tap_rows @ 726d32f91a1f
pub fn tap_rows(existing: &[Value]) -> Vec<Value> {
    let mut rows = Vec::new();
    let mut templates: IndexMap<(Option<u64>, Option<String>), &Value> = IndexMap::new();
    for r in existing {
        if r.get("role").and_then(Value::as_str) == Some("tap") {
            let td = r
                .get("thread_diameter_mm")
                .and_then(Value::as_f64)
                .map(|x| (if x == 0.0 { 0.0 } else { x }).to_bits());
            let ht = r.get("hole_type").and_then(Value::as_str).map(String::from);
            templates.insert((td, ht), r);
        }
    }
    for tap in _rows("tap") {
        let Some(p) = tap.get("params") else {
            continue;
        };
        let tap_type = v_str(p, "tap_type");
        let thread = v_str(p, "thread");
        if tap_type == "forming" || !thread.contains('x') {
            continue;
        }
        let td = p
            .get("thread_diameter_mm")
            .and_then(Value::as_f64)
            .map(|x| (if x == 0.0 { 0.0 } else { x }).to_bits());
        let ht = p.get("hole_type").and_then(Value::as_str).map(String::from);
        let Some(template) = templates.get(&(td, ht)) else {
            continue;
        };
        let hole_type = v_str(p, "hole_type");
        let aid = format!(
            "tap_cat_{}_{hole_type}",
            thread.to_lowercase().replace('.', "p")
        );
        let mut row_map = JsonMap::new();
        if let Some(tmap) = template.as_object() {
            for (k, v) in tmap {
                if !matches!(
                    k.as_str(),
                    "assembly_id"
                        | "designation"
                        | "catalogue_code"
                        | "tapping_vc_m_min"
                        | "cutting_data_source"
                ) {
                    row_map.insert(k.clone(), v.clone());
                }
            }
        }
        row_map.insert("assembly_id".to_string(), Value::String(aid));
        row_map.insert(
            "pitch_mm".to_string(),
            p.get("pitch_mm").cloned().unwrap_or(Value::Null),
        );
        row_map.insert(
            "tap_drill_mm".to_string(),
            p.get("tap_drill_mm").cloned().unwrap_or(Value::Null),
        );
        row_map.insert(
            "designation".to_string(),
            Value::String(format!("{thread} 6H {tap_type}")),
        );
        row_map.insert(
            "price_inr".to_string(),
            tap.get("price_inr").cloned().unwrap_or(Value::Null),
        );
        row_map.insert(
            "catalogue_ids".to_string(),
            Value::Array(vec![Value::String(v_str(&tap, "id").to_string())]),
        );
        row_map.insert(
            "thread_length_mm".to_string(),
            p.get("thread_length_mm").cloned().unwrap_or(Value::Null),
        );
        row_map.insert(
            "tapping_vc_m_min".to_string(),
            template
                .get("tapping_vc_m_min")
                .cloned()
                .unwrap_or(Value::Null),
        );
        row_map.insert(
            "dimension_basis".to_string(),
            Value::String(
                "tool_catalogue (step-classifier#158); coarse-pitch row geometry, fine pitch"
                    .to_string(),
            ),
        );
        rows.push(Value::Object(row_map));
    }
    rows
}

fn morse_sleeves_map() -> IndexMap<String, Value> {
    let mut sleeves: IndexMap<String, Value> = IndexMap::new();
    for r in _rows("morse_sleeve") {
        if let Some(p) = r.get("params") {
            let key = format!("{}-{}", v_str(p, "outer"), v_str(p, "inner"));
            sleeves.insert(key, r);
        }
    }
    sleeves
}

// py: tool_catalogue/planner.py::extra_long_drill_rows @ 84d316c2cf65
pub fn extra_long_drill_rows() -> Vec<Value> {
    let sleeves = morse_sleeves_map();
    let mut rows = Vec::new();
    for drill in _rows("twist_drill") {
        let Some(p) = drill.get("params") else {
            continue;
        };
        if v_str(&drill, "standard") != "IS 7822 / DIN 1870" {
            continue;
        }
        let taper = v_str(p, "shank");
        let sleeve = if taper == MORSE_SOCKET_TAPER {
            None
        } else {
            sleeves.get(&format!("{MORSE_SOCKET_TAPER}-{taper}"))
        };
        if taper != MORSE_SOCKET_TAPER && sleeve.is_none() {
            continue;
        }
        let series = v_str(&drill, "id")
            .split_once("-s")
            .and_then(|(_, rest)| rest.chars().next())
            .unwrap_or('1');
        let d_val = p.get("diameter_mm").cloned().unwrap_or(Value::Null);
        let aid = format!("drill_is7822_s{series}_hss_{}", fmt_g_val(&d_val)).replace('.', "p");
        let price = v_i64(&drill, "price_inr") + sleeve.map_or(0, |s| v_i64(s, "price_inr"));
        let mut ids = vec![v_str(&drill, "id").to_string()];
        if let Some(s) = sleeve {
            ids.push(v_str(s, "id").to_string());
        }
        let oal = v_i64(p, "overall_length_mm");
        let flute = v_i64(p, "flute_length_mm");
        rows.push(_base(
            aid,
            "drill",
            price,
            ids,
            &v_groups(&drill),
            vec![
                ("standard", Value::from("IS7822")),
                ("substrate", Value::from("HSS")),
                ("drill_dia_mm", d_val.clone()),
                ("bar_od_mm", d_val),
                (
                    "point_angle_deg",
                    p.get("point_angle_deg").cloned().unwrap_or(Value::Null),
                ),
                ("flute_length_mm", Value::from(flute)),
                ("overall_length_mm", Value::from(oal)),
                ("gripped_length_mm", Value::from(oal - flute)),
                ("morse_taper", Value::from(taper)),
                ("socket", Value::from(MORSE_SOCKET)),
                (
                    "morse_sleeve",
                    sleeve
                        .map(|_| Value::from(format!("{MORSE_SOCKET_TAPER}-{taper}")))
                        .unwrap_or(Value::Null),
                ),
                ("orientation", Value::from("axial")),
                (
                    "designation",
                    drill.get("order_code").cloned().unwrap_or(Value::Null),
                ),
                (
                    "dimension_basis",
                    Value::from(format!("standard: {}", v_str(&drill, "dimension_source"))),
                ),
            ],
        ));
    }
    rows
}

// py: tool_catalogue/planner.py::flat_finish_rows @ d54f7d28cee4
pub fn flat_finish_rows() -> Vec<Value> {
    let mut rows = Vec::new();
    for drill in _rows("flat_bottom_drill") {
        let Some(p) = drill.get("params") else {
            continue;
        };
        let shank_val = p.get("shank_diameter_mm").cloned().unwrap_or(Value::Null);
        let shank = shank_val.as_f64().unwrap_or(0.0);
        let Some(&socket) = BAR_SOCKET_SIZES.iter().find(|&&s| (s as f64) >= shank) else {
            continue;
        };
        let d_val = p.get("diameter_mm").cloned().unwrap_or(Value::Null);
        let aid = format!("flat_drill_osg_adfls2d_d{}", fmt_g_val(&d_val)).replace('.', "p");
        let loc = p.get("length_of_cut_mm").cloned().unwrap_or(Value::Null);
        let red_sleeve = if (socket as f64) == shank {
            Value::Null
        } else {
            Value::from(format!(
                "{socket} to {} mm straight reduction sleeve",
                fmt_g_val(&shank_val)
            ))
        };
        rows.push(_base(
            aid,
            "drill",
            v_i64(&drill, "price_inr"),
            vec![v_str(&drill, "id").to_string()],
            &v_groups(&drill),
            vec![
                ("tool_kind", Value::from("flat_bottom_drill")),
                ("substrate", Value::from("carbide")),
                ("standard", Value::from("OSG ADFLS-2D")),
                ("drill_dia_mm", d_val),
                ("bar_od_mm", shank_val.clone()),
                ("shank_mm", Value::from(socket)),
                ("actual_shank_mm", shank_val),
                ("socket", Value::from(bar_socket(socket).unwrap())),
                ("reduction_sleeve", red_sleeve),
                ("point_angle_deg", Value::from(180_i64)),
                ("centre_cutting", Value::Bool(true)),
                ("corner_radius_mm", Value::from(0.0_f64)),
                ("end_face_dish_mm", Value::from(0.0_f64)),
                ("flute_length_mm", loc.clone()),
                (
                    "overall_length_mm",
                    p.get("overall_length_mm").cloned().unwrap_or(Value::Null),
                ),
                (
                    "max_depth_mm",
                    p.get("max_depth_mm").cloned().unwrap_or(Value::Null),
                ),
                ("reach_mm", loc.clone()),
                ("finish_reach_mm", loc),
                ("orientation", Value::from("axial")),
                (
                    "designation",
                    drill.get("order_code").cloned().unwrap_or(Value::Null),
                ),
                (
                    "dimension_basis",
                    Value::from(format!(
                        "maker catalogue: {}",
                        v_str(&drill, "dimension_source")
                    )),
                ),
            ],
        ));
    }
    rows
}

// py: tool_catalogue/planner.py::taper_reamer_rows @ 1a26fd152d75
pub fn taper_reamer_rows() -> Vec<Value> {
    let sleeves = morse_sleeves_map();
    let mut rows = Vec::new();
    for reamer in _rows("morse_taper_reamer") {
        let Some(p) = reamer.get("params") else {
            continue;
        };
        let shank = v_str(p, "shank");
        let sleeve = if shank == MORSE_SOCKET_TAPER {
            None
        } else {
            sleeves.get(&format!("{MORSE_SOCKET_TAPER}-{shank}"))
        };
        if shank != MORSE_SOCKET_TAPER && sleeve.is_none() {
            continue;
        }
        let mt = v_str(p, "morse_taper");
        let aid = format!("taper_reamer_din1895_{}", mt.to_lowercase());
        let price = v_i64(&reamer, "price_inr") + sleeve.map_or(0, |s| v_i64(s, "price_inr"));
        let mut ids = vec![v_str(&reamer, "id").to_string()];
        if let Some(s) = sleeve {
            ids.push(v_str(s, "id").to_string());
        }
        let mt_num: i64 = mt.get(2..).and_then(|s| s.parse().ok()).unwrap_or(0);
        let ld = p.get("large_diameter_mm").cloned().unwrap_or(Value::Null);
        let loc = p.get("length_of_cut_mm").cloned().unwrap_or(Value::Null);
        rows.push(_base(
            aid,
            "ream",
            price,
            ids,
            &v_groups(&reamer),
            vec![
                ("tool_kind", Value::from("morse_taper_reamer")),
                ("substrate", Value::from("HSS")),
                ("standard", Value::from("DIN 1895")),
                ("morse_number", Value::from(mt_num)),
                (
                    "small_diameter_mm",
                    p.get("small_diameter_mm").cloned().unwrap_or(Value::Null),
                ),
                ("large_diameter_mm", ld.clone()),
                ("drill_dia_mm", ld.clone()),
                ("bar_od_mm", ld.clone()),
                ("actual_shank_mm", ld),
                ("flute_length_mm", loc.clone()),
                (
                    "overall_length_mm",
                    p.get("overall_length_mm").cloned().unwrap_or(Value::Null),
                ),
                ("max_depth_mm", loc.clone()),
                ("reach_mm", loc),
                ("morse_taper", Value::from(shank)),
                ("socket", Value::from(MORSE_SOCKET)),
                (
                    "morse_sleeve",
                    sleeve
                        .map(|_| Value::from(format!("{MORSE_SOCKET_TAPER}-{shank}")))
                        .unwrap_or(Value::Null),
                ),
                ("orientation", Value::from("axial")),
                (
                    "designation",
                    reamer.get("order_code").cloned().unwrap_or(Value::Null),
                ),
                (
                    "dimension_basis",
                    Value::from(format!(
                        "maker catalogue: {}",
                        v_str(&reamer, "dimension_source")
                    )),
                ),
            ],
        ));
    }
    rows
}

// py: tool_catalogue/planner.py::_socket @ 36ea4d11f1e4
pub fn _socket(shank_val: &Value) -> Option<JsonMap<String, Value>> {
    let shank = shank_val.as_f64()?;
    let &size = BAR_SOCKET_SIZES
        .iter()
        .find(|&&s| (s as f64) >= shank - 1e-9)?;
    if shank < MIN_SLEEVE_SHANK_MM {
        return None;
    }
    let mut m = JsonMap::new();
    m.insert("shank_mm".to_string(), Value::from(size));
    m.insert(
        "socket".to_string(),
        Value::String(bar_socket(size)?.to_string()),
    );
    m.insert("actual_shank_mm".to_string(), shank_val.clone());
    m.insert("bar_od_mm".to_string(), shank_val.clone());
    m.insert(
        "reduction_sleeve".to_string(),
        if ((size as f64) - shank).abs() < 1e-9 {
            Value::Null
        } else {
            Value::String(format!(
                "{size} to {} mm straight reduction sleeve",
                fmt_g_val(shank_val)
            ))
        },
    );
    Some(m)
}

// py: tool_catalogue/planner.py::_chuck_chain @ 73fb880cb13e
pub fn _chuck_chain(shank_val: &Value) -> Option<JsonMap<String, Value>> {
    let shank = shank_val.as_f64()?;
    let mut arbors: IndexMap<String, Value> = IndexMap::new();
    for r in _rows("drill_arbor") {
        if let Some(p) = r.get("params") {
            if v_str(p, "taper_from") == MORSE_SOCKET_TAPER {
                arbors.insert(v_str(p, "taper_to").to_string(), r);
            }
        }
    }
    let chucks = _rows("drill_chuck");
    let mut pairs: Vec<(&Value, &Value)> = Vec::new();
    for c in &chucks {
        let Some(p) = c.get("params") else {
            continue;
        };
        let rmin = v_f64(p, "range_min_mm");
        let rmax = v_f64(p, "range_max_mm");
        let taper = v_str(p, "taper");
        let has_bd = p
            .get("body_diameter_mm")
            .and_then(Value::as_f64)
            .map_or(false, |v| v != 0.0);
        if rmin - 1e-9 <= shank && shank <= rmax + 1e-9 && has_bd {
            if let Some(arbor) = arbors.get(taper) {
                pairs.push((c, arbor));
            }
        }
    }
    if pairs.is_empty() {
        return None;
    }
    let (chuck, arbor) = py_min_by_key(pairs, |&(c, a)| {
        (
            v_i64(c, "price_inr") + v_i64(a, "price_inr"),
            v_str(c, "id").to_string(),
        )
    })?;
    let p = chuck.get("params")?;
    let mut m = JsonMap::new();
    m.insert(
        "socket".to_string(),
        Value::String(MORSE_SOCKET.to_string()),
    );
    m.insert("actual_shank_mm".to_string(), shank_val.clone());
    m.insert("bar_od_mm".to_string(), shank_val.clone());
    m.insert(
        "drill_chuck_range_mm".to_string(),
        Value::Array(vec![
            p.get("range_min_mm").cloned().unwrap_or(Value::Null),
            p.get("range_max_mm").cloned().unwrap_or(Value::Null),
        ]),
    );
    m.insert(
        "holder_sku".to_string(),
        Value::String(format!(
            "{} + {}",
            v_str(arbor, "order_code"),
            v_str(chuck, "order_code")
        )),
    );
    m.insert(
        "holding_chain".to_string(),
        Value::Array(vec![
            Value::String(v_str(arbor, "id").to_string()),
            Value::String(v_str(chuck, "id").to_string()),
        ]),
    );
    m.insert(
        "holding_chain_price_inr".to_string(),
        Value::from(v_i64(arbor, "price_inr") + v_i64(chuck, "price_inr")),
    );
    m.insert(
        "socket_body_diameter_mm".to_string(),
        p.get("body_diameter_mm").cloned().unwrap_or(Value::Null),
    );
    m.insert(
        "socket_body_length_mm".to_string(),
        p.get("body_length_mm").cloned().unwrap_or(Value::Null),
    );
    Some(m)
}

// py: tool_catalogue/planner.py::_have @ 772f871f9fd6
pub fn _have(existing: &[Value], roles: &[&str]) -> BTreeSet<(String, String, u64)> {
    let mut out = BTreeSet::new();
    for r in existing {
        let role = r.get("role").and_then(Value::as_str).unwrap_or("");
        if roles.contains(&role) {
            let std_s = r
                .get("standard")
                .map(|v| {
                    v.as_str()
                        .map(String::from)
                        .unwrap_or_else(|| "None".to_string())
                })
                .unwrap_or_else(|| "None".to_string());
            let sub_s = r
                .get("substrate")
                .map(|v| {
                    v.as_str()
                        .map(|s| s.to_lowercase())
                        .unwrap_or_else(|| "none".to_string())
                })
                .unwrap_or_else(|| "none".to_string());
            let d = r.get("drill_dia_mm").and_then(Value::as_f64).unwrap_or(0.0);
            out.insert((std_s, sub_s, fkey3(d)));
        }
    }
    out
}

fn value_as_py_str(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => "None".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(other) => other.to_string(),
    }
}

// py: tool_catalogue/planner.py::twist_drill_rows @ 0d0d6672ad1a
pub fn twist_drill_rows(existing: &[Value]) -> Vec<Value> {
    let have_with_angle: BTreeSet<(String, String, i64, u64)> = existing
        .iter()
        .filter(|r| {
            matches!(
                r.get("role").and_then(Value::as_str),
                Some("drill" | "pilot_drill")
            )
        })
        .map(|r| {
            let std_s = r
                .get("standard")
                .and_then(Value::as_str)
                .unwrap_or("None")
                .to_string();
            let sub_s = r
                .get("substrate")
                .and_then(Value::as_str)
                .map(|s| s.to_lowercase())
                .unwrap_or_else(|| "none".to_string());
            let ang = r
                .get("point_angle_deg")
                .and_then(Value::as_f64)
                .map(|v| v.round() as i64)
                .unwrap_or(0);
            let d = r.get("drill_dia_mm").and_then(Value::as_f64).unwrap_or(0.0);
            (std_s, sub_s, ang, fkey3(d))
        })
        .collect();
    let mut rows = Vec::new();
    for drill in _rows("twist_drill") {
        let Some(p) = drill.get("params") else {
            continue;
        };
        let Some(std_code) = straight_drill_std(v_str(&drill, "standard")) else {
            continue;
        };
        if p.get("shank").and_then(Value::as_str) != Some("straight") {
            continue;
        }
        let sd_val = p.get("shank_diameter_mm").cloned().unwrap_or(Value::Null);
        let mut socket = _socket(&sd_val);
        if socket.is_none() && sd_val.as_f64().unwrap_or(0.0) < MIN_SLEEVE_SHANK_MM {
            socket = _chuck_chain(&sd_val);
            if let Some(ref mut s) = socket {
                let oal = v_i64(p, "overall_length_mm");
                let flute = v_i64(p, "flute_length_mm");
                s.insert("gripped_length_mm".to_string(), Value::from(oal - flute));
            }
        }
        let substrate = v_str(&drill, "tool_material");
        let d_val = p.get("diameter_mm").cloned().unwrap_or(Value::Null);
        let d_key = fkey3(d_val.as_f64().unwrap_or(0.0));
        let point_ang = p
            .get("point_angle_deg")
            .and_then(Value::as_f64)
            .map(|v| v.round() as i64)
            .unwrap_or(0);
        let Some(sock_map) = socket else {
            continue;
        };
        if have_with_angle.contains(&(std_code.to_string(), substrate.to_lowercase(), point_ang, d_key)) {
            continue;
        }
        let ratio = if std_code == "DIN6537" {
            format!("_{}", v_str(p, "length_class").to_lowercase())
        } else if std_code == "DIN338" && substrate.eq_ignore_ascii_case("HSS-Co") && point_ang == 118 {
            "_118".to_string()
        } else {
            String::new()
        };
        let aid = format!(
            "drill_cat_{}_{}{ratio}_{}",
            std_code.to_lowercase(),
            substrate.to_lowercase(),
            fmt_g_val(&d_val)
        )
        .replace('.', "p");
        let chain_price = sock_map
            .get("holding_chain_price_inr")
            .and_then(Value::as_i64)
            .unwrap_or(0);
        let price = v_i64(&drill, "price_inr") + chain_price;
        let mut fields: Vec<(&str, Value)> = vec![
            ("standard", Value::from(std_code)),
            ("substrate", Value::from(substrate)),
            ("drill_dia_mm", d_val),
            (
                "point_angle_deg",
                p.get("point_angle_deg").cloned().unwrap_or(Value::Null),
            ),
            (
                "flute_length_mm",
                p.get("flute_length_mm").cloned().unwrap_or(Value::Null),
            ),
            (
                "overall_length_mm",
                p.get("overall_length_mm").cloned().unwrap_or(Value::Null),
            ),
            (
                "max_depth_mm",
                p.get("max_depth_mm").cloned().unwrap_or(Value::Null),
            ),
            ("orientation", Value::from("axial")),
            (
                "designation",
                drill.get("order_code").cloned().unwrap_or(Value::Null),
            ),
        ];
        if substrate == "carbide" {
            fields.push((
                "reach_mm",
                p.get("max_depth_mm").cloned().unwrap_or(Value::Null),
            ));
        }
        fields.push((
            "coolant_through_required",
            Value::Bool(
                p.get("coolant_through")
                    .and_then(Value::as_bool)
                    .unwrap_or(false),
            ),
        ));
        fields.push((
            "dimension_basis",
            Value::from(format!(
                "standard: {}",
                value_as_py_str(drill.get("dimension_source"))
            )),
        ));
        let mut base = _base(
            aid,
            "drill",
            price,
            vec![v_str(&drill, "id").to_string()],
            &v_groups(&drill),
            fields,
        );
        if let Some(obj) = base.as_object_mut() {
            for (k, v) in sock_map {
                obj.insert(k, v);
            }
        }
        rows.push(base);
    }
    rows
}

// py: tool_catalogue/planner.py::morse_drill_rows @ 210ce1baa7ae
pub fn morse_drill_rows() -> Vec<Value> {
    let sleeves = morse_sleeves_map();
    let mut rows = Vec::new();
    for drill in _rows("twist_drill") {
        let Some(p) = drill.get("params") else {
            continue;
        };
        if v_str(&drill, "standard") != "DIN 345" {
            continue;
        }
        let taper = v_str(p, "shank");
        let sleeve = if taper == MORSE_SOCKET_TAPER {
            None
        } else {
            sleeves.get(&format!("{MORSE_SOCKET_TAPER}-{taper}"))
        };
        if taper != MORSE_SOCKET_TAPER && sleeve.is_none() {
            continue;
        }
        let d_val = p.get("diameter_mm").cloned().unwrap_or(Value::Null);
        let aid = format!("drill_cat_din345_hss_{}", fmt_g_val(&d_val)).replace('.', "p");
        let price = v_i64(&drill, "price_inr") + sleeve.map_or(0, |s| v_i64(s, "price_inr"));
        let mut ids = vec![v_str(&drill, "id").to_string()];
        if let Some(s) = sleeve {
            ids.push(v_str(s, "id").to_string());
        }
        let oal = v_i64(p, "overall_length_mm");
        let flute = v_i64(p, "flute_length_mm");
        rows.push(_base(
            aid,
            "drill",
            price,
            ids,
            &v_groups(&drill),
            vec![
                ("standard", Value::from("DIN345")),
                ("substrate", Value::from("HSS")),
                ("drill_dia_mm", d_val.clone()),
                ("bar_od_mm", d_val),
                (
                    "point_angle_deg",
                    p.get("point_angle_deg").cloned().unwrap_or(Value::Null),
                ),
                ("flute_length_mm", Value::from(flute)),
                ("overall_length_mm", Value::from(oal)),
                ("gripped_length_mm", Value::from(oal - flute)),
                ("morse_taper", Value::from(taper)),
                ("socket", Value::from(MORSE_SOCKET)),
                (
                    "morse_sleeve",
                    sleeve
                        .map(|_| Value::from(format!("{MORSE_SOCKET_TAPER}-{taper}")))
                        .unwrap_or(Value::Null),
                ),
                ("orientation", Value::from("axial")),
                (
                    "designation",
                    drill.get("order_code").cloned().unwrap_or(Value::Null),
                ),
                (
                    "dimension_basis",
                    Value::from(format!(
                        "standard: {}",
                        value_as_py_str(drill.get("dimension_source"))
                    )),
                ),
            ],
        ));
    }
    rows
}

// py: tool_catalogue/planner.py::u_drill_rows @ c40bdd485c73
pub fn u_drill_rows() -> Vec<Value> {
    let mut inserts: IndexMap<String, Vec<Value>> = IndexMap::new();
    for insert in _rows("u_drill_insert") {
        if let Some(p) = insert.get("params") {
            inserts
                .entry(v_str(p, "insert_seat").to_string())
                .or_default()
                .push(insert);
        }
    }
    let mut rows = Vec::new();
    for drill in _rows("u_drill") {
        let Some(p) = drill.get("params") else {
            continue;
        };
        let sd_val = p.get("shank_diameter_mm").cloned().unwrap_or(Value::Null);
        let Some(sock_map) = _socket(&sd_val) else {
            continue;
        };
        let seat_key = v_str(p, "insert_seat");
        let seat = py_sorted_by_key(
            inserts.get(seat_key).cloned().unwrap_or_default(),
            |r| v_i64(r, "price_inr"),
            false,
        );
        let Some(insert) = seat.first() else {
            continue;
        };
        let d_val = p.get("diameter_mm").cloned().unwrap_or(Value::Null);
        let dr = v_i64(p, "depth_ratio");
        let aid = format!("udrill_cat_d{}_{dr}xd", fmt_g_val(&d_val)).replace('.', "p");
        let md = p.get("max_depth_mm").cloned().unwrap_or(Value::Null);
        let mut base = _base(
            aid,
            "drill",
            v_i64(&drill, "price_inr") + v_i64(insert, "price_inr"),
            vec![
                v_str(&drill, "id").to_string(),
                v_str(insert, "id").to_string(),
            ],
            &v_groups(insert),
            vec![
                ("tool_kind", Value::from("u_drill")),
                ("substrate", Value::from("carbide insert")),
                ("drill_dia_mm", d_val),
                ("point_angle_deg", Value::from(180_i64)),
                ("flute_length_mm", md.clone()),
                (
                    "overall_length_mm",
                    p.get("overall_length_mm").cloned().unwrap_or(Value::Null),
                ),
                ("max_depth_mm", md.clone()),
                ("reach_mm", md),
                ("through_only", Value::Bool(true)),
                ("coolant_through_required", Value::Bool(true)),
                (
                    "insert_code",
                    Value::from(v_str(insert.get("params").unwrap(), "insert_code")),
                ),
                ("orientation", Value::from("axial")),
                (
                    "designation",
                    drill.get("order_code").cloned().unwrap_or(Value::Null),
                ),
            ],
        );
        if let Some(obj) = base.as_object_mut() {
            for (k, v) in sock_map {
                obj.insert(k, v);
            }
        }
        rows.push(base);
    }
    rows
}

// py: tool_catalogue/planner.py::spot_drill_rows @ 22ca3270ad87
pub fn spot_drill_rows(existing: &[Value]) -> Vec<Value> {
    let mut have: BTreeSet<(u64, Option<i64>)> = BTreeSet::new();
    for r in existing {
        if r.get("role").and_then(Value::as_str) == Some("center_drill")
            && r.get("tool_kind").and_then(Value::as_str) != Some("centre_drill")
        {
            let d = r.get("drill_dia_mm").and_then(Value::as_f64).unwrap_or(0.0);
            let pa = r.get("point_angle_deg").and_then(Value::as_i64);
            have.insert((fkey3(d), pa));
        }
    }
    let mut rows = Vec::new();
    for spot in _rows("spot_drill") {
        let Some(p) = spot.get("params") else {
            continue;
        };
        let sd_val = p.get("shank_diameter_mm").cloned().unwrap_or(Value::Null);
        let Some(sock_map) = _socket(&sd_val) else {
            continue;
        };
        let d_val = p.get("diameter_mm").cloned().unwrap_or(Value::Null);
        let pa = p.get("point_angle_deg").and_then(Value::as_i64);
        if have.contains(&(fkey3(d_val.as_f64().unwrap_or(0.0)), pa)) {
            continue;
        }
        let pa_int = pa.unwrap_or(0);
        let aid = format!("spot_drill_cat_{pa_int}_d{}", fmt_g_val(&d_val)).replace('.', "p");
        let loc = p.get("length_of_cut_mm").cloned().unwrap_or(Value::Null);
        let mut base = _base(
            aid,
            "center_drill",
            v_i64(&spot, "price_inr"),
            vec![v_str(&spot, "id").to_string()],
            &v_groups(&spot),
            vec![
                ("substrate", Value::from("carbide")),
                ("drill_dia_mm", d_val),
                ("point_angle_deg", Value::from(pa_int)),
                ("flute_length_mm", loc.clone()),
                ("max_depth_mm", loc),
                (
                    "overall_length_mm",
                    p.get("overall_length_mm").cloned().unwrap_or(Value::Null),
                ),
                ("orientation", Value::from("axial")),
                (
                    "designation",
                    spot.get("order_code").cloned().unwrap_or(Value::Null),
                ),
            ],
        );
        if let Some(obj) = base.as_object_mut() {
            for (k, v) in sock_map {
                obj.insert(k, v);
            }
        }
        rows.push(base);
    }
    rows
}

// py: tool_catalogue/planner.py::centre_drill_rows @ 6ba6df782f26
pub fn centre_drill_rows(existing: &[Value]) -> Vec<Value> {
    let form_of = |row: &Value| -> &'static str {
        let s = value_as_py_str(row.get("standard"));
        if s.contains("form B") {
            "B"
        } else {
            "A"
        }
    };
    let mut have: BTreeSet<(&'static str, u64)> = BTreeSet::new();
    for r in existing {
        if r.get("tool_kind").and_then(Value::as_str) == Some("centre_drill") {
            let d = r.get("drill_dia_mm").and_then(Value::as_f64).unwrap_or(0.0);
            have.insert((form_of(r), fkey3(d)));
        }
    }
    let mut rows = Vec::new();
    for centre in _rows("centre_drill") {
        let Some(p) = centre.get("params") else {
            continue;
        };
        let d_val = p.get("pilot_diameter_mm").cloned().unwrap_or(Value::Null);
        let d = d_val.as_f64().unwrap_or(0.0);
        let body = v_f64(p, "body_diameter_mm");
        let sd_val = p.get("shank_diameter_mm").cloned().unwrap_or(Value::Null);
        let form = v_str(p, "form");
        let Some(sock_map) = _socket(&sd_val) else {
            continue;
        };
        let form_key = if form == "B" { "B" } else { "A" };
        if !matches!(form, "A" | "B") || have.contains(&(form_key, fkey3(d))) {
            continue;
        }
        let pilot = py_round(1.24 * d, 2);
        let dg = fmt_g_val(&d_val);
        let (flute, extra_fields): (f64, Vec<(&str, Value)>) = if form == "B" {
            let seat = v_f64(p, "countersink_diameter_mm");
            let c_ang = v_f64(p, "chamfer_angle_deg");
            let fl = pilot
                + (seat - d) / 2.0 / 30.0_f64.to_radians().tan()
                + (body - seat) / 2.0 / (c_ang / 2.0).to_radians().tan();
            (
                fl,
                vec![
                    (
                        "countersink_diameter_mm",
                        p.get("countersink_diameter_mm")
                            .cloned()
                            .unwrap_or(Value::Null),
                    ),
                    (
                        "chamfer_angle_deg",
                        p.get("chamfer_angle_deg").cloned().unwrap_or(Value::Null),
                    ),
                    ("standard", Value::from("DIN 333 form B / DIN 332-1")),
                    ("designation", Value::from(format!("B{dg}"))),
                    (
                        "dimension_basis",
                        Value::from(
                            "standard-derived: DIN 333 form B shank; DIN 332-1 d2 = 2.12 x d1; pilot length 1.24 x d1 (confirm)",
                        ),
                    ),
                ],
            )
        } else {
            let fl = pilot + (body - d) / 2.0 / 30.0_f64.to_radians().tan();
            (
                fl,
                vec![
                    ("standard", Value::from("DIN 333 form A / ISO 866")),
                    ("designation", Value::from(format!("A{dg}"))),
                    (
                        "dimension_basis",
                        Value::from(
                            "standard-derived: ISO 866 form A; pilot length 1.24 x d1 (confirm)",
                        ),
                    ),
                ],
            )
        };
        let aid = format!("centre_drill_cat_din333_{}{dg}", form.to_lowercase()).replace('.', "p");
        let mut fields = vec![
            ("tool_kind", Value::from("centre_drill")),
            ("substrate", Value::from("HSS")),
            ("drill_dia_mm", d_val),
            ("point_angle_deg", Value::from(118_i64)),
            ("countersink_angle_deg", Value::from(60_i64)),
            ("pilot_length_mm", Value::from(pilot)),
            ("flute_length_mm", Value::from(py_round(flute, 6))),
            ("max_depth_mm", Value::from(py_round(flute - 0.1, 6))),
            ("reach_mm", Value::from(py_round(flute, 6))),
            (
                "overall_length_mm",
                p.get("overall_length_mm").cloned().unwrap_or(Value::Null),
            ),
            ("orientation", Value::from("axial")),
        ];
        fields.extend(extra_fields);
        let mut base = _base(
            aid,
            "center_drill",
            v_i64(&centre, "price_inr"),
            vec![v_str(&centre, "id").to_string()],
            &v_groups(&centre),
            fields,
        );
        if let Some(obj) = base.as_object_mut() {
            for (k, v) in sock_map {
                obj.insert(k, v);
            }
        }
        rows.push(base);
    }
    rows
}

// py: tool_catalogue/planner.py::reamer_rows @ 6ff1d9c494af
pub fn reamer_rows(existing: &[Value]) -> Vec<Value> {
    let mut have: BTreeSet<u64> = BTreeSet::new();
    for r in existing {
        if r.get("role").and_then(Value::as_str) == Some("ream") {
            let d = r.get("drill_dia_mm").and_then(Value::as_f64).unwrap_or(0.0);
            have.insert(fkey3(d));
        }
    }
    let sleeves = morse_sleeves_map();
    let mut rows = Vec::new();
    for reamer in _rows("reamer") {
        let Some(p) = reamer.get("params") else {
            continue;
        };
        let d_val = p.get("diameter_mm").cloned().unwrap_or(Value::Null);
        let d = d_val.as_f64().unwrap_or(0.0);
        if p.get("tolerance").and_then(Value::as_str) != Some("H7") || have.contains(&fkey3(d)) {
            continue;
        }
        let mut mount: Option<JsonMap<String, Value>> = None;
        let mut extra: i64 = 0;
        let mut ids = vec![v_str(&reamer, "id").to_string()];
        if v_str(p, "shank") == "straight" {
            let sd_val = p
                .get("shank_diameter_mm")
                .filter(|v| !v.is_null())
                .unwrap_or(&d_val);
            mount = _socket(sd_val);
        } else {
            let taper = v_str(p, "shank");
            let sleeve = if taper == MORSE_SOCKET_TAPER {
                None
            } else {
                sleeves.get(&format!("{MORSE_SOCKET_TAPER}-{taper}"))
            };
            if taper == MORSE_SOCKET_TAPER || sleeve.is_some() {
                let mut m = JsonMap::new();
                m.insert("morse_taper".to_string(), Value::from(taper));
                m.insert("socket".to_string(), Value::from(MORSE_SOCKET));
                m.insert("bar_od_mm".to_string(), d_val.clone());
                m.insert("actual_shank_mm".to_string(), d_val.clone());
                m.insert(
                    "morse_sleeve".to_string(),
                    sleeve
                        .map(|_| Value::from(format!("{MORSE_SOCKET_TAPER}-{taper}")))
                        .unwrap_or(Value::Null),
                );
                mount = Some(m);
                if let Some(s) = sleeve {
                    extra = v_i64(s, "price_inr");
                    ids.push(v_str(s, "id").to_string());
                }
            }
        }
        let Some(mount_map) = mount else {
            continue;
        };
        let oal = v_i64(p, "overall_length_mm");
        let reach = oal - 40;
        let std_str = v_str(&reamer, "standard");
        let aid = format!(
            "reamer_cat_{}_h7_{}",
            std_str.replace(' ', "").to_lowercase(),
            fmt_g_val(&d_val)
        )
        .replace('.', "p");
        let price_val = reamer.get("price_inr").and_then(Value::as_i64).unwrap_or(0) + extra;
        let mut base = _base(
            aid,
            "ream",
            price_val,
            ids,
            &v_groups(&reamer),
            vec![
                ("standard", Value::from(std_str)),
                ("substrate", Value::from(v_str(&reamer, "tool_material"))),
                ("tolerance_class", Value::from("H7")),
                ("drill_dia_mm", d_val.clone()),
                ("reamer_dia_mm", d_val),
                (
                    "flute_length_mm",
                    p.get("flute_length_mm").cloned().unwrap_or(Value::Null),
                ),
                ("overall_length_mm", Value::from(oal)),
                ("reach_mm", Value::from(reach)),
                ("max_depth_mm", Value::from(reach)),
                (
                    "reaming_allowance_mm",
                    Value::from(if d < 5.0 { 0.1_f64 } else { 0.2 }),
                ),
                ("lead_length_mm", Value::from(0.1_f64)),
                ("orientation", Value::from("axial")),
                (
                    "designation",
                    reamer.get("order_code").cloned().unwrap_or(Value::Null),
                ),
                (
                    "dimension_basis",
                    Value::from(format!(
                        "standard: {}",
                        value_as_py_str(reamer.get("dimension_source"))
                    )),
                ),
            ],
        );
        if let Some(obj) = base.as_object_mut() {
            for (k, v) in mount_map {
                obj.insert(k, v);
            }
        }
        rows.push(base);
    }
    rows
}

// py: tool_catalogue/planner.py::od_turning_rows @ 755610f1e692
pub fn od_turning_rows() -> Vec<Value> {
    let mut rows = Vec::new();
    for holder in _rows("external_turning_holder") {
        let Some(h) = holder.get("params") else {
            continue;
        };
        let seat = v_str(h, "insert_seat");
        for insert in _inserts("turning_insert", seat, &[]) {
            let Some(p) = insert.get("params") else {
                continue;
            };
            let cb = v_str(p, "chipbreaker");
            let (role, chip, doc, feed) = chipbreaker_spec(cb);
            let group = v_str(&insert, "id")
                .rsplit_once('-')
                .map(|(_, g)| g)
                .unwrap_or("");
            let hc = v_str(h, "holder_code");
            let ic = v_str(p, "insert_code");
            let aid = format!(
                "od_cat_{}_{}_{group}",
                hc.replace(' ', "").to_lowercase(),
                ic.to_lowercase()
            );
            let price = v_i64(&holder, "price_inr") + v_i64(&insert, "price_inr");
            let sh = v_i64(h, "shank_height_mm");
            let sw = v_i64(h, "shank_width_mm");
            let orient = if v_str(h, "hand") == "L" {
                "left_hand"
            } else {
                "right_hand"
            };
            let mut fields = vec![
                ("standard", Value::from("ISO 1832 / ISO 5608")),
                ("holder_sku", Value::from(hc)),
                ("insert_code", Value::from(ic)),
                ("substrate", Value::from("carbide")),
                (
                    "insert_grade",
                    insert.get("coating").cloned().unwrap_or(Value::Null),
                ),
                ("shank_mm", Value::from(sh)),
                (
                    "holder_length_mm",
                    h.get("functional_length_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                ),
                ("station_hint", Value::from(format!("external_{sh}x{sw}"))),
                (
                    "nose_radius_mm",
                    p.get("corner_radius_mm").cloned().unwrap_or(Value::Null),
                ),
                ("orientation", Value::from(orient)),
                ("chipbreaker", Value::from(chip)),
                ("maximum_doc", Value::from(doc)),
                ("maximum_feed", Value::from(feed)),
                (
                    "inscribed_circle_mm",
                    p.get("inscribed_circle_mm").cloned().unwrap_or(Value::Null),
                ),
                (
                    "insert_thickness_mm",
                    p.get("thickness_mm").cloned().unwrap_or(Value::Null),
                ),
            ];
            if cb == "polished" {
                fields.push(("edge_preparation", Value::from("sharp_ground_polished")));
                fields.push(("non_ferrous_scope", Value::from("all")));
            }
            rows.push(_base(
                aid,
                role,
                price,
                vec![
                    v_str(&holder, "id").to_string(),
                    v_str(&insert, "id").to_string(),
                ],
                &v_groups(&insert),
                fields,
            ));
        }
    }
    rows
}

// py: tool_catalogue/planner.py::knurl_rows @ 81d17fc930e2
pub fn knurl_rows(existing: &[Value]) -> Vec<Value> {
    let mut have: BTreeSet<u64> = BTreeSet::new();
    for r in existing {
        if r.get("role").and_then(Value::as_str) == Some("form_knurl") {
            let p = r.get("pitch_mm").and_then(Value::as_f64).unwrap_or(0.0);
            have.insert(fkey3(p));
        }
    }
    let knurls = _rows("knurling_tool");
    let mut rows = Vec::new();
    for knurl in &knurls {
        let Some(p) = knurl.get("params") else {
            continue;
        };
        let pitch_val = p.get("pitch_mm").cloned().unwrap_or(Value::Null);
        let pitch = pitch_val.as_f64().unwrap_or(0.0);
        if v_str(p, "pattern") != "RAA"
            || v_str(p, "method") != "form"
            || have.contains(&fkey3(pitch))
        {
            continue;
        }
        let pg = fmt_g_val(&pitch_val);
        let aid = format!("knurl_cat_raa_form_p{pg}").replace('.', "_");
        rows.push(_base(
            aid,
            "form_knurl",
            v_i64(knurl, "price_inr"),
            vec![v_str(knurl, "id").to_string()],
            &v_groups(knurl),
            vec![
                ("standard", Value::from("RAA (commercial pitch)")),
                (
                    "holder_sku",
                    knurl.get("order_code").cloned().unwrap_or(Value::Null),
                ),
                ("wheel_designation", Value::from(format!("RAA {pg} mm"))),
                ("pitch_mm", pitch_val),
                (
                    "wheel_diameter_mm",
                    Value::from(v_f64(p, "wheel_diameter_mm")),
                ),
                ("wheel_width_mm", Value::from(v_f64(p, "wheel_width_mm"))),
                ("shank_width_mm", Value::from(v_f64(p, "shank_width_mm"))),
                ("shank_height_mm", Value::from(v_f64(p, "shank_height_mm"))),
                (
                    "shank_mm",
                    p.get("shank_height_mm").cloned().unwrap_or(Value::Null),
                ),
                ("orientation", Value::from("radial")),
            ],
        ));
    }

    let wheels: Vec<&Value> = knurls
        .iter()
        .filter(|k| {
            k.get("params").map_or(false, |p| {
                v_str(p, "pattern") == "RAA" && v_str(p, "method") == "form"
            })
        })
        .collect();
    if let Some(best) = py_max_by_key(wheels, |k| {
        PyFloat(v_f64(k.get("params").unwrap(), "pitch_mm"))
    }) {
        let p = best.get("params").unwrap();
        let all_g: Vec<String> = ["P", "M", "K", "N"]
            .iter()
            .map(|s| (*s).to_string())
            .collect();
        let mut row = _base(
            "knurl_cat_raa_form_special".to_string(),
            "form_knurl",
            0,
            vec![],
            &all_g,
            vec![
                (
                    "standard",
                    Value::from("RAA (special pitch, made to order)"),
                ),
                ("holder_sku", Value::Null),
                (
                    "wheel_designation",
                    Value::from("RAA special pitch (made to order)"),
                ),
                ("pitch_mm", Value::Null),
                (
                    "pitch_range_mm",
                    Value::Array(vec![Value::from(0.3_f64), Value::from(3.0_f64)]),
                ),
                ("made_to_order", Value::Bool(true)),
                (
                    "wheel_diameter_mm",
                    Value::from(v_f64(p, "wheel_diameter_mm")),
                ),
                ("wheel_width_mm", Value::from(v_f64(p, "wheel_width_mm"))),
                ("shank_width_mm", Value::from(v_f64(p, "shank_width_mm"))),
                ("shank_height_mm", Value::from(v_f64(p, "shank_height_mm"))),
                (
                    "shank_mm",
                    p.get("shank_height_mm").cloned().unwrap_or(Value::Null),
                ),
                ("orientation", Value::from("radial")),
            ],
        );
        if let Some(obj) = row.as_object_mut() {
            obj.insert("price_inr".to_string(), Value::Null);
            obj.insert("price_basis".to_string(), Value::from("none"));
        }
        rows.push(row);
    }
    rows
}

// py: tool_catalogue/planner.py::form_tool_rows @ 2203c71f6b8a
pub fn form_tool_rows() -> Vec<Value> {
    let mut rows = Vec::new();
    for tool in _rows("form_tool") {
        let Some(p) = tool.get("params") else {
            continue;
        };
        let code = v_str(p, "tool_code").replace(' ', "");
        let aid = format!("thread_ext_form_{}", code.to_lowercase().replace('.', "p"));
        let pm = p.get("pitch_mm").cloned().unwrap_or(Value::Null);
        let orient = if v_str(p, "hand") == "L" {
            "left_hand"
        } else {
            "right_hand"
        };
        let mut row = _base(
            aid,
            "thread_external",
            0,
            vec![v_str(&tool, "id").to_string()],
            &v_groups(&tool),
            vec![
                ("insert_code", Value::from(code)),
                ("station_hint", Value::from("external_25x25")),
                ("shank_mm", Value::from(25_i64)),
                (
                    "profile_angle_deg",
                    p.get("profile_angle_deg").cloned().unwrap_or(Value::Null),
                ),
                ("pitch_range_mm", Value::Array(vec![pm.clone(), pm])),
                (
                    "tip_width_mm",
                    p.get("tip_width_mm").cloned().unwrap_or(Value::Null),
                ),
                ("substrate", Value::from("hss")),
                ("orientation", Value::from(orient)),
            ],
        );
        if let Some(obj) = row.as_object_mut() {
            obj.insert("price_inr".to_string(), Value::Null);
            obj.insert("price_basis".to_string(), Value::from("none"));
        }
        rows.push(row);
    }
    rows
}

// py: tool_catalogue/planner.py::planner_rows @ 918ec89f7661
pub fn planner_rows(existing: &[Value]) -> Vec<Value> {
    let mut out = Vec::new();
    out.extend(threading_rows());
    out.extend(boring_rows());
    out.extend(grooving_rows());
    out.extend(tap_rows(existing));
    out.extend(extra_long_drill_rows());
    out.extend(flat_finish_rows());
    out.extend(taper_reamer_rows());
    out.extend(twist_drill_rows(existing));
    out.extend(morse_drill_rows());
    out.extend(u_drill_rows());
    out.extend(spot_drill_rows(existing));
    out.extend(centre_drill_rows(existing));
    out.extend(reamer_rows(existing));
    out.extend(od_turning_rows());
    out.extend(knurl_rows(existing));
    out.extend(form_tool_rows());
    out
}
