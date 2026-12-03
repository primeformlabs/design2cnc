//! Holding elements to buy (step-classifier#174).
//!
//! A tool row names the turret socket that holds it (`socket`): an LML-40 boring bar sleeve of its shank bore, or the
//! OD40-MT4 Morse sleeve. The machine data lists the sockets that D2O has (`machine['sockets']`). When the socket of a
//! planned tool is not there, the tool catalogue's holding element of that socket is a tool to buy, as a tap holder is;
//! when the catalogue has none, the tool cannot be mounted.
//! Ported 1:1 from `lathe_cam/holding.py`.

use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_format, py_round0, JsonMap, PyFormatValue, Value};
use d2cnc_toolcat::catalogue;

// The TL460 boring station takes 40 mm bodies (turret max_boring_bar_od_mm, machine data).
pub const SLEEVE_OD_MM: i64 = 40;

fn mt_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^MT\d$").expect("valid MT regex"))
}

fn lml_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^LML-40-(\d+)$").expect("valid LML regex"))
}

fn val_as_str_or_empty(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => String::new(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Some(other) => other.to_string(),
    }
}

fn format_g(value: f64) -> String {
    py_format("g", PyFormatValue::Float(value)).unwrap_or_else(|_| format!("{value}"))
}

// py: lathe_cam/holding.py::_number @ ee017ee7bc3a
pub fn _number(value: Option<&Value>) -> Option<f64> {
    let number = match value? {
        Value::Number(n) => n.as_f64()?,
        Value::String(s) => s.trim().parse::<f64>().ok()?,
        Value::Bool(b) => {
            if *b {
                1.0
            } else {
                0.0
            }
        }
        _ => return None,
    };
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

// py: lathe_cam/holding.py::owned_sockets @ 10de825c473f
pub fn owned_sockets(items: Option<&Value>) -> JsonMap<String, Value> {
    // The machine socket map of D2O's owned socket items (`machine_sockets_v1`, d2o#1233).
    let mut sockets = JsonMap::new();
    let entries: Vec<(Option<&str>, &Value)> = match items {
        Some(Value::Object(map)) => map.iter().map(|(k, v)| (Some(k.as_str()), v)).collect(),
        Some(Value::Array(arr)) => arr.iter().map(|v| (None, v)).collect(),
        _ => Vec::new(),
    };
    let excluded = [
        "id",
        "bore_mm",
        "taper",
        "item_id",
        "catalogue_id",
        "outer_diameter_mm",
    ];
    for (key, item_val) in entries {
        let Some(item) = item_val.as_object() else {
            continue;
        };
        let raw_sid = match item.get("id") {
            Some(v) if !v.is_null() && v.as_str() != Some("") => val_as_str_or_empty(Some(v)),
            _ => key.unwrap_or("").to_string(),
        };
        let mut sid = raw_sid.trim().to_uppercase();
        let mut bore = _number(item.get("bore_mm"));
        let taper_str = val_as_str_or_empty(item.get("taper"))
            .trim()
            .to_uppercase()
            .replace(' ', "");
        let taper = if taper_str.is_empty() {
            None
        } else {
            Some(taper_str)
        };
        let outer = _number(item.get("outer_diameter_mm"));
        if sid.is_empty() && outer.is_none_or(|o| (o - (SLEEVE_OD_MM as f64)).abs() < 1e-9) {
            if let Some(ref t) = taper {
                if mt_regex().is_match(t) {
                    sid = format!("OD40-{t}");
                }
            }
            if sid.is_empty() {
                if let Some(b) = bore {
                    if let Ok(rb) = py_round0(b) {
                        if (b - (rb as f64)).abs() < 1e-9 {
                            sid = format!("LML-40-{rb:02}");
                        }
                    }
                }
            }
        }
        if sid.is_empty() {
            continue;
        }
        if let Some(cap) = lml_regex().captures(&sid) {
            if bore.is_none() {
                bore = cap[1].parse::<f64>().ok();
            }
        }
        let mut record = JsonMap::new();
        for (k, v) in item {
            if !excluded.contains(&k.as_str()) {
                record.insert(k.clone(), v.clone());
            }
        }
        record.insert("id".to_string(), Value::String(sid.clone()));
        if let Some(b) = bore {
            record.insert("bore_mm".to_string(), Value::from(b));
        }
        if let Some(t) = taper {
            record.insert("taper".to_string(), Value::String(t));
        }
        if let Some(iid) = item.get("item_id").filter(|v| !v.is_null()) {
            record.insert(
                "item_id".to_string(),
                Value::String(val_as_str_or_empty(Some(iid))),
            );
        }
        sockets.insert(sid, Value::Object(record));
    }
    sockets
}

// py: lathe_cam/holding.py::socket_element @ 9987635b47dc
pub fn socket_element(
    socket_id: Option<&str>,
    machine: Option<&JsonMap<String, Value>>,
) -> Option<(String, JsonMap<String, Value>, JsonMap<String, Value>)> {
    // (catalogue family, params to match, the socket record) of a socket id, or None.
    let station = machine
        .and_then(|m| m.get("turret"))
        .and_then(Value::as_object)
        .and_then(|t| t.get("max_boring_bar_od_mm"))
        .and_then(Value::as_f64)?;
    if station < (SLEEVE_OD_MM as f64) {
        return None;
    }
    let sid = socket_id.unwrap_or("");
    if let Some(cap) = lml_regex().captures(sid) {
        let bore: i64 = cap[1].parse().ok()?;
        let mut params = JsonMap::new();
        params.insert("outer_diameter_mm".to_string(), Value::from(SLEEVE_OD_MM));
        params.insert("bore_mm".to_string(), Value::from(bore));
        let mut socket = JsonMap::new();
        socket.insert("id".to_string(), Value::String(sid.to_string()));
        socket.insert("bore_mm".to_string(), Value::from(bore));
        return Some(("boring_bar_sleeve".to_string(), params, socket));
    }
    if sid == "OD40-MT4" {
        let mut params = JsonMap::new();
        params.insert("outer".to_string(), Value::String("OD40".to_string()));
        params.insert("inner".to_string(), Value::String("MT4".to_string()));
        let mut socket = JsonMap::new();
        socket.insert("id".to_string(), Value::String(sid.to_string()));
        socket.insert("taper".to_string(), Value::String("MT4".to_string()));
        return Some(("morse_sleeve".to_string(), params, socket));
    }
    None
}

fn json_eq_numeric(a: Option<&Value>, b: &Value) -> bool {
    let Some(a) = a else {
        return false;
    };
    if a == b {
        return true;
    }
    match (a.as_f64(), b.as_f64()) {
        (Some(fa), Some(fb)) if !a.is_boolean() && !b.is_boolean() => fa == fb,
        _ => false,
    }
}

// py: lathe_cam/holding.py::holding_purchase @ a2dc9bfa174c
pub fn holding_purchase(
    row: &JsonMap<String, Value>,
    machine: Option<&JsonMap<String, Value>>,
) -> Value {
    // The holding element to buy for `row`: None when the machine has its socket (or the row names none),
    // `False` when the socket is missing and the catalogue has no element for it, else a dict with the socket
    // record, the catalogue row and the purchase key.
    let socket_id = row
        .get("socket")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty());
    let Some(socket_id) = socket_id else {
        return Value::Null;
    };
    let has_socket = machine
        .and_then(|m| m.get("sockets"))
        .and_then(Value::as_object)
        .is_some_and(|s| s.contains_key(socket_id));
    if has_socket {
        return Value::Null;
    }
    let Some((family, params, socket)) = socket_element(Some(socket_id), machine) else {
        return Value::Bool(false);
    };
    let cat_rows = catalogue()
        .get("rows")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let found = cat_rows.iter().find(|r| {
        let Some(obj) = r.as_object() else {
            return false;
        };
        if obj.get("family").and_then(Value::as_str) != Some(family.as_str()) {
            return false;
        }
        let Some(r_params) = obj.get("params").and_then(Value::as_object) else {
            return false;
        };
        params
            .iter()
            .all(|(k, v)| json_eq_numeric(r_params.get(k), v))
    });
    let Some(item) = found else {
        return Value::Bool(false);
    };
    let item_id = item
        .as_object()
        .and_then(|m| m.get("id"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let key = format!("holding_{}", item_id.replace(':', "_").replace('-', "_"));
    let mut out = JsonMap::new();
    out.insert("socket".to_string(), Value::Object(socket));
    out.insert("catalogue".to_string(), item.clone());
    out.insert("key".to_string(), Value::String(key));
    Value::Object(out)
}

// py: lathe_cam/holding.py::chain_items @ 81547d7ffb12
pub fn chain_items(
    row: &JsonMap<String, Value>,
    owned_ranges: &[(f64, f64)],
    for_tool: &str,
) -> Vec<JsonMap<String, Value>> {
    // The tools_to_procure items of a row's catalogue drill chuck chain (`holding_chain`, step-classifier#189):
    // none when the row has no chain or D2O owns a chuck chain (`inventory_tools.chuck_chains`) that holds its shank.
    let chain = row.get("holding_chain").and_then(Value::as_array);
    let shank = row.get("actual_shank_mm").and_then(Value::as_f64);
    let (Some(chain), Some(shank)) = (chain.filter(|c| !c.is_empty()), shank) else {
        return Vec::new();
    };
    if owned_ranges
        .iter()
        .any(|&(lo, hi)| lo - 1e-7 <= shank && shank <= hi + 1e-7)
    {
        return Vec::new();
    }
    let cat_rows = catalogue()
        .get("rows")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let mut by_id = JsonMap::new();
    for r in cat_rows {
        if let Some(id) = r
            .as_object()
            .and_then(|m| m.get("id"))
            .and_then(Value::as_str)
        {
            by_id.insert(id.to_string(), r.clone());
        }
    }
    let mut items = Vec::new();
    let shank_fmt = format_g(shank);
    for cid_val in chain {
        let Some(cid) = cid_val.as_str() else {
            continue;
        };
        let Some(item) = by_id.get(cid).and_then(Value::as_object) else {
            continue;
        };
        let key = format!("holding_{}", cid.replace(':', "_").replace('-', "_"));
        let order_code = val_as_str_or_empty(item.get("order_code"));
        let mut spec = JsonMap::new();
        spec.insert("assembly_id".to_string(), Value::String(key.clone()));
        spec.insert("role".to_string(), Value::String("holding".to_string()));
        spec.insert(
            "family".to_string(),
            item.get("family").cloned().unwrap_or(Value::Null),
        );
        spec.insert("stocked".to_string(), Value::Bool(false));
        spec.insert(
            "source".to_string(),
            Value::String("standard catalogue".to_string()),
        );
        spec.insert(
            "designation".to_string(),
            item.get("order_code").cloned().unwrap_or(Value::Null),
        );
        spec.insert(
            "price_inr".to_string(),
            item.get("price_inr").cloned().unwrap_or(Value::Null),
        );
        spec.insert(
            "catalogue_ids".to_string(),
            Value::Array(vec![Value::String(cid.to_string())]),
        );
        spec.insert(
            "socket".to_string(),
            row.get("socket").cloned().unwrap_or(Value::Null),
        );

        let mut entry = JsonMap::new();
        entry.insert("tool".to_string(), Value::String(key));
        entry.insert("for_tool".to_string(), Value::String(for_tool.to_string()));
        entry.insert("source".to_string(), Value::String("catalogue".to_string()));
        entry.insert(
            "reason".to_string(),
            Value::String(format!(
                "D2O owns no drill chuck chain for the {shank_fmt} mm shank of {for_tool}: buy the {order_code}."
            )),
        );
        entry.insert("spec".to_string(), Value::Object(spec));
        items.push(entry);
    }
    items
}

// py: lathe_cam/holding.py::purchase_item @ 1b8e1a1e4b01
pub fn purchase_item(purchase: &JsonMap<String, Value>, for_tool: &str) -> JsonMap<String, Value> {
    // The tools_to_procure item of a holding element.
    let empty = JsonMap::new();
    let item = purchase
        .get("catalogue")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let socket = purchase
        .get("socket")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let socket_id = val_as_str_or_empty(socket.get("id"));
    let order_code = val_as_str_or_empty(item.get("order_code"));
    let key = purchase.get("key").cloned().unwrap_or(Value::Null);

    let mut spec = JsonMap::new();
    spec.insert("assembly_id".to_string(), key.clone());
    spec.insert("role".to_string(), Value::String("holding".to_string()));
    spec.insert(
        "family".to_string(),
        item.get("family").cloned().unwrap_or(Value::Null),
    );
    spec.insert("stocked".to_string(), Value::Bool(false));
    spec.insert(
        "source".to_string(),
        Value::String("standard catalogue".to_string()),
    );
    spec.insert(
        "designation".to_string(),
        item.get("order_code").cloned().unwrap_or(Value::Null),
    );
    spec.insert(
        "price_inr".to_string(),
        item.get("price_inr").cloned().unwrap_or(Value::Null),
    );
    spec.insert(
        "catalogue_ids".to_string(),
        Value::Array(vec![item.get("id").cloned().unwrap_or(Value::Null)]),
    );
    spec.insert(
        "socket".to_string(),
        socket.get("id").cloned().unwrap_or(Value::Null),
    );

    let mut out = JsonMap::new();
    out.insert("tool".to_string(), key);
    out.insert("for_tool".to_string(), Value::String(for_tool.to_string()));
    out.insert("source".to_string(), Value::String("catalogue".to_string()));
    out.insert(
        "reason".to_string(),
        Value::String(format!(
            "D2O's machine data has no {socket_id} socket for {for_tool}: buy the {order_code}."
        )),
    );
    out.insert("spec".to_string(), Value::Object(spec));
    out
}
