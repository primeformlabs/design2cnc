//! Dynamic tool assemblies from the owned holders and inserts (`dynamic_tool_assemblies_v1`, #135).

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_sorted_by_key, IndexMap, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::inventory_tools::solid_categories;

// D2O's own item categories (`d2o_tool_categories_v1`): grooving and threading holders and inserts and the
// knurling tool are holders and inserts like the turning ones; the ISO codes decide the match, not the category.
pub const HOLDER_CATEGORIES: &[&str] = &[
    "turning_holder",
    "boring_bar",
    "lathe_drill",
    "lathe_socket",
    "grooving_holder",
    "threading_holder",
    "knurling_tool",
];
pub const INSERT_CATEGORIES: &[&str] = &[
    "turning_insert",
    "u_drill_insert",
    "grooving_insert",
    "threading_insert",
];
// Roles whose register rows carry no replaceable insert (the "insert" is the drill or the tool itself).
pub const NO_INSERT_ROLES: &[&str] = &["center_drill", "centre_drill", "tap", "ream", "reamer"];
// Engine insert-code suffixes that name the ISO material class of the insert grade.
pub const CLASS_SUFFIXES: [(&str, &str); 3] = [("CI", "K"), ("SS", "M"), ("AL", "N")];
// Engine material names -> ISO 513 material class.
pub const MATERIAL_CLASSES: [(&str, &str); 11] = [
    ("steel", "P"),
    ("mild_steel", "P"),
    ("carbon_steel", "P"),
    ("alloy_steel", "P"),
    ("stainless", "M"),
    ("stainless_steel", "M"),
    ("cast_iron", "K"),
    ("aluminium", "N"),
    ("aluminum", "N"),
    ("brass", "N"),
    ("copper", "N"),
];
pub const ISO_CLASSES: &str = "PMKNSH";
// Exhaustive holder search limit: units ** tools assignments of one holder group.
pub const SEARCH_LIMIT: usize = 50_000;

fn material_class_for(name: &str) -> Option<&'static str> {
    MATERIAL_CLASSES
        .iter()
        .find(|&&(k, _)| k == name)
        .map(|&(_, v)| v)
}

fn non_alnum_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"[^0-9A-Z]").unwrap())
}

fn non_bool_int(v: Option<&Value>) -> Option<i64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
}

fn non_empty_str_opt(v: Option<&Value>) -> Option<String> {
    v.and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .map(ToString::to_string)
}

fn fallback_value(primary: Option<&Value>, secondary: Option<&Value>) -> Value {
    let is_truthy = |v: &Value| match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
    };
    if let Some(p) = primary {
        if is_truthy(p) {
            return p.clone();
        }
    }
    secondary.cloned().unwrap_or(Value::Null)
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub enum InsertIdent {
    NoInsert(String),
    ItemId(String),
    InsertKey(Option<(String, Option<String>)>),
}

// py: lathe_cam/tool_inventory.py::_norm @ 37b41807f53c
pub fn _norm(code: Option<&str>) -> String {
    match code {
        Some(s) => non_alnum_re()
            .replace_all(&s.to_uppercase(), "")
            .into_owned(),
        None => String::new(),
    }
}

// py: lathe_cam/tool_inventory.py::_positive_int @ 4765a2f079a9
pub fn _positive_int(value: Option<&Value>) -> bool {
    non_bool_int(value).is_some_and(|n| n > 0)
}

// py: lathe_cam/tool_inventory.py::parse_inventory @ 0bcb8177daaa
pub fn parse_inventory(
    tooling: Option<&JsonMap<String, Value>>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let Some(tooling) = tooling else {
        return Ok(None);
    };
    let Some(inv_val) = tooling.get("inventory") else {
        return Ok(None);
    };
    if inv_val.is_null() {
        return Ok(None);
    }
    let Some(inventory) = inv_val.as_object() else {
        return Err(ScError::custom(
            "InventoryError",
            "tooling.inventory must be an object.".to_string(),
        ));
    };

    let mut out = JsonMap::new();
    for (name, categories) in [
        ("holders", HOLDER_CATEGORIES),
        ("inserts", INSERT_CATEGORIES),
    ] {
        let items_slice: Vec<&Value> = match inventory.get(name) {
            None | Some(Value::Null) => Vec::new(),
            Some(Value::Array(arr)) => arr.iter().collect(),
            Some(_) => {
                return Err(ScError::custom(
                    "InventoryError",
                    format!("tooling.inventory.{name} must be a list of objects."),
                ));
            }
        };
        if items_slice.iter().any(|item| !item.is_object()) {
            return Err(ScError::custom(
                "InventoryError",
                format!("tooling.inventory.{name} must be a list of objects."),
            ));
        }
        let mut seen: HashSet<String> = HashSet::new();
        let mut rows: Vec<Value> = Vec::new();
        for item_val in items_slice {
            let item = item_val.as_object().unwrap();
            let Some(item_id) = item
                .get("item_id")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            else {
                return Err(ScError::custom(
                    "InventoryError",
                    format!("tooling.inventory.{name} needs a unique item_id for each item."),
                ));
            };
            if !seen.insert(item_id.to_string()) {
                return Err(ScError::custom(
                    "InventoryError",
                    format!("tooling.inventory.{name} needs a unique item_id for each item."),
                ));
            }
            let Some(quantity) = non_bool_int(item.get("quantity")).filter(|&q| q >= 0) else {
                return Err(ScError::custom("InventoryError", format!(
                    "tooling.inventory.{name} quantity of {item_id} must be an integer of 0 or more."
                )));
            };
            let cat = item.get("category").and_then(Value::as_str).unwrap_or("");
            if !categories.contains(&cat) {
                // One item of an unknown category is left out (`ignored_items` names it in a warning);
                // it does not refuse the whole inventory (d2o_tool_categories_v1).
                continue;
            }
            let specs = item
                .get("specs")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let iso_code = fallback_value(item.get("iso_code"), specs.get("iso_code"));
            let grade = fallback_value(item.get("grade"), specs.get("grade"));
            let catalogue_id = match item.get("catalogue_id") {
                Some(Value::String(s)) => Value::String(s.clone()),
                _ => Value::Null,
            };
            let mut row = JsonMap::new();
            row.insert("item_id".to_string(), Value::String(item_id.to_string()));
            row.insert(
                "type_id".to_string(),
                item.get("type_id").cloned().unwrap_or(Value::Null),
            );
            row.insert("category".to_string(), Value::String(cat.to_string()));
            row.insert("iso_code".to_string(), iso_code);
            row.insert("quantity".to_string(), serde_json::json!(quantity));
            row.insert("grade".to_string(), grade);
            row.insert("specs".to_string(), Value::Object(specs));
            row.insert("catalogue_id".to_string(), catalogue_id);
            rows.push(Value::Object(row));
        }
        out.insert(name.to_string(), Value::Array(rows));
    }

    let built_slice: Vec<&Value> = match inventory.get("built") {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::Array(arr)) => arr.iter().collect(),
        Some(_) => {
            return Err(ScError::custom(
                "InventoryError",
                "tooling.inventory.built must be a list of objects.".to_string(),
            ));
        }
    };
    if built_slice.iter().any(|item| !item.is_object()) {
        return Err(ScError::custom(
            "InventoryError",
            "tooling.inventory.built must be a list of objects.".to_string(),
        ));
    }
    let holder_ids: HashSet<String> = out
        .get("holders")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|h| {
            h.get("item_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    let mut built_rows: Vec<Value> = Vec::new();
    let mut seen_built: HashSet<String> = HashSet::new();
    for item_val in built_slice {
        let item = item_val.as_object().unwrap();
        let Some(aid) = item
            .get("assembly_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            return Err(ScError::custom(
                "InventoryError",
                "tooling.inventory.built needs a unique assembly_id for each entry.".to_string(),
            ));
        };
        if !seen_built.insert(aid.to_string()) {
            return Err(ScError::custom(
                "InventoryError",
                "tooling.inventory.built needs a unique assembly_id for each entry.".to_string(),
            ));
        }
        let holder_val = item.get("holder_item_id");
        let holder: Option<String> = match holder_val {
            None | Some(Value::Null) => None,
            Some(Value::String(s)) => Some(s.clone()),
            Some(_) => {
                return Err(ScError::custom(
                    "InventoryError",
                    format!(
                        "tooling.inventory.built holder_item_id of {aid} must be a string or null."
                    ),
                ));
            }
        };
        let station_val = item.get("station");
        let station: Value = match station_val {
            None | Some(Value::Null) => Value::Null,
            Some(v) if _positive_int(Some(v)) => v.clone(),
            Some(_) => {
                return Err(ScError::custom(
                    "InventoryError",
                    format!(
                    "tooling.inventory.built station of {aid} must be a positive integer or null."
                ),
                ));
            }
        };
        let resolved_holder = holder
            .filter(|h| holder_ids.contains(h))
            .map(Value::String)
            .unwrap_or(Value::Null);
        let mut entry = JsonMap::new();
        entry.insert("assembly_id".to_string(), Value::String(aid.to_string()));
        entry.insert("holder_item_id".to_string(), resolved_holder);
        entry.insert("station".to_string(), station);
        built_rows.push(Value::Object(entry));
    }
    out.insert("built".to_string(), Value::Array(built_rows));
    Ok(Some(out))
}

// py: lathe_cam/tool_inventory.py::ignored_items @ 521a9a1aac3f
pub fn ignored_items(tooling: Option<&JsonMap<String, Value>>) -> Vec<(String, String, Value)> {
    let Some(inventory) = tooling
        .and_then(|t| t.get("inventory"))
        .and_then(Value::as_object)
    else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for name in ["holders", "inserts", "tools"] {
        let Some(items) = inventory.get(name).and_then(Value::as_array) else {
            continue;
        };
        for item_val in items {
            let Some(item) = item_val.as_object() else {
                continue;
            };
            let Some(item_id) = item.get("item_id").and_then(Value::as_str) else {
                continue;
            };
            let cat_str = item.get("category").and_then(Value::as_str);
            let known_cat = match (name, cat_str) {
                ("holders", Some(c)) => HOLDER_CATEGORIES.contains(&c),
                ("inserts", Some(c)) => INSERT_CATEGORIES.contains(&c),
                ("tools", Some(c)) => solid_categories(c).is_some(),
                _ => false,
            };
            if !known_cat {
                out.push((
                    name.to_string(),
                    item_id.to_string(),
                    item.get("category").cloned().unwrap_or(Value::Null),
                ));
            }
        }
    }
    out
}

// py: lathe_cam/tool_inventory.py::_row_codes @ 90d6de040be6
pub fn _row_codes(
    row: &JsonMap<String, Value>,
    supplied: Option<&JsonMap<String, Value>>,
    kind: &str,
) -> Vec<String> {
    let keys = if kind == "holder" {
        ("holder_iso", "holder_sku")
    } else {
        ("insert_iso", "insert_code")
    };
    let mut raw: Vec<Option<&str>> = vec![
        row.get(keys.0).and_then(Value::as_str),
        row.get(keys.1).and_then(Value::as_str),
        supplied.and_then(|s| s.get(keys.0)).and_then(Value::as_str),
    ];
    let mut seen: IndexSet<String> = IndexSet::new();
    for c in raw.drain(..).flatten() {
        if !c.trim().is_empty() {
            seen.insert(c.to_string());
        }
    }
    let mut codes: Vec<String> = seen.into_iter().collect();
    if kind == "holder" {
        // A stack such as "MGMN-blade+AFQCR": each part can be the owned holder item.
        let mut extras = Vec::new();
        for c in &codes {
            if c.contains('+') {
                for part in c.split('+') {
                    if !part.trim().is_empty() {
                        extras.push(part.to_string());
                    }
                }
            }
        }
        codes.extend(extras);
    }
    codes
}

// py: lathe_cam/tool_inventory.py::_row_insert_key @ 21c45acfb6e7
pub fn _row_insert_key(
    row: &JsonMap<String, Value>,
    supplied: Option<&JsonMap<String, Value>>,
) -> Option<(String, Option<String>)> {
    let keys = _row_insert_keys(row, supplied);
    keys.into_iter().next()
}

// py: lathe_cam/tool_inventory.py::_row_insert_keys @ f051182f77b3
pub fn _row_insert_keys(
    row: &JsonMap<String, Value>,
    supplied: Option<&JsonMap<String, Value>>,
) -> Vec<(String, Option<String>)> {
    if row
        .get("role")
        .and_then(Value::as_str)
        .is_some_and(|r| NO_INSERT_ROLES.contains(&r))
    {
        return Vec::new();
    }
    let mut classes: BTreeSet<&'static str> = BTreeSet::new();
    if let Some(arr) = row.get("materials").and_then(Value::as_array) {
        for m in arr {
            if let Some(ms) = m.as_str() {
                if let Some(cls) = material_class_for(ms) {
                    classes.insert(cls);
                }
            }
        }
    }
    let mut keys = Vec::new();
    for code in _row_codes(row, supplied, "insert") {
        let mut text = code.trim().to_uppercase();
        let mut iso: Option<String> = None;
        for (suffix, cls) in CLASS_SUFFIXES {
            if text.len() > suffix.len() && text.ends_with(suffix) {
                let prev = text.as_bytes()[text.len() - suffix.len() - 1];
                if prev == b'-' || (prev as char).is_whitespace() {
                    text.truncate(text.len() - suffix.len() - 1);
                    iso = Some(cls.to_string());
                    break;
                }
            }
        }
        if iso.is_none() && classes.len() == 1 {
            iso = classes.iter().next().map(|s| (*s).to_string());
        }
        keys.push((_norm(Some(&text)), iso));
    }
    keys
}

// py: lathe_cam/tool_inventory.py::_item_class @ d13c029e231c
pub fn _item_class(item: &JsonMap<String, Value>) -> Option<String> {
    let application = item
        .get("specs")
        .and_then(Value::as_object)
        .and_then(|s| s.get("application"));
    for candidate in [application, item.get("grade")] {
        if let Some(text) = candidate.and_then(Value::as_str) {
            let trimmed = text.trim();
            if let Some(ch) = trimmed.chars().next() {
                let up = ch.to_ascii_uppercase();
                if ISO_CLASSES.contains(up) {
                    return Some(up.to_string());
                }
            }
        }
    }
    None
}

// py: lathe_cam/tool_inventory.py::_codes_match @ 8a92acea2420
pub fn _codes_match(a: Option<&str>, b: Option<&str>) -> bool {
    let a = _norm(a);
    let b = _norm(b);
    a.len() >= 4 && b.len() >= 4 && (a.starts_with(&b) || b.starts_with(&a))
}

// py: lathe_cam/tool_inventory.py::holder_items_for @ 909dea653aaa
pub fn holder_items_for(
    row: &JsonMap<String, Value>,
    supplied: Option<&JsonMap<String, Value>>,
    inventory: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let codes = _row_codes(row, supplied, "holder");
    let linked: HashSet<String> = row
        .get("catalogue_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    let mut out = Vec::new();
    if let Some(holders) = inventory.get("holders").and_then(Value::as_array) {
        for h_val in holders {
            let Some(h) = h_val.as_object() else {
                continue;
            };
            let qty = non_bool_int(h.get("quantity")).unwrap_or(0);
            if qty <= 0 {
                continue;
            }
            let by_cat = h
                .get("catalogue_id")
                .and_then(Value::as_str)
                .is_some_and(|cid| linked.contains(cid));
            let by_code = codes
                .iter()
                .any(|code| _codes_match(h.get("iso_code").and_then(Value::as_str), Some(code)));
            if by_cat || by_code {
                out.push(h.clone());
            }
        }
    }
    out
}

// py: lathe_cam/tool_inventory.py::insert_items_for @ e3d35a619e69
pub fn insert_items_for(
    row: &JsonMap<String, Value>,
    supplied: Option<&JsonMap<String, Value>>,
    inventory: &JsonMap<String, Value>,
) -> Option<Vec<JsonMap<String, Value>>> {
    let keys = _row_insert_keys(row, supplied);
    if keys.is_empty() {
        return None;
    }
    let mut found = Vec::new();
    let linked: HashSet<String> = row
        .get("catalogue_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    if let Some(inserts) = inventory.get("inserts").and_then(Value::as_array) {
        for item_val in inserts {
            let Some(item) = item_val.as_object() else {
                continue;
            };
            let qty = non_bool_int(item.get("quantity")).unwrap_or(0);
            if qty <= 0 {
                continue;
            }
            if item
                .get("catalogue_id")
                .and_then(Value::as_str)
                .is_some_and(|cid| linked.contains(cid))
            {
                found.push(item.clone());
                continue;
            }
            let cls = _item_class(item);
            let item_iso = item.get("iso_code").and_then(Value::as_str);
            let matched = keys.iter().any(|(base, iso)| {
                _codes_match(item_iso, Some(base))
                    && (iso.is_none() || cls.is_none() || cls.as_deref() == iso.as_deref())
            });
            if matched {
                found.push(item.clone());
            }
        }
    }
    Some(found)
}

// py: lathe_cam/tool_inventory.py::_changes_on @ f6da2b1f418e
pub fn _changes_on(
    sequence: &[String],
    tools: &HashSet<String>,
    ident: &IndexMap<String, InsertIdent>,
) -> usize {
    let used: Vec<&InsertIdent> = sequence
        .iter()
        .filter(|aid| tools.contains(aid.as_str()))
        .filter_map(|aid| ident.get(aid))
        .collect();
    used.windows(2).filter(|w| w[0] != w[1]).count()
}

// py: lathe_cam/tool_inventory.py::_assign_group @ 98aae64de46d
pub fn _assign_group(
    tools: &[String],
    sequence: &[String],
    allowed: &IndexMap<String, Vec<usize>>,
    preferred: &IndexMap<String, usize>,
    ident: &IndexMap<String, InsertIdent>,
) -> IndexMap<String, usize> {
    let choices: Vec<&Vec<usize>> = tools.iter().map(|aid| &allowed[aid]).collect();
    let mut total: usize = 1;
    let mut exceeded = false;
    for c in &choices {
        match total.checked_mul(c.len()) {
            Some(v) if v <= SEARCH_LIMIT => total = v,
            _ => {
                exceeded = true;
                break;
            }
        }
    }
    if exceeded {
        return _greedy(tools, sequence, allowed, preferred, ident);
    }

    let n = choices.len();
    if n == 0 || choices.iter().any(|c| c.is_empty()) {
        return IndexMap::new();
    }

    let mut idxs = vec![0_usize; n];
    let mut best_key: Option<(usize, usize, usize, Vec<usize>)> = None;
    let mut best_map: IndexMap<String, usize> = IndexMap::new();

    loop {
        let combo: Vec<usize> = (0..n).map(|i| choices[i][idxs[i]]).collect();
        let mut by_unit: BTreeMap<usize, HashSet<String>> = BTreeMap::new();
        let mut moved = 0_usize;
        let mut rank = 0_usize;
        for (i, aid) in tools.iter().enumerate() {
            let unit = combo[i];
            by_unit.entry(unit).or_default().insert(aid.clone());
            if preferred.get(aid).is_some_and(|&p| p != unit) {
                moved += 1;
            }
            rank += idxs[i];
        }
        let changes: usize = by_unit
            .values()
            .map(|members| _changes_on(sequence, members, ident))
            .sum();
        let key = (changes, moved, rank, combo.clone());
        if best_key.as_ref().is_none_or(|bk| key < *bk) {
            best_key = Some(key);
            best_map.clear();
            for (i, aid) in tools.iter().enumerate() {
                best_map.insert(aid.clone(), combo[i]);
            }
        }

        let mut pos = n;
        while pos > 0 {
            pos -= 1;
            idxs[pos] += 1;
            if idxs[pos] < choices[pos].len() {
                break;
            }
            idxs[pos] = 0;
            if pos == 0 {
                return best_map;
            }
        }
    }
}

// py: lathe_cam/tool_inventory.py::_greedy @ 14994b387f73
pub fn _greedy(
    tools: &[String],
    sequence: &[String],
    allowed: &IndexMap<String, Vec<usize>>,
    preferred: &IndexMap<String, usize>,
    ident: &IndexMap<String, InsertIdent>,
) -> IndexMap<String, usize> {
    let mut mapping: IndexMap<String, usize> = IndexMap::new();
    for aid in tools {
        let options = &allowed[aid];
        if let Some(&pref) = preferred.get(aid) {
            if options.contains(&pref) && !mapping.values().any(|&v| v == pref) {
                mapping.insert(aid.clone(), pref);
                continue;
            }
        }
        let mut best_u = options[0];
        let mut best_key = (usize::MAX, usize::MAX);
        for (pos, &u) in options.iter().enumerate() {
            let mut members: HashSet<String> = mapping
                .iter()
                .filter_map(|(a, &v)| if v == u { Some(a.clone()) } else { None })
                .collect();
            members.insert(aid.clone());
            let key = (_changes_on(sequence, &members, ident), pos);
            if key < best_key {
                best_key = key;
                best_u = u;
            }
        }
        mapping.insert(aid.clone(), best_u);
    }
    mapping
}

#[derive(Debug, Clone)]
pub struct ItemPlan {
    pub items: IndexMap<String, JsonMap<String, Value>>,
    pub unit: IndexMap<String, Option<(String, usize)>>,
    pub ident: IndexMap<String, InsertIdent>,
    pub changes: Vec<JsonMap<String, Value>>,
    pub missing: Vec<(String, String)>,
    pub built_station: IndexMap<String, i64>,
    pub unit_built_station: IndexMap<(String, usize), i64>,
}

impl Default for ItemPlan {
    fn default() -> Self {
        Self::new()
    }
}

impl ItemPlan {
    // py: lathe_cam/tool_inventory.py::ItemPlan.__init__ @ 333aec8fde6a
    pub fn new() -> Self {
        Self {
            items: IndexMap::new(),
            unit: IndexMap::new(),
            ident: IndexMap::new(),
            changes: Vec::new(),
            missing: Vec::new(),
            built_station: IndexMap::new(),
            unit_built_station: IndexMap::new(),
        }
    }

    // py: lathe_cam/tool_inventory.py::ItemPlan.shares_unit @ e0d0903aaa0e
    pub fn shares_unit(&self, a: &str, b: &str) -> bool {
        a != b
            && self
                .unit
                .get(a)
                .and_then(|u| u.as_ref())
                .is_some_and(|ua| self.unit.get(b).and_then(|u| u.as_ref()) == Some(ua))
    }
}

// py: lathe_cam/tool_inventory.py::plan_items @ b73871efa59c
pub fn plan_items(
    sequence: &[String],
    rows: &IndexMap<String, JsonMap<String, Value>>,
    inventory: &JsonMap<String, Value>,
    supplied: Option<&IndexMap<String, JsonMap<String, Value>>>,
) -> ItemPlan {
    let empty_supplied: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let supplied = supplied.unwrap_or(&empty_supplied);
    let mut plan = ItemPlan::new();

    let mut order_set: IndexSet<String> = IndexSet::new();
    for aid in sequence {
        order_set.insert(aid.clone());
    }
    let order: Vec<String> = order_set.into_iter().collect();

    let built_list: Vec<&JsonMap<String, Value>> = inventory
        .get("built")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    let mut built: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for b in &built_list {
        if let Some(aid) = b.get("assembly_id").and_then(Value::as_str) {
            built.insert(aid.to_string(), *b);
            if let Some(st) = non_bool_int(b.get("station")) {
                plan.built_station.insert(aid.to_string(), st);
            }
        }
    }

    let holder_list: Vec<&JsonMap<String, Value>> = inventory
        .get("holders")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    let mut holders: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    let mut units: Vec<(String, usize)> = Vec::new();
    for h in &holder_list {
        if let Some(item_id) = h.get("item_id").and_then(Value::as_str) {
            holders.insert(item_id.to_string(), *h);
            let qty = non_bool_int(h.get("quantity")).unwrap_or(0).max(0) as usize;
            for k in 0..qty {
                units.push((item_id.to_string(), k));
            }
        }
    }
    let unit_index: IndexMap<(String, usize), usize> = units
        .iter()
        .enumerate()
        .map(|(i, u)| (u.clone(), i))
        .collect();

    // The insert of each tool: the first owned item of the same code and material class.
    let mut insert_options: IndexMap<String, Option<Vec<JsonMap<String, Value>>>> = IndexMap::new();
    for aid in &order {
        let options = insert_items_for(&rows[aid], supplied.get(aid), inventory);
        let id = match &options {
            None => InsertIdent::NoInsert(aid.clone()),
            Some(opts) => {
                if let Some(first) = opts.first() {
                    InsertIdent::ItemId(
                        first
                            .get("item_id")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .to_string(),
                    )
                } else {
                    InsertIdent::InsertKey(_row_insert_key(&rows[aid], supplied.get(aid)))
                }
            }
        };
        plan.ident.insert(aid.clone(), id);
        insert_options.insert(aid.clone(), options);
    }

    // Units that a built assembly occupies now. A built assembly without a known holder takes a free unit
    // of a matching holder item only when it is at a station (it is physically there).
    let sorted_built = py_sorted_by_key(
        built_list,
        |b| {
            (
                b.get("holder_item_id").is_none_or(Value::is_null),
                b.get("station").is_none_or(Value::is_null),
                b.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        },
        false,
    );
    let mut occupied: IndexMap<String, usize> = IndexMap::new();
    for b in sorted_built {
        let aid = b
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let holder = b.get("holder_item_id").and_then(Value::as_str);
        let mut candidates: Vec<usize> = Vec::new();
        if let Some(hid) = holder {
            if let Some(h) = holders.get(hid) {
                let qty = non_bool_int(h.get("quantity")).unwrap_or(0).max(0) as usize;
                for k in 0..qty {
                    if let Some(&ui) = unit_index.get(&(hid.to_string(), k)) {
                        candidates.push(ui);
                    }
                }
            }
        } else if !b.get("station").is_none_or(Value::is_null) && rows.contains_key(&aid) {
            let matched = holder_items_for(&rows[&aid], supplied.get(&aid), inventory);
            for h in matched {
                let hid = h
                    .get("item_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                let qty = non_bool_int(h.get("quantity")).unwrap_or(0).max(0) as usize;
                for k in 0..qty {
                    if let Some(&ui) = unit_index.get(&(hid.clone(), k)) {
                        candidates.push(ui);
                    }
                }
            }
        }
        if let Some(free) = candidates
            .into_iter()
            .find(|u| !occupied.values().any(|&occ| occ == *u))
        {
            occupied.insert(aid, free);
        }
    }
    let occupant: IndexMap<usize, String> =
        occupied.iter().map(|(aid, &u)| (u, aid.clone())).collect();
    for (aid, &u) in &occupied {
        if let Some(&st) = plan.built_station.get(aid) {
            plan.unit_built_station.insert(units[u].clone(), st);
        }
    }
    let job: HashSet<String> = order.iter().cloned().collect();

    // Compute insert identity for occupied mounted assemblies not in `order`, and check
    // explicit `equivalent_assembly_ids` / master IDs so a required spare (e.g. `groove_mgmn`)
    // prioritizes reusing the exact physical unit already mounted on the turret (`partoff_mgmn` on T2)
    // even if a spare holder exists in inventory (d2o#2360).
    let mut occupied_ident: IndexMap<String, InsertIdent> = IndexMap::new();
    for aid in occupied.keys() {
        if let Some(id) = plan.ident.get(aid) {
            occupied_ident.insert(aid.clone(), id.clone());
        } else if let Some(row) = rows.get(aid) {
            let options = insert_items_for(row, supplied.get(aid), inventory);
            let id = match &options {
                None => InsertIdent::NoInsert(aid.clone()),
                Some(opts) => {
                    if let Some(first) = opts.first() {
                        InsertIdent::ItemId(
                            first
                                .get("item_id")
                                .and_then(Value::as_str)
                                .unwrap_or("")
                                .to_string(),
                        )
                    } else {
                        InsertIdent::InsertKey(_row_insert_key(row, supplied.get(aid)))
                    }
                }
            };
            occupied_ident.insert(aid.clone(), id);
        }
    }
    let is_phys_equiv = |aid: &str, other: &str| -> bool {
        if aid == other {
            return true;
        }
        let lists_equiv = |src: &str, target: &str| -> bool {
            [supplied.get(src), rows.get(src)]
                .into_iter()
                .flatten()
                .filter_map(|m| m.get("equivalent_assembly_ids").and_then(Value::as_array))
                .flatten()
                .filter_map(Value::as_str)
                .any(|s| s == target)
        };
        if lists_equiv(aid, other) || lists_equiv(other, aid) {
            return true;
        }
        let field_of = |id: &str, key: &str| -> Option<&str> {
            [supplied.get(id), rows.get(id)]
                .into_iter()
                .flatten()
                .filter_map(|m| m.get(key).and_then(Value::as_str))
                .map(str::trim)
                .find(|s| !s.is_empty())
        };
        if let (Some(hm_a), Some(hm_b)) = (
            field_of(aid, "holder_tool_master_id"),
            field_of(other, "holder_tool_master_id"),
        ) {
            if hm_a == hm_b
                && field_of(aid, "insert_tool_master_id")
                    == field_of(other, "insert_tool_master_id")
            {
                return true;
            }
        }
        if let (Some(id_a), Some(id_b)) = (plan.ident.get(aid), occupied_ident.get(other)) {
            if matches!(id_a, InsertIdent::ItemId(_)) && id_a == id_b {
                return true;
            }
        }
        false
    };

    let rank = |u: usize, own: Option<usize>, aid: &str| -> (usize, usize) {
        if Some(u) == own {
            return (0, u);
        }
        let Some(holder_aid) = occupant.get(&u) else {
            return (1, u);
        };
        if is_phys_equiv(aid, holder_aid) {
            return (0, u);
        }
        if job.contains(holder_aid) {
            return (4, u);
        }
        (
            if !plan.built_station.contains_key(holder_aid) {
                2
            } else {
                3
            },
            u,
        )
    };

    let mut allowed: IndexMap<String, Vec<usize>> = IndexMap::new();
    for aid in &order {
        let mut matched = holder_items_for(&rows[aid], supplied.get(aid), inventory);
        let linked = built
            .get(aid)
            .and_then(|b| b.get("holder_item_id"))
            .and_then(Value::as_str);
        if let Some(linked_id) = linked {
            let already = matched
                .iter()
                .any(|h| h.get("item_id").and_then(Value::as_str) == Some(linked_id));
            if !already {
                if let Some(h) = holders.get(linked_id) {
                    matched.push((*h).clone());
                }
            }
        }
        let mut options: Vec<usize> = Vec::new();
        for h in matched {
            let hid = h
                .get("item_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let qty = non_bool_int(h.get("quantity")).unwrap_or(0).max(0) as usize;
            for k in 0..qty {
                if let Some(&ui) = unit_index.get(&(hid.clone(), k)) {
                    options.push(ui);
                }
            }
        }
        if options.is_empty() {
            plan.missing.push((aid.clone(), "holder".to_string()));
            plan.unit.insert(aid.clone(), None);
            continue;
        }
        let own = occupied.get(aid).copied();
        let sorted_opts = py_sorted_by_key(options, |&u| rank(u, own, aid), false);
        allowed.insert(aid.clone(), sorted_opts);
    }

    // Holder groups: tools whose unit choices touch the same units.
    let mut seen_groups: HashSet<String> = HashSet::new();
    let allowed_keys: Vec<String> = allowed.keys().cloned().collect();
    for aid in &allowed_keys {
        if seen_groups.contains(aid) {
            continue;
        }
        let mut group: HashSet<String> = HashSet::new();
        let mut todo: Vec<String> = vec![aid.clone()];
        while let Some(a) = todo.pop() {
            if !group.insert(a.clone()) {
                continue;
            }
            let a_set: HashSet<usize> = allowed[&a].iter().copied().collect();
            for b in &allowed_keys {
                if !group.contains(b) && allowed[b].iter().any(|u| a_set.contains(u)) {
                    todo.push(b.clone());
                }
            }
        }
        seen_groups.extend(group.iter().cloned());
        let members: Vec<String> = order
            .iter()
            .filter(|a| group.contains(a.as_str()))
            .cloned()
            .collect();
        let assigned = _assign_group(&members, sequence, &allowed, &occupied, &plan.ident);
        for (a, u) in assigned {
            plan.unit.insert(a, Some(units[u].clone()));
        }
    }

    // An insert item is used at most quantity times at the same time: once for each holder that carries it.
    let mut carriers: IndexMap<String, HashSet<Option<(String, usize)>>> = IndexMap::new();
    for aid in &order {
        let options = &insert_options[aid];
        let unit = plan.unit.get(aid).cloned().flatten();
        let mut insert: Option<&JsonMap<String, Value>> = None;
        if let Some(opts) = options {
            for item in opts {
                let iid = item
                    .get("item_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                let qty = non_bool_int(item.get("quantity")).unwrap_or(0).max(0) as usize;
                let holding = carriers.entry(iid).or_default();
                if holding.contains(&unit) || holding.len() < qty {
                    insert = Some(item);
                    holding.insert(unit.clone());
                    break;
                }
            }
            if let Some(ins) = insert {
                let iid = ins
                    .get("item_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                plan.ident.insert(aid.clone(), InsertIdent::ItemId(iid));
            } else {
                plan.missing.push((aid.clone(), "insert".to_string()));
            }
        }
        let holder = unit.as_ref().and_then(|(hid, _)| holders.get(hid).copied());
        let mut rec = JsonMap::new();
        rec.insert(
            "holder_item_id".to_string(),
            holder
                .and_then(|h| h.get("item_id"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        rec.insert(
            "insert_item_id".to_string(),
            insert
                .and_then(|i| i.get("item_id"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        rec.insert(
            "holder_type_id".to_string(),
            holder
                .and_then(|h| h.get("type_id"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        rec.insert(
            "insert_type_id".to_string(),
            insert
                .and_then(|i| i.get("type_id"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        plan.items.insert(aid.clone(), rec);
    }

    let mut loaded: IndexMap<(String, usize), String> = IndexMap::new();
    for (index, aid) in sequence.iter().enumerate() {
        let Some(unit) = plan.unit.get(aid).cloned().flatten() else {
            continue;
        };
        if let Some(prev) = loaded.get(&unit) {
            if plan.ident.get(prev) != plan.ident.get(aid) {
                let mut ch = JsonMap::new();
                ch.insert(
                    "after_index".to_string(),
                    serde_json::json!(index as i64 - 1),
                );
                ch.insert("unit".to_string(), serde_json::json!([unit.0, unit.1]));
                ch.insert("out".to_string(), Value::String(prev.clone()));
                ch.insert("in".to_string(), Value::String(aid.clone()));
                plan.changes.push(ch);
            }
        }
        loaded.insert(unit, aid.clone());
    }
    plan
}

// py: lathe_cam/tool_inventory.py::register_assembly @ 80ad13e47ead
pub fn register_assembly(
    aid: &str,
    plan: &ItemPlan,
    rows: &IndexMap<String, JsonMap<String, Value>>,
    inventory: &JsonMap<String, Value>,
    register: &BTreeSet<String>,
    supplied: &IndexMap<String, JsonMap<String, Value>>,
    taken: &HashSet<String>,
) -> Option<String> {
    if register.contains(aid) {
        return Some(aid.to_string());
    }
    let items = plan.items.get(aid);
    let holder = items.and_then(|m| non_empty_str_opt(m.get("holder_item_id")))?;
    let insert = items.and_then(|m| non_empty_str_opt(m.get("insert_item_id")));
    for other in register {
        if taken.contains(other) || !rows.contains_key(other) {
            continue;
        }
        let holders: HashSet<String> =
            holder_items_for(&rows[other], supplied.get(other), inventory)
                .into_iter()
                .filter_map(|h| non_empty_str_opt(h.get("item_id")))
                .collect();
        let inserts = insert_items_for(&rows[other], supplied.get(other), inventory);
        let insert_ok = match (&inserts, &insert) {
            (Some(ins_list), Some(ins_id)) => ins_list
                .iter()
                .any(|i| i.get("item_id").and_then(Value::as_str) == Some(ins_id.as_str())),
            (None, None) => true,
            _ => false,
        };
        if holders.contains(&holder) && insert_ok {
            return Some(other.clone());
        }
    }
    None
}

// py: lathe_cam/tool_inventory.py::shared_stations @ 8e431181a1f1
pub fn shared_stations(
    plan: &ItemPlan,
    sequence: &[String],
    indices: &[usize],
    stations: &IndexMap<String, i64>,
    labels: &IndexMap<String, String>,
) -> IndexMap<i64, JsonMap<String, Value>> {
    let mut loaded: IndexMap<(String, usize), String> = IndexMap::new();
    let start_idx = indices.first().copied().unwrap_or(0);
    for aid in sequence.iter().take(start_idx) {
        if let Some(unit) = plan.unit.get(aid).cloned().flatten() {
            loaded.insert(unit, aid.clone());
        }
    }
    let mut unique_units: IndexSet<(String, usize)> = IndexSet::new();
    for aid in sequence {
        if let Some(unit) = plan.unit.get(aid).cloned().flatten() {
            unique_units.insert(unit);
        }
    }
    let mut unique_seq: IndexSet<String> = IndexSet::new();
    for aid in sequence {
        unique_seq.insert(aid.clone());
    }
    let mut out: IndexMap<i64, JsonMap<String, Value>> = IndexMap::new();
    for unit in unique_units {
        let members: Vec<String> = unique_seq
            .iter()
            .filter(|a| plan.unit.get(a.as_str()).and_then(|u| u.as_ref()) == Some(&unit))
            .cloned()
            .collect();
        if members.len() < 2 {
            continue;
        }
        let first = loaded
            .get(&unit)
            .cloned()
            .unwrap_or_else(|| members[0].clone());
        let mut inserts_map = JsonMap::new();
        for a in &members {
            inserts_map.insert(
                a.clone(),
                Value::String(labels.get(a).cloned().unwrap_or_default()),
            );
        }
        let mut entry = JsonMap::new();
        entry.insert(
            "initial".to_string(),
            Value::String(labels.get(&first).cloned().unwrap_or_default()),
        );
        entry.insert("inserts".to_string(), Value::Object(inserts_map));
        if let Some(&st) = stations.get(&members[0]) {
            out.insert(st, entry);
        }
    }
    out
}

fn materials_for_iso_class(iso_class: &str) -> &'static [&'static str] {
    match iso_class {
        "P" => &["mild_steel", "steel", "carbon_steel", "alloy_steel"],
        "M" => &["stainless_steel", "stainless"],
        "K" => &["cast_iron"],
        "N" => &["aluminium", "aluminum", "non_ferrous", "brass", "copper"],
        "S" => &["titanium", "inconel", "superalloy"],
        "H" => &["hardened_steel"],
        _ => &[],
    }
}

fn catalogue_row_by_id(catalogue_id: &str) -> Option<&'static JsonMap<String, Value>> {
    static INDEX: OnceLock<BTreeMap<String, &'static JsonMap<String, Value>>> = OnceLock::new();
    let map = INDEX.get_or_init(|| {
        let mut m = BTreeMap::new();
        if let Some(rows) = d2cnc_toolcat::catalogue()
            .get("rows")
            .and_then(Value::as_array)
        {
            for r in rows {
                if let Some(obj) = r.as_object() {
                    if let Some(id) = obj.get("id").and_then(Value::as_str) {
                        m.insert(id.to_string(), obj);
                    }
                }
            }
        }
        m
    });
    map.get(catalogue_id).copied()
}

fn insert_iso_classes(item: &JsonMap<String, Value>) -> Vec<String> {
    let mut classes: BTreeSet<String> = BTreeSet::new();
    let specs = item.get("specs").and_then(Value::as_object);
    if let Some(groups) = specs
        .and_then(|s| s.get("iso_groups"))
        .and_then(Value::as_array)
    {
        for g in groups {
            if let Some(s) = g.as_str() {
                let up = s.trim().to_ascii_uppercase();
                if up.len() == 1 && ISO_CLASSES.contains(up.as_str()) {
                    classes.insert(up);
                }
            }
        }
    }
    if let Some(mats) = specs
        .and_then(|s| s.get("materials"))
        .and_then(Value::as_array)
    {
        for m in mats {
            if let Some(s) = m.as_str() {
                if let Some(cls) = material_class_for(&s.trim().to_ascii_lowercase()) {
                    classes.insert(cls.to_string());
                }
            }
        }
    }
    if classes.is_empty() {
        if let Some(cls) = _item_class(item) {
            classes.insert(cls);
        }
    }
    if classes.is_empty() {
        if let Some(cid) = item.get("catalogue_id").and_then(Value::as_str) {
            if let Some(cat_row) = catalogue_row_by_id(cid) {
                if let Some(groups) = cat_row.get("material_groups").and_then(Value::as_array) {
                    for g in groups {
                        if let Some(s) = g.as_str() {
                            let up = s.trim().to_ascii_uppercase();
                            if up.len() == 1 && ISO_CLASSES.contains(up.as_str()) {
                                classes.insert(up);
                            }
                        }
                    }
                }
            }
        }
    }
    classes.into_iter().collect()
}

/// Synthesize owned indexable turning & boring assemblies (`face`, `od_rough`, `od_finish`, `bore`)
/// directly from `tooling.inventory.holders` × `tooling.inventory.inserts` whenever no stocked
/// assembly in `existing_assemblies` already covers that `(role, holder, insert, iso_class)` pair.
///
/// Resolves insert material compatibility from explicit shop specs, ISO application labels, and
/// `d2cnc_toolcat` catalogue knowledge so adding or reassigning any stocked insert never requires
/// static engine table edits.
pub fn owned_turning_rows(
    tooling: Option<&JsonMap<String, Value>>,
    existing_assemblies: &[Value],
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let Some(inventory) = parse_inventory(tooling)? else {
        return Ok(Vec::new());
    };
    let holders = inventory
        .get("holders")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let inserts = inventory
        .get("inserts")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    if holders.is_empty() || inserts.is_empty() {
        return Ok(Vec::new());
    }

    let existing_objs: Vec<&JsonMap<String, Value>> = existing_assemblies
        .iter()
        .filter_map(Value::as_object)
        .filter(|r| r.get("stocked").and_then(Value::as_bool) != Some(false))
        .collect();

    let already_covered = |role: &str, holder_iso: &str, insert_iso: &str, iso_class: &str| -> bool {
        existing_objs.iter().any(|row| {
            if row.get("role").and_then(Value::as_str) != Some(role) {
                return false;
            }
            let h_match = _row_codes(row, None, "holder")
                .iter()
                .any(|c| _codes_match(Some(holder_iso), Some(c)));
            if !h_match {
                return false;
            }
            _row_insert_keys(row, None).iter().any(|(base, cls)| {
                _codes_match(Some(insert_iso), Some(base))
                    && cls.as_deref() == Some(iso_class)
            })
        })
    };

    let mut seen: HashSet<(String, String, String, String)> = HashSet::new();
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();

    for h_val in holders {
        let Some(h) = h_val.as_object() else {
            continue;
        };
        let cat = h.get("category").and_then(Value::as_str).unwrap_or("");
        if non_bool_int(h.get("quantity")).unwrap_or(0) <= 0
            || !matches!(cat, "turning_holder" | "boring_bar")
        {
            continue;
        }
        let Some(holder_iso) = h
            .get("iso_code")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        let dec_h = crate::iso_tooling::decode_holder(Some(holder_iso));
        let fam = dec_h.get("family").and_then(Value::as_str).unwrap_or("");
        let is_boring = fam == "boring" || cat == "boring_bar";
        if is_boring {
            if fam != "boring" {
                continue;
            }
        } else {
            if fam != "external" {
                continue;
            }
            let approach = dec_h
                .get("approach_angle_deg")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            if approach < 75.0 {
                continue;
            }
        }
        let h_specs = h.get("specs").and_then(Value::as_object);
        let h_cat_params = h
            .get("catalogue_id")
            .and_then(Value::as_str)
            .and_then(catalogue_row_by_id)
            .and_then(|r| r.get("params"))
            .and_then(Value::as_object);
        let hand = dec_h
            .get("hand")
            .and_then(Value::as_str)
            .or_else(|| h_specs.and_then(|s| s.get("hand")).and_then(Value::as_str))
            .unwrap_or("");
        if !matches!(hand, "R" | "L") {
            continue;
        }
        let orientation = if hand == "L" { "left_hand" } else { "right_hand" };
        let holder_seat = h_specs
            .and_then(|s| s.get("insert_iso_code"))
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty());
        let seat_size: Option<String> = holder_seat.and_then(|seat| {
            let norm = _norm(Some(seat));
            let b = norm.as_bytes();
            if b.len() >= 6
                && b[0..4].iter().all(u8::is_ascii_alphabetic)
                && b[4..6].iter().all(u8::is_ascii_digit)
            {
                Some(norm[4..6].to_string())
            } else {
                None
            }
        });
        let Some(h_shape) = dec_h.get("insert_shape_code").and_then(Value::as_str) else {
            continue;
        };
        let Some(h_clr) = dec_h.get("clearance_code").and_then(Value::as_str) else {
            continue;
        };
        let Some(h_size) = dec_h
            .get("insert_size_code")
            .and_then(Value::as_str)
            .or(seat_size.as_deref())
        else {
            continue;
        };
        let shank_mm = h_specs
            .and_then(|s| non_bool_int(s.get("shank_mm").or_else(|| s.get("shank_diameter_mm"))))
            .or_else(|| {
                non_bool_int(
                    dec_h
                        .get("shank_diameter_mm")
                        .or_else(|| dec_h.get("shank_height_mm")),
                )
            })
            .filter(|&v| v > 0)
            .unwrap_or(25);
        let min_bore_mm = h_specs
            .and_then(|s| s.get("min_bore_mm").and_then(Value::as_f64))
            .or_else(|| dec_h.get("min_bore_mm").and_then(Value::as_f64))
            .or_else(|| h_cat_params.and_then(|p| p.get("min_bore_mm").and_then(Value::as_f64)))
            .filter(|&v| v.is_finite() && v > 0.0);
        let f_mm = h_specs
            .and_then(|s| s.get("f_mm").and_then(Value::as_f64))
            .or_else(|| dec_h.get("f_mm").and_then(Value::as_f64))
            .or_else(|| h_cat_params.and_then(|p| p.get("f_mm").and_then(Value::as_f64)))
            .or_else(|| {
                is_boring
                    .then_some(min_bore_mm)
                    .flatten()
                    .map(|mb| (mb - (shank_mm as f64) * 0.5 - 1.0).max((shank_mm as f64) * 0.65))
            })
            .filter(|&v| v.is_finite() && v > 0.0);
        let reach_mm = h_specs
            .and_then(|s| s.get("reach_mm").or_else(|| s.get("max_depth_mm")).and_then(Value::as_f64))
            .or_else(|| h_cat_params.and_then(|p| p.get("reach_mm").and_then(Value::as_f64)))
            .or_else(|| is_boring.then_some((shank_mm as f64) * 3.0))
            .filter(|&v| v.is_finite() && v > 0.0);
        let holder_norm = _norm(Some(holder_iso));
        if holder_norm.is_empty() {
            continue;
        }
        let target_roles: &[&str] = if is_boring {
            &["bore"]
        } else {
            &["face", "od_rough", "od_finish"]
        };

        for ins_val in inserts {
            let Some(ins) = ins_val.as_object() else {
                continue;
            };
            if non_bool_int(ins.get("quantity")).unwrap_or(0) <= 0
                || ins.get("category").and_then(Value::as_str) != Some("turning_insert")
            {
                continue;
            }
            let iso_classes = insert_iso_classes(ins);
            if iso_classes.is_empty() {
                continue;
            }
            let Some(insert_iso) = ins
                .get("iso_code")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            else {
                continue;
            };
            let dec_i = crate::iso_tooling::decode_insert(Some(insert_iso));
            let i_shape = dec_i.get("shape_code").and_then(Value::as_str);
            let i_clr = dec_i.get("clearance_code").and_then(Value::as_str);
            let i_size = dec_i.get("size_code").and_then(Value::as_str);
            if i_shape != Some(h_shape) || i_clr != Some(h_clr) || i_size != Some(h_size) {
                continue;
            }
            if let Some(seat) = holder_seat {
                if !_codes_match(Some(insert_iso), Some(seat)) {
                    continue;
                }
            }
            let ins_specs = ins.get("specs").and_then(Value::as_object);
            let nose_r = dec_i
                .get("nose_radius_mm")
                .and_then(Value::as_f64)
                .or_else(|| {
                    ins_specs
                        .and_then(|s| s.get("nose_radius_mm"))
                        .and_then(Value::as_f64)
                })
                .filter(|&r| r.is_finite() && r > 0.0);
            let Some(nose_r) = nose_r else {
                continue;
            };
            let insert_norm = _norm(Some(insert_iso));
            if insert_norm.is_empty() {
                continue;
            }
            let mut cat_ids: Vec<Value> = Vec::new();
            for cid in [
                h.get("catalogue_id").and_then(Value::as_str),
                ins.get("catalogue_id").and_then(Value::as_str),
            ]
            .into_iter()
            .flatten()
            {
                if !cid.is_empty() {
                    cat_ids.push(Value::String(cid.to_string()));
                }
            }
            let grade = ins
                .get("grade")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty());

            for iso_class in &iso_classes {
                let mats = materials_for_iso_class(iso_class);
                if mats.is_empty() {
                    continue;
                }
                for &role in target_roles {
                    if role == "od_finish" && nose_r > 0.8 + 1e-6 {
                        continue;
                    }
                    if already_covered(role, holder_iso, insert_iso, iso_class) {
                        continue;
                    }
                    let dedupe_key = (
                        role.to_string(),
                        holder_norm.clone(),
                        insert_norm.clone(),
                        iso_class.clone(),
                    );
                    if !seen.insert(dedupe_key) {
                        continue;
                    }
                    let aid = format!(
                        "inv_{role}_{}_{}_{}",
                        holder_norm.to_lowercase(),
                        insert_norm.to_lowercase(),
                        iso_class.to_lowercase()
                    );
                    let mut row = JsonMap::new();
                    row.insert("assembly_id".to_string(), Value::String(aid));
                    row.insert("role".to_string(), Value::String(role.to_string()));
                    row.insert(
                        "source".to_string(),
                        Value::String("d2o_inventory".to_string()),
                    );
                    row.insert("stocked".to_string(), Value::Bool(true));
                    row.insert(
                        "substrate".to_string(),
                        Value::String("carbide".to_string()),
                    );
                    row.insert(
                        "holder_sku".to_string(),
                        Value::String(holder_iso.to_string()),
                    );
                    row.insert(
                        "holder_iso".to_string(),
                        Value::String(holder_iso.to_string()),
                    );
                    row.insert(
                        "insert_code".to_string(),
                        Value::String(insert_iso.to_string()),
                    );
                    row.insert(
                        "insert_iso".to_string(),
                        Value::String(insert_iso.to_string()),
                    );
                    if let Some(g) = grade {
                        row.insert("insert_grade".to_string(), Value::String(g.to_string()));
                    }
                    row.insert(
                        "orientation".to_string(),
                        Value::String(orientation.to_string()),
                    );
                    row.insert(
                        "materials".to_string(),
                        Value::Array(
                            mats.iter()
                                .map(|m| Value::String((*m).to_string()))
                                .collect(),
                        ),
                    );
                    row.insert("nose_radius_mm".to_string(), serde_json::json!(nose_r));
                    if is_boring {
                        row.insert(
                            "shank_diameter_mm".to_string(),
                            serde_json::json!(shank_mm),
                        );
                        row.insert(
                            "station_hint".to_string(),
                            Value::String("internal_40".to_string()),
                        );
                        if let Some(mb) = min_bore_mm {
                            row.insert("min_bore_mm".to_string(), serde_json::json!(mb));
                        }
                        if let Some(f) = f_mm {
                            row.insert("f_mm".to_string(), serde_json::json!(f));
                        }
                        if let Some(r) = reach_mm {
                            row.insert("reach_mm".to_string(), serde_json::json!(r));
                        }
                    } else {
                        row.insert("shank_mm".to_string(), serde_json::json!(shank_mm));
                        row.insert(
                            "station_hint".to_string(),
                            Value::String(format!("external_{shank_mm}x{shank_mm}")),
                        );
                    }
                    row.insert("socket".to_string(), Value::Null);
                    if !cat_ids.is_empty() {
                        row.insert("catalogue_ids".to_string(), Value::Array(cat_ids.clone()));
                    }
                    row.insert(
                        "evidence_status".to_string(),
                        Value::String("inventory_chain_geometry_incomplete".to_string()),
                    );
                    row.insert(
                        "insert_label_establishes_geometry".to_string(),
                        Value::Bool(false),
                    );
                    out.push(row);
                }
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn owned_turning_rows_synthesizes_od_and_bore_from_inventory_and_catalogue() {
        let tooling: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "inventory": {
                "holders": [
                    {
                        "item_id": "h-btjnl",
                        "category": "turning_holder",
                        "iso_code": "BTJNL 2525-M16",
                        "quantity": 1,
                        "specs": {"hand": "L", "shank_mm": 25, "insert_iso_code": "TNMG1604"}
                    },
                    {
                        "item_id": "h-edjnl",
                        "category": "turning_holder",
                        "iso_code": "EDJNL 2525",
                        "quantity": 1,
                        "specs": {"hand": "L", "shank_mm": 25, "insert_iso_code": "DNMG1506"}
                    },
                    {
                        "item_id": "h-bore12",
                        "category": "boring_bar",
                        "iso_code": "S12M-SCLCL06",
                        "quantity": 1,
                        "specs": {"hand": "L", "shank_diameter_mm": 12}
                    }
                ],
                "inserts": [
                    {
                        "item_id": "i-tnmg-ss",
                        "category": "turning_insert",
                        "iso_code": "TNMG160404",
                        "grade": "PC9030",
                        "quantity": 10,
                        "catalogue_id": "turning_insert:tnmg160404-m",
                        "specs": {"application": "M (stainless)", "nose_radius_mm": 0.4}
                    },
                    {
                        "item_id": "i-dnmg-cv",
                        "category": "turning_insert",
                        "iso_code": "DNMG150604",
                        "grade": "CV325",
                        "quantity": 10,
                        "catalogue_id": "turning_insert:dnmg150604-mt",
                        "specs": {"nose_radius_mm": 0.4}
                    },
                    {
                        "item_id": "i-ccmt-ss",
                        "category": "turning_insert",
                        "iso_code": "CCMT060204",
                        "grade": "GC1125",
                        "quantity": 10,
                        "specs": {"application": "M (stainless)", "nose_radius_mm": 0.4}
                    }
                ],
                "built": []
            }
        }))
        .unwrap();
        let existing = vec![serde_json::json!({
            "assembly_id": "od_face_tnmg_stainless",
            "role": "face",
            "holder_sku": "BTJNL-2525",
            "insert_code": "TNMG160404-SS",
            "materials": ["stainless_steel", "stainless"]
        })];
        let rows = owned_turning_rows(Some(&tooling), &existing).expect("owned_turning_rows");
        let aids: BTreeSet<String> = rows
            .iter()
            .filter_map(|r| r.get("assembly_id").and_then(Value::as_str).map(String::from))
            .collect();
        // Existing face assembly is NOT duplicated; od_rough + od_finish ARE synthesized for BTJNL+TNMG(M)
        assert!(!aids.contains("inv_face_btjnl2525m16_tnmg160404_m"));
        assert!(aids.contains("inv_od_rough_btjnl2525m16_tnmg160404_m"));
        assert!(aids.contains("inv_od_finish_btjnl2525m16_tnmg160404_m"));
        // DNMG with blank specs.application resolves P from d2cnc_toolcat catalogue_id
        assert!(aids.contains("inv_od_rough_edjnl2525_dnmg150604_p"));
        assert!(aids.contains("inv_od_finish_edjnl2525_dnmg150604_p"));
        // Boring bar + stainless CCMT060204 synthesizes bore assembly with min_bore_mm
        let bore = rows
            .iter()
            .find(|r| r.get("assembly_id").and_then(Value::as_str) == Some("inv_bore_s12msclcl06_ccmt060204_m"))
            .expect("expected synthesized stainless boring bar assembly");
        assert!(bore.get("min_bore_mm").and_then(Value::as_f64).is_some_and(|v| v > 12.0));
    }
}
