//! Standard purchase specifications, separate from the shop inventory.

use std::cell::RefCell;
use std::collections::hash_map::DefaultHasher;
use std::collections::{BTreeMap, HashSet};
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Mutex, OnceLock};

use sc_py::{py_round, IndexMap, JsonMap, PyFloat, ScResult, Value};
use d2cnc_toolcat::catalogue;
use d2cnc_toolcat::planner::planner_rows;

use crate::drill_cycles::prepare_drill_row;
use crate::iso_tooling::nominal_tool_geometry;
use crate::tool_availability::apply_pool;

const PROCURABLE_TOOLS_JSON: &[u8] =
    include_bytes!("../resources/procurable_tools.json");

// Engine-table standards whose drills are the same rows of the tool catalogue (step-classifier#164).
const SAME_STANDARD: [(&str, &str); 2] = [("DIN338", "DIN 338"), ("DIN340", "DIN 340")];

/// Maximum number of distinct 7-field machine configurations cached across jobs.
const STATIC_ROWS_CACHE_CAP: usize = 8;

struct RowsCacheEntry {
    hash: u64,
    key_parts: [Value; 7],
    rows: Arc<Vec<JsonMap<String, Value>>>,
    by_id: OnceLock<Arc<IndexMap<String, JsonMap<String, Value>>>>,
}

impl RowsCacheEntry {
    fn new(hash: u64, key_parts: [Value; 7], rows: Arc<Vec<JsonMap<String, Value>>>) -> Arc<Self> {
        Arc::new(Self {
            hash,
            key_parts,
            rows,
            by_id: OnceLock::new(),
        })
    }

    fn by_id(&self) -> Arc<IndexMap<String, JsonMap<String, Value>>> {
        Arc::clone(self.by_id.get_or_init(|| {
            let mut map = IndexMap::with_capacity(self.rows.len());
            for r in self.rows.iter() {
                if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
                    map.insert(aid.to_string(), r.clone());
                }
            }
            Arc::new(map)
        }))
    }
}

static STATIC_ROWS: OnceLock<Mutex<Vec<Arc<RowsCacheEntry>>>> = OnceLock::new();

thread_local! {
    static JOB_ROWS: RefCell<Option<Vec<Arc<RowsCacheEntry>>>> =
        const { RefCell::new(None) };
}

fn hash_json_value(v: &Value, h: &mut impl Hasher) {
    match v {
        Value::Null => 0u8.hash(h),
        Value::Bool(b) => {
            1u8.hash(h);
            b.hash(h);
        }
        Value::Number(n) => {
            2u8.hash(h);
            if let Some(i) = n.as_i64() {
                0u8.hash(h);
                i.hash(h);
            } else if let Some(u) = n.as_u64() {
                1u8.hash(h);
                u.hash(h);
            } else if let Some(f) = n.as_f64() {
                2u8.hash(h);
                let bits = if f == 0.0 { 0.0f64.to_bits() } else { f.to_bits() };
                bits.hash(h);
            }
        }
        Value::String(s) => {
            3u8.hash(h);
            s.hash(h);
        }
        Value::Array(arr) => {
            4u8.hash(h);
            arr.len().hash(h);
            for item in arr {
                hash_json_value(item, h);
            }
        }
        Value::Object(map) => {
            5u8.hash(h);
            map.len().hash(h);
            // Order-independent commutative hash across entries; exact `Value::PartialEq`
            // verifies equality on lookup so collisions are impossible.
            let mut acc: u64 = 0;
            for (k, val) in map {
                let mut eh = DefaultHasher::new();
                k.hash(&mut eh);
                hash_json_value(val, &mut eh);
                acc = acc.wrapping_add(eh.finish().rotate_left(13));
            }
            acc.hash(h);
        }
    }
}

fn hash_parts(parts: &[&Value; 7]) -> u64 {
    let mut h = DefaultHasher::new();
    for p in parts {
        hash_json_value(p, &mut h);
    }
    h.finish()
}

fn parts_match(entry: &RowsCacheEntry, hash: u64, parts: &[&Value; 7]) -> bool {
    entry.hash == hash
        && entry
            .key_parts
            .iter()
            .zip(parts.iter())
            .all(|(a, b)| a == *b)
}

fn same_standard(std_name: &str) -> Option<&'static str> {
    SAME_STANDARD
        .iter()
        .find(|&&(k, _)| k == std_name)
        .map(|&(_, v)| v)
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn round3(v: f64) -> PyFloat {
    PyFloat(py_round(v, 3))
}

pub struct RowsCacheGuard {
    active: bool,
}

impl Drop for RowsCacheGuard {
    fn drop(&mut self) {
        if self.active {
            JOB_ROWS.with(|cell| {
                *cell.borrow_mut() = None;
            });
        }
    }
}

// py: lathe_cam/procurable_tools.py::catalogue_rows @ c72003536d37
pub fn catalogue_rows_ref() -> &'static [JsonMap<String, Value>] {
    static PREPARED: OnceLock<Vec<JsonMap<String, Value>>> = OnceLock::new();
    PREPARED
        .get_or_init(|| {
            let parsed: Value = serde_json::from_slice(PROCURABLE_TOOLS_JSON)
                .expect("procurable_tools.json must be valid JSON");
            let mut rows: Vec<JsonMap<String, Value>> = parsed
                .get("tools")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_object().cloned())
                .collect();
            let ids: HashSet<String> = rows
                .iter()
                .filter_map(|r| {
                    r.get("assembly_id")
                        .and_then(Value::as_str)
                        .map(ToString::to_string)
                })
                .collect();
            _catalogue_prices(&mut rows);
            let existing_vals: Vec<Value> = rows.iter().cloned().map(Value::Object).collect();
            for mrow in _market_rows(&existing_vals) {
                let aid = mrow
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                if !ids.contains(aid) {
                    rows.push(mrow.clone());
                }
            }
            rows.into_iter()
                .map(|row| prepare_drill_row(&row, None).unwrap_or(row))
                .collect()
        })
        .as_slice()
}

pub fn catalogue_rows() -> ScResult<Vec<JsonMap<String, Value>>> {
    Ok(catalogue_rows_ref().to_vec())
}

// py: lathe_cam/procurable_tools.py::_plannable @ 9cdb5f5f051e
pub fn _plannable(row: &JsonMap<String, Value>) -> bool {
    let role = row.get("role").and_then(Value::as_str).unwrap_or("");
    let aid = row.get("assembly_id").and_then(Value::as_str).unwrap_or("");
    if (role != "od_rough" && role != "od_finish") || !aid.starts_with("od_cat_") {
        return true;
    }
    let geom = nominal_tool_geometry(row);
    geom.get("cutting_polygon_zr_mm")
        .is_some_and(|v| !v.is_null())
}

// py: lathe_cam/procurable_tools.py::_catalogue_prices @ 626bed3c3604
pub fn _catalogue_prices(rows: &mut [JsonMap<String, Value>]) {
    let cat = catalogue();
    let rows_all: Vec<&JsonMap<String, Value>> = cat
        .get("rows")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();

    let mut prices: BTreeMap<(String, String, PyFloat), &JsonMap<String, Value>> = BTreeMap::new();
    let mut spots: BTreeMap<(PyFloat, PyFloat), &JsonMap<String, Value>> = BTreeMap::new();
    let mut centres: BTreeMap<PyFloat, &JsonMap<String, Value>> = BTreeMap::new();
    let mut reamers: BTreeMap<PyFloat, &JsonMap<String, Value>> = BTreeMap::new();

    for &r in &rows_all {
        let family = r.get("family").and_then(Value::as_str).unwrap_or("");
        let Some(params) = r.get("params").and_then(Value::as_object) else {
            continue;
        };
        if family == "twist_drill" {
            if let (Some(std_s), Some(mat_s), Some(d)) = (
                r.get("standard").and_then(Value::as_str),
                r.get("tool_material").and_then(Value::as_str),
                val_f64(params.get("diameter_mm")),
            ) {
                prices.insert((std_s.to_string(), mat_s.to_string(), round3(d)), r);
            }
        } else if family == "spot_drill" {
            if let (Some(d), Some(ang)) = (
                val_f64(params.get("diameter_mm")),
                val_f64(params.get("point_angle_deg")),
            ) {
                spots.insert((round3(d), PyFloat(ang)), r);
            }
        } else if family == "centre_drill"
            && params.get("form").and_then(Value::as_str) == Some("A")
        {
            if let Some(pd) = val_f64(params.get("pilot_diameter_mm")) {
                centres.insert(round3(pd), r);
            }
        } else if family == "reamer"
            && r.get("standard").and_then(Value::as_str) == Some("DIN 212")
            && params.get("tolerance").and_then(Value::as_str) == Some("H7")
        {
            if let Some(d) = val_f64(params.get("diameter_mm")) {
                reamers.insert(round3(d), r);
            }
        }
    }

    for row in rows.iter_mut() {
        if row.get("price_inr").is_some_and(|v| !v.is_null()) {
            continue;
        }
        let size = round3(val_f64(row.get("drill_dia_mm")).unwrap_or(0.0));
        let same = row
            .get("standard")
            .and_then(Value::as_str)
            .and_then(same_standard);
        let role = row.get("role").and_then(Value::as_str).unwrap_or("");
        let matched: Option<&&JsonMap<String, Value>> =
            if (role == "drill" || role == "pilot_drill") && same.is_some() {
                let sub = row
                    .get("substrate")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                prices.get(&(same.unwrap().to_string(), sub, size))
            } else if role == "center_drill"
                && row.get("tool_kind").and_then(Value::as_str) == Some("centre_drill")
            {
                centres.get(&size)
            } else if role == "center_drill" {
                val_f64(row.get("point_angle_deg")).and_then(|ang| spots.get(&(size, PyFloat(ang))))
            } else if role == "ream"
                && row.get("tolerance_class").and_then(Value::as_str) == Some("H7")
            {
                reamers.get(&size)
            } else {
                None
            };
        if let Some(&m) = matched {
            if let Some(p) = m.get("price_inr") {
                row.insert("price_inr".to_string(), p.clone());
            }
            if let Some(id) = m.get("id") {
                row.insert("catalogue_ids".to_string(), Value::Array(vec![id.clone()]));
            }
        }
    }
}

/// Emit standard R0.2 market-catalogue boring bar rows (`CCMT060202` / `DCMT070202`) by pairing
/// existing `bore_cat_*` bars with their real R0.2 turning inserts from `d2cnc_toolcat::catalogue()`.
fn _r02_boring_rows(market: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    let cat = catalogue();
    let Some(cat_rows) = cat.get("rows").and_then(Value::as_array) else {
        return Vec::new();
    };
    let mut bar_by_id: BTreeMap<&str, &JsonMap<String, Value>> = BTreeMap::new();
    let mut r02_by_seat: BTreeMap<&str, &JsonMap<String, Value>> = BTreeMap::new();
    for rv in cat_rows {
        let Some(r) = rv.as_object() else {
            continue;
        };
        let fam = r.get("family").and_then(Value::as_str).unwrap_or("");
        if fam == "boring_bar" {
            if let Some(id) = r.get("id").and_then(Value::as_str) {
                bar_by_id.insert(id, r);
            }
        } else if fam == "turning_insert" {
            let Some(p) = r.get("params").and_then(Value::as_object) else {
                continue;
            };
            if val_f64(p.get("corner_radius_mm")).is_none_or(|cr| (cr - 0.2).abs() > 1e-6) {
                continue;
            }
            let Some(seat) = p.get("insert_seat").and_then(Value::as_str) else {
                continue;
            };
            let is_p_only = r
                .get("material_groups")
                .and_then(Value::as_array)
                .is_some_and(|mg| mg.len() == 1 && mg[0].as_str() == Some("P"));
            if is_p_only || !r02_by_seat.contains_key(seat) {
                r02_by_seat.insert(seat, r);
            }
        }
    }
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    for row in market {
        if row.get("role").and_then(Value::as_str) != Some("bore") {
            continue;
        }
        let Some(aid) = row.get("assembly_id").and_then(Value::as_str) else {
            continue;
        };
        if !aid.starts_with("bore_cat_") || aid.ends_with("_r02") {
            continue;
        }
        let Some(bar_id) = row
            .get("catalogue_ids")
            .and_then(Value::as_array)
            .and_then(|a| a.first())
            .and_then(Value::as_str)
        else {
            continue;
        };
        let Some(bar) = bar_by_id.get(bar_id).copied() else {
            continue;
        };
        let Some(seat) = bar
            .get("params")
            .and_then(Value::as_object)
            .and_then(|p| p.get("insert_seat"))
            .and_then(Value::as_str)
        else {
            continue;
        };
        let Some(ins) = r02_by_seat.get(seat).copied() else {
            continue;
        };
        let Some(ins_id) = ins.get("id").and_then(Value::as_str) else {
            continue;
        };
        let Some(ins_code) = ins
            .get("params")
            .and_then(Value::as_object)
            .and_then(|p| p.get("insert_code"))
            .and_then(Value::as_str)
        else {
            continue;
        };
        let mut r02 = row.clone();
        r02.insert("assembly_id".to_string(), Value::String(format!("{aid}_r02")));
        r02.insert("insert_code".to_string(), Value::String(ins_code.to_string()));
        r02.insert("nose_radius_mm".to_string(), Value::from(0.2_f64));
        // Standard R0.2 boring inserts (CCMT060202 / DCMT070202) use a finishing chipbreaker
        // envelope (feed 0.05..0.2 mm/rev, max DOC 0.5 mm), matching `od_finish_vbmt_r02`.
        r02.insert("chipbreaker".to_string(), Value::String("finish".to_string()));
        r02.insert("maximum_doc".to_string(), Value::from(0.5_f64));
        r02.insert("maximum_feed".to_string(), Value::from(0.2_f64));
        r02.insert(
            "catalogue_ids".to_string(),
            Value::Array(vec![
                Value::String(bar_id.to_string()),
                Value::String(ins_id.to_string()),
            ]),
        );
        if let (Some(bp), Some(ip)) = (
            bar.get("price_inr").and_then(Value::as_i64),
            ins.get("price_inr").and_then(Value::as_i64),
        ) {
            r02.insert("price_inr".to_string(), Value::from(bp + ip));
        }
        out.push(r02);
    }
    out
}

// py: lathe_cam/procurable_tools.py::_market_rows @ e1abb358b6de
pub fn _market_rows(existing: &[Value]) -> &'static Vec<JsonMap<String, Value>> {
    static MARKET: OnceLock<Vec<JsonMap<String, Value>>> = OnceLock::new();
    MARKET.get_or_init(|| {
        let mut rows: Vec<JsonMap<String, Value>> = planner_rows(existing)
            .into_iter()
            .filter_map(|v| match v {
                Value::Object(m) if _plannable(&m) => Some(m),
                _ => None,
            })
            .collect();
        let r02 = _r02_boring_rows(&rows);
        rows.extend(r02);
        rows
    })
}

// py: lathe_cam/procurable_tools.py::rows_cache @ 6829d9bf2e03
pub fn rows_cache() -> RowsCacheGuard {
    let active = JOB_ROWS.with(|cell| {
        let mut borrow = cell.borrow_mut();
        if borrow.is_some() {
            false
        } else {
            *borrow = Some(Vec::new());
            true
        }
    });
    RowsCacheGuard { active }
}

fn lookup_or_build_entry(machine: &JsonMap<String, Value>) -> ScResult<Arc<RowsCacheEntry>> {
    const NULL: Value = Value::Null;
    let parts: [&Value; 7] = [
        machine.get("assemblies").unwrap_or(&NULL),
        machine.get("sockets").unwrap_or(&NULL),
        machine.get("tool_pool").unwrap_or(&NULL),
        machine.get("d2o_tip_directions").unwrap_or(&NULL),
        machine.get("tip_excluded_tools").unwrap_or(&NULL),
        machine
            .get("turret")
            .and_then(Value::as_object)
            .and_then(|t| t.get("tool_side"))
            .unwrap_or(&NULL),
        machine.get("layout").unwrap_or(&NULL),
    ];
    let hash = hash_parts(&parts);

    // 1. Fast per-job thread-local lookup (lock-free).
    let job_hit = JOB_ROWS.with(|cell| {
        cell.borrow()
            .as_ref()
            .and_then(|entries| {
                entries
                    .iter()
                    .find(|e| parts_match(e, hash, &parts))
                    .map(Arc::clone)
            })
    });
    if let Some(entry) = job_hit {
        return Ok(entry);
    }

    // 2. Process-wide bounded cache across jobs (handles default lathe preset and repeated shop setups).
    let static_cache = STATIC_ROWS.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(guard) = static_cache.lock() {
        if let Some(entry) = guard.iter().find(|e| parts_match(e, hash, &parts)) {
            let entry = Arc::clone(entry);
            drop(guard);
            JOB_ROWS.with(|cell| {
                if let Some(entries) = cell.borrow_mut().as_mut() {
                    entries.push(Arc::clone(&entry));
                }
            });
            return Ok(entry);
        }
    }

    let computed = Arc::new(_tool_rows(machine)?);
    let entry = RowsCacheEntry::new(hash, parts.map(Clone::clone), computed);
    JOB_ROWS.with(|cell| {
        if let Some(entries) = cell.borrow_mut().as_mut() {
            entries.push(Arc::clone(&entry));
        }
    });
    if let Ok(mut guard) = static_cache.lock() {
        if !guard.iter().any(|e| parts_match(e, hash, &parts)) {
            if guard.len() >= STATIC_ROWS_CACHE_CAP {
                guard.remove(0);
            }
            guard.push(Arc::clone(&entry));
        }
    }
    Ok(entry)
}

/// Shared `Arc`-backed lookup of the machine's prepared tool rows.
pub fn tool_rows_arc(
    machine: &JsonMap<String, Value>,
) -> ScResult<Arc<Vec<JsonMap<String, Value>>>> {
    Ok(Arc::clone(&lookup_or_build_entry(machine)?.rows))
}

/// Shared `Arc`-backed lookup of the machine's prepared tool rows indexed by `assembly_id`.
pub fn tool_rows_by_id_arc(
    machine: &JsonMap<String, Value>,
) -> ScResult<Arc<IndexMap<String, JsonMap<String, Value>>>> {
    Ok(lookup_or_build_entry(machine)?.by_id())
}

// py: lathe_cam/procurable_tools.py::tool_rows @ f1fcf98fade3
pub fn tool_rows(machine: &JsonMap<String, Value>) -> ScResult<Vec<JsonMap<String, Value>>> {
    Ok((*tool_rows_arc(machine)?).clone())
}

// py: lathe_cam/procurable_tools.py::_tool_rows @ bb1d6597df6e
pub fn _tool_rows(machine: &JsonMap<String, Value>) -> ScResult<Vec<JsonMap<String, Value>>> {
    let sockets = machine.get("sockets").and_then(Value::as_object);
    let mut stocked: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(assemblies) = machine.get("assemblies").and_then(Value::as_array) {
        for r_val in assemblies {
            if let Some(row) = r_val.as_object() {
                stocked.push(prepare_drill_row(row, sockets)?);
            }
        }
    }
    let ids: HashSet<String> = stocked
        .iter()
        .filter_map(|r| {
            r.get("assembly_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    let cat = catalogue_rows_ref();
    let mut rows = Vec::with_capacity(stocked.len() + cat.len());
    rows.extend(stocked);
    for r in cat {
        let aid = r.get("assembly_id").and_then(Value::as_str).unwrap_or("");
        if !ids.contains(aid) {
            if sockets.is_none() {
                // `catalogue_rows_ref()` is already prepared with `prepare_drill_row(row, None)`.
                rows.push(r.clone());
            } else {
                rows.push(prepare_drill_row(r, sockets)?);
            }
        }
    }
    // The tip direction of each D2O station or spare (step-classifier#365): the program moves that imaginary tip.
    if let Some(tips) = machine.get("d2o_tip_directions").and_then(Value::as_object) {
        for r in &mut rows {
            if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
                if let Some(tip) = tips.get(aid) {
                    r.insert("d2o_tip_direction".to_string(), tip.clone());
                }
            }
        }
    }
    if let Some(side) = machine
        .get("turret")
        .and_then(Value::as_object)
        .and_then(|t| t.get("tool_side"))
        .filter(|v| !v.is_null())
    {
        // tool_side_v1: the turret side of the machine names the tip direction of a holder hand.
        for r in &mut rows {
            r.insert("tool_side".to_string(), side.clone());
        }
    }
    if let Some(code) = machine
        .get("layout")
        .and_then(Value::as_object)
        .and_then(|l| l.get("values"))
        .and_then(Value::as_object)
        .and_then(|v| v.get("turning_spindle_direction"))
        .filter(|v| !v.is_null())
    {
        // machine_layout_v1: the spindle code of the inserts decides which hand turns toward the chuck.
        for r in &mut rows {
            r.insert("layout_code".to_string(), code.clone());
        }
    }
    // A tool whose D2O tip direction does not fit its role is not planned (d2o#1945).
    if let Some(excluded) = machine.get("tip_excluded_tools").and_then(Value::as_object) {
        rows.retain(|r| {
            r.get("assembly_id")
                .and_then(Value::as_str)
                .is_none_or(|aid| !excluded.contains_key(aid))
        });
    }
    let pool = machine.get("tool_pool").and_then(Value::as_object);
    Ok(apply_pool(rows, pool))
}
