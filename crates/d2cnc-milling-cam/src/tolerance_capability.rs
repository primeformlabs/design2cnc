//! Partial 1:1 Rust port of `backend/app/services/tolerance_capability.py`: the ISO 286-1 table and the fit pattern
//! that `tolerance_inspection` calls (`it_band_mm`, `FIT`), and the checker `check` on a plain-data
//! [`ToleranceTable`] with its helpers (the grinding tolerance recheck calls it through
//! `feature_tolerances::with_capabilities`). `load_tolerance_table` reads the database, so it is in the worker
//! (`d2o-workers/src/port_d/grinder_tolerance_recheck.rs`). The Admin validation (`clean_row`, `row_payload`, ...)
//! stays with the Admin routes (`d2o-tooling/src/tolerance.rs`). Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::sync::LazyLock;

/// `IT_SIZE_LIMITS_MM`
pub const IT_SIZE_LIMITS_MM: [f64; 13] = [3.0, 6.0, 10.0, 18.0, 30.0, 50.0, 80.0, 120.0, 180.0, 250.0, 315.0, 400.0, 500.0];
/// `IT_TABLE_UM`: (grade, µm for each size limit).
pub const IT_TABLE_UM: &[(i64, [f64; 13])] = &[
    (3, [2.0, 2.5, 2.5, 3.0, 4.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 13.0, 15.0]),
    (4, [3.0, 4.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0]),
    (5, [4.0, 5.0, 6.0, 8.0, 9.0, 11.0, 13.0, 15.0, 18.0, 20.0, 23.0, 25.0, 27.0]),
    (6, [6.0, 8.0, 9.0, 11.0, 13.0, 16.0, 19.0, 22.0, 25.0, 29.0, 32.0, 36.0, 40.0]),
    (7, [10.0, 12.0, 15.0, 18.0, 21.0, 25.0, 30.0, 35.0, 40.0, 46.0, 52.0, 57.0, 63.0]),
    (8, [14.0, 18.0, 22.0, 27.0, 33.0, 39.0, 46.0, 54.0, 63.0, 72.0, 81.0, 89.0, 97.0]),
    (9, [25.0, 30.0, 36.0, 43.0, 52.0, 62.0, 74.0, 87.0, 100.0, 115.0, 130.0, 140.0, 155.0]),
    (10, [40.0, 48.0, 58.0, 70.0, 84.0, 100.0, 120.0, 140.0, 160.0, 185.0, 210.0, 230.0, 250.0]),
    (11, [60.0, 75.0, 90.0, 110.0, 130.0, 160.0, 190.0, 220.0, 250.0, 290.0, 320.0, 360.0, 400.0]),
    (12, [100.0, 120.0, 150.0, 180.0, 210.0, 250.0, 300.0, 350.0, 400.0, 460.0, 520.0, 570.0, 630.0]),
    (13, [140.0, 180.0, 220.0, 270.0, 330.0, 390.0, 460.0, 540.0, 630.0, 720.0, 810.0, 890.0, 970.0]),
    (14, [250.0, 300.0, 360.0, 430.0, 520.0, 620.0, 740.0, 870.0, 1000.0, 1150.0, 1300.0, 1400.0, 1550.0]),
];
/// `FIT`
pub static FIT: LazyLock<regex::Regex> =
    LazyLock::new(|| regex::Regex::new(r"^\s*([A-Za-z]{1,2})\s*(\d{1,2})\s*$").unwrap());

// py: backend/app/services/tolerance_capability.py::it_band_mm @ 0fd297f60506
/// ISO 286-1 tolerance band of an IT grade at a nominal size (mm), or None outside the table.
pub fn it_band_mm(grade: i64, nominal_mm: f64) -> Option<f64> {
    // py-suspect-ok
    let values = IT_TABLE_UM.iter().find(|(key, _)| *key == grade).map(|(_, values)| values)?;
    if nominal_mm <= 0.0 {
        return None;
    }
    for (limit, value) in IT_SIZE_LIMITS_MM.iter().zip(values.iter()) {
        if nominal_mm <= *limit {
            return Some(value / 1000.0);
        }
    }
    None
}

// --- the checker (the grinding tolerance recheck, #828) ----------------------------------------------------------

/// `LASER, BENDING, TURNING, MILLING, SURFACE_GRINDING = TOLERANCE_PROCESSES` (`models.tolerance_capability`).
pub const LASER: &str = "laser_cutting";
pub const BENDING: &str = "bending";
pub const TURNING: &str = "cnc_turning";
pub const MILLING: &str = "cnc_milling";
pub const SURFACE_GRINDING: &str = "surface_grinding";
/// `TOLERANCE_PROCESSES`
pub const TOLERANCE_PROCESSES: &[&str] = &[LASER, BENDING, TURNING, MILLING, SURFACE_GRINDING];
/// `TOLERANCE_METHODS` (its index is `METHOD_RANK`).
pub const TOLERANCE_METHODS: &[&str] =
    &["standard", "finish_pass", "ream", "fine_bore", "first_piece_check", "outsource", "not_supported"];
/// `PROCESS_LABELS`
pub const PROCESS_LABELS: &[(&str, &str)] = &[
    (LASER, "Laser cutting"),
    (BENDING, "Bending"),
    (TURNING, "CNC turning"),
    (MILLING, "CNC milling"),
    (SURFACE_GRINDING, "Surface grinding"),
];
/// `MACHINE_TYPE_PROCESS`
pub const MACHINE_TYPE_PROCESS: &[(&str, &str)] = &[
    ("laser_cutter", LASER),
    ("press_brake", BENDING),
    ("cnc_lathe", TURNING),
    ("cnc_mill", MILLING),
    ("surface_grinder", SURFACE_GRINDING),
];
/// `GRINDER_PROCESSES`: a face that the mill (or the laser) cannot hold goes to a qualified surface grinder (#803).
pub const GRINDER_PROCESSES: &[&str] = &[MILLING, LASER];
/// `FEATURE_KINDS`: (kind, label, measure).
pub const FEATURE_KINDS: &[(&str, &str, &str)] = &[
    ("hole_diameter", "Hole / bore diameter", "size"),
    ("shaft_diameter", "Shaft / turned diameter", "size"),
    ("length_step", "Length / step", "size"),
    ("thread_internal", "Internal thread", "thread"),
    ("thread_external", "External thread", "thread"),
    ("flatness", "Flatness", "zone"),
    ("perpendicularity_parallelism", "Perpendicularity / parallelism", "zone"),
    ("position", "Position", "size"),
    ("runout_concentricity", "Runout / concentricity", "zone"),
    ("bend_angle", "Bend angle", "angle"),
    ("flange_length", "Flange length", "size"),
    ("laser_profile", "Laser profile", "size"),
    ("laser_hole", "Laser hole", "size"),
    ("surface_finish_ra", "Surface finish Ra", "ra"),
];
/// `METHOD_LABELS`
pub const METHOD_LABELS: &[(&str, &str)] = &[
    ("standard", "Standard"),
    ("finish_pass", "Finish pass"),
    ("ream", "Ream"),
    ("fine_bore", "Fine boring"),
    ("first_piece_check", "First-piece check"),
    ("outsource", "Outsource"),
    ("not_supported", "Not supported"),
];
/// `METHOD_STATUS`
pub const METHOD_STATUS: &[(&str, &str)] = &[
    ("standard", "supported"),
    ("finish_pass", "extra_operation"),
    ("ream", "extra_operation"),
    ("fine_bore", "extra_operation"),
    ("first_piece_check", "extra_operation"),
    ("outsource", "outsource"),
    ("not_supported", "not_supported"),
];
/// `STATUS_RANK`
pub const STATUS_RANK: &[(&str, i64)] =
    &[("supported", 0), ("extra_operation", 1), ("outsource", 2), ("not_supported", 3)];
/// `GAUGE_KINDS`
pub const GAUGE_KINDS: &[(&str, &str)] = &[
    ("outside_micrometer", "Outside micrometer"),
    ("bore_gauge", "Bore gauge"),
    ("thread_plug_gauge", "Thread plug gauge"),
    ("thread_ring_gauge", "Thread ring gauge"),
    ("taper_ring_gauge", "Taper ring gauge (blue test)"),
    ("taper_plug_gauge", "Taper plug gauge (blue test)"),
    ("ra_tester", "Surface roughness (Ra) tester"),
    ("surface_plate_indicator", "Surface plate and dial indicator"),
    ("dial_indicator", "Dial indicator (runout)"),
    ("angle_gauge", "Digital angle gauge"),
    ("height_gauge", "Height gauge"),
];
/// `COATING_SIZE_KINDS`: size features that a powder film changes (a hole gets smaller, a shaft and a length bigger).
pub const COATING_SIZE_KINDS: &[&str] =
    &["hole_diameter", "shaft_diameter", "length_step", "laser_hole", "laser_profile", "flange_length"];
/// `THREAD_KINDS`
pub const THREAD_KINDS: &[&str] = &["thread_internal", "thread_external"];
/// `PRECISION_BAND_MM`: tighter than ±0.05 mm, a caliper is not enough.
pub const PRECISION_BAND_MM: f64 = 0.1;
/// `EPSILON`
pub const EPSILON: f64 = 1e-9;
/// `GRINDER_KINDS`
pub const GRINDER_KINDS: &[&str] = &["flatness", "perpendicularity_parallelism", "surface_finish_ra"];
/// `SEED_DATE` (the `recorded_on` of a grinder row with no machine update date).
pub const SEED_DATE: &str = "2026-10-12";
/// `powder_coating.DEFAULT_FILM_THICKNESS_UM`
pub const DEFAULT_FILM_THICKNESS_UM: f64 = 70.0;
/// `powder_coating.DEFAULT_FILM_THICKNESS_UM_BY_FINISH`
pub const DEFAULT_FILM_THICKNESS_UM_BY_FINISH: &[(&str, f64)] = &[
    ("smooth", 70.0),
    ("texture", 90.0),
    ("structure", 110.0),
    ("hammer tone", 90.0),
    ("metallic", 70.0),
    ("antique", 80.0),
];
/// `THREAD_CLASS`
pub static THREAD_CLASS: LazyLock<regex::Regex> =
    LazyLock::new(|| regex::Regex::new(r"^\s*(\d)\s*([A-Ha-h]{1,2})(\d[A-Ha-h]{1,2})?\s*$").unwrap());

/// The value of `key` in a (key, value) table.
fn lookup<T: Copy>(table: &[(&str, T)], key: &str) -> Option<T> {
    table.iter().find(|(name, _)| *name == key).map(|(_, value)| *value)
}

/// (label, measure) of a feature kind of `FEATURE_KINDS`.
pub fn feature_spec(kind: &str) -> Option<(&'static str, &'static str)> {
    FEATURE_KINDS.iter().find(|(name, _, _)| *name == kind).map(|(_, label, measure)| (*label, *measure))
}

fn method_rank(method: &str) -> i64 {
    TOLERANCE_METHODS.iter().position(|name| *name == method).map(|index| index as i64).unwrap_or(99)
}

fn status_rank(status: &str) -> ScResult<i64> {
    lookup(STATUS_RANK, status).ok_or_else(|| ScError::KeyError(py_repr(&json!(status))))
}

fn process_label(process: &str) -> ScResult<&'static str> {
    lookup(PROCESS_LABELS, process).ok_or_else(|| ScError::KeyError(py_repr(&json!(process))))
}

fn method_label(method: &str) -> ScResult<&'static str> {
    lookup(METHOD_LABELS, method).ok_or_else(|| ScError::KeyError(py_repr(&json!(method))))
}

/// `ToleranceInputError`: a tolerance that the checker refuses (shown to the person as is).
pub fn input_error(message: impl Into<String>) -> ScError {
    ScError::Custom { kind: "ToleranceInputError".into(), message: message.into() }
}

/// True for a `ToleranceInputError` (the `except ToleranceInputError` of the callers).
pub fn is_input_error(error: &ScError) -> bool {
    matches!(error, ScError::Custom { kind, .. } if kind == "ToleranceInputError")
}

/// The message of an error as Python `str(exc)` gives it.
pub fn error_text(error: &ScError) -> String {
    match error {
        ScError::Custom { message, .. } => message.clone(),
        ScError::ValueError(m) | ScError::TypeError(m) | ScError::KeyError(m) | ScError::Exception(m) => m.clone(),
        other => other.to_string(),
    }
}

/// `ToleranceTable`: the rows, the inspection equipment, the machines (lower-case id → {"id", "code", "name",
/// "process"}), the film thicknesses and the qualified surface grinders.
#[derive(Clone, Debug)]
pub struct ToleranceTable {
    pub rows: Vec<Value>,
    pub equipment: Vec<Value>,
    pub machines: IndexMap<String, Value>,
    pub film_um_by_finish: Vec<(String, f64)>,
    pub default_film_um: f64,
    pub grinders: Vec<Value>,
}

impl Default for ToleranceTable {
    fn default() -> Self {
        ToleranceTable {
            rows: Vec::new(),
            equipment: Vec::new(),
            machines: IndexMap::new(),
            film_um_by_finish: DEFAULT_FILM_THICKNESS_UM_BY_FINISH.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
            default_film_um: DEFAULT_FILM_THICKNESS_UM,
            grinders: Vec::new(),
        }
    }
}

impl ToleranceTable {
    // py: backend/app/services/tolerance_capability.py::ToleranceTable.add_grinder @ da1d7a323c80
    /// A surface grinder and its tolerance rows from its machine data (none with a profile error).
    /// `recorded_on`: Python keyword-only, default None (then `SEED_DATE`).
    pub fn add_grinder(&mut self, record: &Value, recorded_on: Option<&Value>) -> ScResult<()> {
        // py-suspect-ok
        if truthy(get(record, "errors")) {
            return Ok(());
        }
        self.grinders.push(record.clone());
        let id = py_str(get(record, "id"));
        self.machines.entry(id.to_lowercase()).or_insert_with(|| {
            json!({"id": id, "code": get(record, "code"), "name": get(record, "name"), "process": SURFACE_GRINDING})
        });
        let seed = json!(SEED_DATE);
        let recorded = match recorded_on {
            Some(value) if truthy(value) => value,
            _ => &seed,
        };
        self.rows.extend(crate::hooks::grinding_capability_rows(record, Some(recorded))?);
        Ok(())
    }
}

/// `Requirement`
#[derive(Clone, Debug, Default)]
pub struct Requirement {
    pub feature_kind: String,
    pub measure: String,
    pub text: String,
    pub nominal_mm: Option<f64>,
    /// Total band of a size (2 × ±value, upper - lower, or a zone).
    pub band_mm: Option<f64>,
    pub it_grade: Option<i64>,
    pub fit: Option<String>,
    pub zone_mm: Option<f64>,
    pub thread_class: Option<String>,
    pub thread_grade: Option<i64>,
    pub angle_deg: Option<f64>,
    pub ra_um: Option<f64>,
    pub setups: i64,
}

impl Requirement {
    // py: backend/app/services/tolerance_capability.py::Requirement.size_band @ 07ef19fc0b34
    pub fn size_band(&self) -> Option<f64> {
        // py-suspect-ok
        if self.band_mm.is_some() {
            return self.band_mm;
        }
        match (self.it_grade, self.nominal_mm) {
            (Some(grade), Some(nominal)) => it_band_mm(grade, nominal),
            _ => None,
        }
    }
}

// py: backend/app/services/tolerance_capability.py::_number @ fcfbea108fc0
pub fn _number(value: &Value, what: &str, positive: bool) -> ScResult<Option<f64>> {
    if value.is_null() || value.as_str() == Some("") {
        return Ok(None);
    }
    if value.is_boolean() {
        return Err(input_error(format!("{what} must be a number.")));
    }
    let number = py_float(value).map_err(|_| input_error(format!("{what} must be a number.")))?;
    if !number.is_finite() || (positive && number <= 0.0) {
        return Err(input_error(format!("{what} must be above zero.")));
    }
    Ok(Some(number))
}

// py: backend/app/services/tolerance_capability.py::_fmt @ f8417d383f6c
pub fn _fmt(value: f64) -> String {
    // py-suspect-ok
    fmt_g(value)
}

// py: backend/app/services/tolerance_capability.py::_signed_um @ 5efe6f37f539
/// A deviation in mm as signed µm text: 0.015 -> "+15", 0 -> "0".
pub fn _signed_um(value_mm: f64) -> String {
    let value = py_round(value_mm * 1000.0, 3);
    if value != 0.0 {
        sc_py::py_format("+g", value).unwrap_or_else(|_| py_float_repr(value))
    } else {
        "0".to_string()
    }
}

// py: backend/app/services/tolerance_capability.py::_um @ f0c6494db7dd
/// A length in mm as µm text without float noise: 0.02 -> "20".
pub fn _um(value_mm: f64) -> String {
    // py-suspect-ok
    fmt_g(py_round(value_mm * 1000.0, 3))
}

/// `float(row[key])` of a number column, None for a missing value.
fn row_number(row: &Value, key: &str) -> Option<f64> {
    let value = get(row, key);
    if value.is_null() {
        None
    } else {
        py_float(value).ok()
    }
}

// py: backend/app/services/tolerance_capability.py::value_text @ 4a1d2538e6c6
pub fn value_text(row: &Value) -> Option<String> {
    let unit = get(row, "value_unit");
    if get_str(row, "method") == Some("not_supported") || unit.is_null() {
        return None;
    }
    if unit.as_str() == Some("thread_class") {
        let text = get(row, "value_text");
        return Some(if truthy(text) { py_str(text) } else { String::new() });
    }
    let number = row_number(row, "value_number")?;
    match unit.as_str()? {
        "plus_minus_mm" => Some(format!("±{} µm", _um(number))),
        "zone_mm" => Some(format!("{} µm", _um(number))),
        "it_grade" => Some(format!("IT{}", sc_py::py_int(number).unwrap_or(0))),
        "angle_deg" => Some(format!("±{}°", _fmt(number))),
        "ra_um" => Some(format!("Ra {} µm", _fmt(number))),
        _ => None,
    }
}

// py: backend/app/services/tolerance_capability.py::ra_text @ c726c3303d46
pub fn ra_text(row: &Value) -> Option<String> {
    match (row_number(row, "ra_min_um"), row_number(row, "ra_max_um")) {
        (None, None) => None,
        (None, Some(high)) => Some(format!("Ra {} µm", _fmt(high))),
        (Some(low), None) => Some(format!("Ra from {} µm", _fmt(low))),
        (Some(low), Some(high)) => Some(format!("Ra {}-{} µm", _fmt(low), _fmt(high))),
    }
}

// py: backend/app/services/tolerance_capability.py::_thread_grade @ e43c8cbcd624
pub fn _thread_grade(text: &Value) -> ScResult<i64> {
    let source = if truthy(text) { py_str(text) } else { String::new() };
    let captures = THREAD_CLASS
        .captures(&source)
        .ok_or_else(|| input_error(format!("{} is not a thread class (for example 6H or 6g).", py_repr(text))))?;
    captures[1].parse::<i64>().map_err(|error| input_error(error.to_string()))
}

// py: backend/app/services/tolerance_capability.py::tolerance_process @ 52b8d29ec2ae
/// The tolerance process of a machine: its type, else its CNC configuration or capability list.
pub fn tolerance_process(machine: &Value) -> Option<String> {
    let machine_type = get(machine, "machine_type");
    let machine_type = if truthy(machine_type) { py_str(machine_type) } else { String::new() };
    if let Some(process) = lookup(MACHINE_TYPE_PROCESS, &machine_type) {
        return Some(process.to_string());
    }
    let cnc = crate::machine_process_kind::cnc_machine_process(machine);
    if matches!(cnc.as_deref(), Some(TURNING) | Some(MILLING)) {
        return cnc;
    }
    for capability in items_if_list(get(machine, "process_capabilities")) {
        if let Some(text) = capability.as_str() {
            if TOLERANCE_PROCESSES.contains(&text) {
                return Some(text.to_string());
            }
        }
    }
    None
}

// py: backend/app/services/tolerance_capability.py::parse_requirement @ 831378164aa8
/// Read one feature tolerance. Keys: `nominal_mm`; a size as `plus_minus_mm`, `upper_mm` + `lower_mm`, `it_grade`
/// or `fit` ("H7", "h6"); `zone_mm`; `thread_class` ("6H"); `angle_deg` (±); `ra_um`; `setups`.
pub fn parse_requirement(feature_kind: &str, tolerance: &Value) -> ScResult<Requirement> {
    let Some((_, measure)) = feature_spec(feature_kind) else {
        return Err(input_error(format!("Unknown feature kind: {feature_kind}.")));
    };
    let empty = json!({});
    let data = if is_dict(tolerance) { tolerance } else { &empty };
    let mut req =
        Requirement { feature_kind: feature_kind.to_string(), measure: measure.to_string(), setups: 1, ..Default::default() };
    req.nominal_mm = _number(get(data, "nominal_mm"), "The nominal size", true)?;
    let setups = get(data, "setups");
    if !(setups.is_null() || setups.as_str() == Some("")) {
        let value = py_int_of(setups).map_err(|_| input_error("Setups must be a whole number."))?;
        req.setups = value.max(1);
    }
    let ra = _number(get(data, "ra_um"), "Ra", true)?;
    if measure == "ra" {
        let Some(ra) = ra else {
            return Err(input_error("Give the surface finish as Ra in µm."));
        };
        req.ra_um = Some(ra);
        req.text = format!("Ra {} µm", _fmt(ra));
        return Ok(req);
    }
    req.ra_um = ra;
    if measure == "thread" {
        if !truthy(get(data, "thread_class")) {
            return Err(input_error("Give the thread class (for example 6H or 6g)."));
        }
        let class = py_str(get(data, "thread_class")).trim().to_string();
        req.thread_grade = Some(_thread_grade(&json!(class))?);
        req.text = class.clone()
            + &match req.nominal_mm {
                Some(nominal) if nominal != 0.0 => format!(" (M{})", _fmt(nominal)),
                _ => String::new(),
            };
        req.thread_class = Some(class);
        return Ok(req);
    }
    if measure == "angle" {
        let Some(angle) = _number(get(data, "angle_deg"), "The angle tolerance", true)? else {
            return Err(input_error("Give the angle tolerance as ± degrees."));
        };
        req.angle_deg = Some(angle);
        req.text = format!("±{}°", _fmt(angle));
        return Ok(req);
    }
    if measure == "zone" {
        let Some(zone) = _number(get(data, "zone_mm"), "The tolerance zone", true)? else {
            return Err(input_error("Give the tolerance zone in mm."));
        };
        req.zone_mm = Some(zone);
        req.band_mm = Some(zone);
        req.text = format!("{} µm", _um(zone))
            + &if req.setups > 1 { format!(" over {} setups", req.setups) } else { String::new() };
        return Ok(req);
    }
    // size
    let plus_minus = _number(get(data, "plus_minus_mm"), "The ± tolerance", true)?;
    let upper = _number(get(data, "upper_mm"), "The upper deviation", false)?;
    let lower = _number(get(data, "lower_mm"), "The lower deviation", false)?;
    let zone = _number(get(data, "zone_mm"), "The tolerance zone", true)?;
    if truthy(get(data, "fit")) {
        let fit = py_str(get(data, "fit"));
        let captures = FIT
            .captures(&fit)
            .ok_or_else(|| input_error(format!("{} is not a fit (for example H7 or h6).", py_repr(get(data, "fit")))))?;
        req.fit = Some(format!("{}{}", &captures[1], &captures[2]));
        req.it_grade = Some(captures[2].parse::<i64>().map_err(|error| input_error(error.to_string()))?);
    } else if !(get(data, "it_grade").is_null() || get(data, "it_grade").as_str() == Some("")) {
        req.it_grade =
            Some(py_int_of(get(data, "it_grade")).map_err(|_| input_error("The IT grade must be a whole number."))?);
    }
    if let Some(grade) = req.it_grade {
        if !IT_TABLE_UM.iter().any(|(key, _)| *key == grade) {
            return Err(input_error(format!("IT{grade} is outside the table (IT3 to IT14).")));
        }
    }
    if let Some(plus_minus) = plus_minus {
        req.band_mm = Some(2.0 * plus_minus);
        req.text = format!("±{} µm", _um(plus_minus));
    } else if upper.is_some() || lower.is_some() {
        let (Some(upper), Some(lower)) = (upper, lower) else {
            return Err(input_error("Give an upper deviation above the lower deviation."));
        };
        if upper <= lower {
            return Err(input_error("Give an upper deviation above the lower deviation."));
        }
        req.band_mm = Some(upper - lower);
        req.text = format!("{}/{} µm", _signed_um(upper), _signed_um(lower));
    } else if let Some(zone) = zone {
        req.zone_mm = Some(zone);
        req.band_mm = Some(zone);
        req.text = format!("{} µm zone", _um(zone));
    } else if let Some(grade) = req.it_grade {
        req.text = req.fit.clone().unwrap_or_else(|| format!("IT{grade}"));
        if let Some(band) = req.size_band() {
            // A band exists only with a nominal size.
            let nominal = req.nominal_mm.unwrap_or_default();
            req.text += &format!(" (Ø{}: {} µm)", _fmt(nominal), _fmt(py_round(band * 1000.0, 1)));
        }
    } else {
        return Err(input_error("Give the tolerance as ± mm, upper and lower deviations, an IT grade or a fit."));
    }
    if let Some(nominal) = req.nominal_mm {
        if req.it_grade.is_none() && matches!(feature_kind, "hole_diameter" | "shaft_diameter" | "laser_hole") {
            req.text = format!("Ø{} {}", _fmt(nominal), req.text);
        }
    }
    Ok(req)
}

// py: backend/app/services/tolerance_capability.py::_row_band_mm @ 1d44bd731f14
pub fn _row_band_mm(row: &Value, nominal: Option<f64>) -> ScResult<Option<f64>> {
    let Some(value) = row_number(row, "value_number") else {
        return Ok(None);
    };
    Ok(match get_str(row, "value_unit") {
        Some("plus_minus_mm") => Some(2.0 * value),
        Some("zone_mm") => Some(value),
        Some("it_grade") => match nominal {
            Some(nominal) => it_band_mm(sc_py::py_int(value)?, nominal),
            None => None,
        },
        _ => None,
    })
}

// py: backend/app/services/tolerance_capability.py::row_holds @ 8b4229f71048
/// True when the row's achievable value is as tight as the requirement, or tighter.
pub fn row_holds(row: &Value, req: &Requirement) -> ScResult<bool> {
    if get_str(row, "method") == Some("not_supported") {
        return Ok(false);
    }
    let unit = get_str(row, "value_unit");
    let value = row_number(row, "value_number");
    match req.measure.as_str() {
        "ra" => return Ok(unit == Some("ra_um") && value.is_some_and(|v| v <= req.ra_um.unwrap_or(f64::NAN) + EPSILON)),
        "angle" => {
            return Ok(unit == Some("angle_deg") && value.is_some_and(|v| v <= req.angle_deg.unwrap_or(f64::NAN) + EPSILON))
        }
        "thread" => {
            return Ok(unit == Some("thread_class")
                && _thread_grade(get(row, "value_text"))? <= req.thread_grade.unwrap_or(i64::MIN))
        }
        _ => {}
    }
    if unit == Some("it_grade") && req.it_grade.is_some() && req.band_mm.is_none() {
        let value = value.ok_or_else(|| {
            ScError::type_error("int() argument must be a string, a bytes-like object or a real number, not 'NoneType'")
        })?;
        return Ok(sc_py::py_int(value)? <= req.it_grade.unwrap_or_default());
    }
    let needed = req.size_band();
    let achievable = _row_band_mm(row, req.nominal_mm)?;
    match (needed, achievable) {
        (Some(needed), Some(achievable)) => Ok(achievable <= needed + EPSILON),
        _ => Err(input_error("Give the nominal size: an IT grade and a ± tolerance can only be compared at a size.")),
    }
}

// py: backend/app/services/tolerance_capability.py::_in_band @ 4613458f360a
pub fn _in_band(row: &Value, thickness: Option<f64>) -> bool {
    let (low, high) = (row_number(row, "thickness_min_mm"), row_number(row, "thickness_max_mm"));
    if low.is_none() && high.is_none() {
        return true;
    }
    let Some(thickness) = thickness else {
        return false;
    };
    low.is_none_or(|low| thickness > low + EPSILON) && high.is_none_or(|high| thickness <= high + EPSILON)
}

/// `row.get("is_active", True)` (truthiness).
fn row_active(row: &Value) -> bool {
    match as_dict(row).and_then(|map| map.get("is_active")) {
        Some(value) => truthy(value),
        None => true,
    }
}

// py: backend/app/services/tolerance_capability.py::effective_rows @ af57ddfa09d8
/// Process rows, with each machine row in place of the process row of the same method and band.
pub fn effective_rows(
    table: &ToleranceTable,
    process: &str,
    machine_id: Option<&str>,
    feature_kind: Option<&str>,
) -> Vec<Value> {
    let key = |row: &Value| -> [Value; 4] {
        [
            get(row, "feature_kind").clone(),
            get(row, "method").clone(),
            get(row, "thickness_min_mm").clone(),
            get(row, "thickness_max_mm").clone(),
        ]
    };
    let same = |a: &[Value; 4], b: &[Value; 4]| a.iter().zip(b.iter()).all(|(x, y)| py_eq(x, y));
    let active: Vec<&Value> = table
        .rows
        .iter()
        .filter(|row| {
            row_active(row)
                && get_str(row, "process") == Some(process)
                && feature_kind.is_none_or(|kind| get_str(row, "feature_kind") == Some(kind))
        })
        .collect();
    let machine_key = machine_id.filter(|id| !id.is_empty()).map(str::to_lowercase);
    let own: Vec<&Value> = active
        .iter()
        .copied()
        .filter(|row| {
            machine_key.as_ref().is_some_and(|wanted| {
                let id = get(row, "machine_id");
                let id = if truthy(id) { py_str(id) } else { String::new() };
                id.to_lowercase() == *wanted
            })
        })
        .collect();
    let replaced: Vec<[Value; 4]> = own.iter().map(|row| key(row)).collect();
    let shared: Vec<&Value> = active
        .iter()
        .copied()
        .filter(|row| !truthy(get(row, "machine_id")) && !replaced.iter().any(|item| same(item, &key(row))))
        .collect();
    let mut result: Vec<Value> = own.into_iter().chain(shared).cloned().collect();
    result.sort_by(|a, b| {
        let ka = (py_str(get(a, "feature_kind")), method_rank(get_str(a, "method").unwrap_or("")));
        let kb = (py_str(get(b, "feature_kind")), method_rank(get_str(b, "method").unwrap_or("")));
        ka.cmp(&kb)
            .then_with(|| (-_sort_value(a)).total_cmp(&-_sort_value(b)))
            .then_with(|| py_str(get(a, "id")).cmp(&py_str(get(b, "id"))))
    });
    result
}

// py: backend/app/services/tolerance_capability.py::_sort_value @ 67eea6e0e54a
/// Looser first inside one method (a bigger value is looser; a thread grade too).
pub fn _sort_value(row: &Value) -> f64 {
    if get_str(row, "value_unit") == Some("thread_class") {
        return _thread_grade(get(row, "value_text")).map(|grade| grade as f64).unwrap_or(0.0);
    }
    let value = get(row, "value_number");
    if truthy(value) {
        py_float(value).unwrap_or(0.0)
    } else {
        0.0
    }
}

// py: backend/app/services/tolerance_capability.py::_material_thickness @ c56424c584fc
pub fn _material_thickness(material: &Value) -> ScResult<Option<f64>> {
    // py-suspect-ok
    if is_dict(material) {
        return _number(get(material, "thickness_mm"), "The thickness", true);
    }
    Ok(None)
}

// py: backend/app/services/tolerance_capability.py::_coating_film_um @ f7a4778d9e00
pub fn _coating_film_um(table: &ToleranceTable, coating: &Value) -> ScResult<Option<f64>> {
    match coating {
        Value::Null | Value::Bool(false) => Ok(None),
        Value::String(text) if text.is_empty() || text == "none" => Ok(None),
        Value::String(text) => Ok(if text.to_lowercase().starts_with("powder") { Some(table.default_film_um) } else { None }),
        Value::Object(_) => {
            let kind = get(coating, "kind");
            let kind = if truthy(kind) { kind } else { get(coating, "type") };
            let kind = if truthy(kind) { py_str(kind) } else { "powder_coating".to_string() }.to_lowercase();
            if !kind.starts_with("powder") {
                return Ok(None);
            }
            if let Some(explicit) = _number(get(coating, "film_thickness_um"), "The film thickness", true)? {
                return Ok(Some(explicit));
            }
            let finish = get(coating, "finish");
            let finish = if truthy(finish) { py_str(finish) } else { String::new() }.trim().to_lowercase();
            let film = table.film_um_by_finish.iter().find(|(key, _)| *key == finish).map(|(_, value)| *value);
            Ok(Some(match film {
                Some(value) if value != 0.0 => value,
                _ => table.default_film_um,
            }))
        }
        _ => Ok(None),
    }
}

// py: backend/app/services/tolerance_capability.py::_resolve_scope @ 3ee43eac444d
/// (process, machine id, machine record) of a check. `machine`: an id (str), a machine dict or None.
pub fn _resolve_scope(
    table: &ToleranceTable,
    process: Option<&str>,
    machine: &Value,
) -> ScResult<(String, Option<String>, Option<Value>)> {
    let mut machine_id: Option<String> = None;
    if is_dict(machine) {
        machine_id = if truthy(get(machine, "id")) { Some(py_str(get(machine, "id"))) } else { None };
    } else if truthy(machine) {
        machine_id = Some(py_str(machine));
    }
    let mut record = machine_id.as_ref().and_then(|id| table.machines.get(&id.to_lowercase()).cloned());
    if let (Some(id), None, true) = (&machine_id, &record, is_dict(machine)) {
        record = Some(json!({"id": id, "code": get(machine, "code"), "process": tolerance_process(machine)}));
    }
    let machine_process = record.as_ref().and_then(|value| get_str(value, "process").map(str::to_string));
    let process = match process {
        Some(process) => Some(process.to_string()),
        None => machine_process.clone(),
    };
    let Some(process) = process.filter(|value| TOLERANCE_PROCESSES.contains(&value.as_str())) else {
        let labels: Vec<&str> = PROCESS_LABELS.iter().map(|(_, label)| *label).collect();
        return Err(input_error(format!("Choose a process: {}.", labels.join(", "))));
    };
    if let Some(machine_process) = machine_process.filter(|value| !value.is_empty()) {
        if machine_process != process {
            let code = record.as_ref().map(|value| get(value, "code")).filter(|code| truthy(code));
            let name = code.map(py_str).unwrap_or_else(|| "This machine".to_string());
            return Err(input_error(format!("{name} is not a {} machine.", process_label(&process)?.to_lowercase())));
        }
    }
    Ok((process, machine_id, record))
}

// py: backend/app/services/tolerance_capability.py::_summary @ efe7b36015de
pub fn _summary(row: &Value) -> Value {
    let method = py_str(get(row, "method"));
    let label = lookup(METHOD_LABELS, &method).map(str::to_string).unwrap_or_else(|| method.clone());
    let id = get(row, "id");
    json!({
        "method": get(row, "method"), "method_label": label, "achievable": value_text(row),
        "operation": get(row, "operation"), "tooling_required": truthy(get(row, "tooling_required")),
        "basis": get(row, "basis"), "row_id": if id.is_null() { Value::Null } else { json!(py_str(id)) },
    })
}

/// Python `min(rows, key=_sort_value, default=None)`: the first row with the smallest value.
fn min_by_sort_value<'a>(rows: impl Iterator<Item = &'a Value>) -> Option<&'a Value> {
    let mut best: Option<(&Value, f64)> = None;
    for row in rows {
        let value = _sort_value(row);
        if best.is_none_or(|(_, current)| value < current) {
            best = Some((row, value));
        }
    }
    best.map(|(row, _)| row)
}

// py: backend/app/services/tolerance_capability.py::_ladder @ 21121a236136
/// The ladder of one process (and machine) for a requirement: the first row that holds it wins.
/// `ignore_setups`: Python keyword-only, default False.
pub fn _ladder(
    table: &ToleranceTable,
    process: &str,
    machine_id: Option<&str>,
    req: &Requirement,
    thickness: Option<f64>,
    ignore_setups: bool,
) -> ScResult<JsonMap<String, Value>> {
    let rows = effective_rows(table, process, machine_id, Some(&req.feature_kind));
    let banded: Vec<&Value> = rows.iter().filter(|row| _in_band(row, thickness)).collect();
    if !rows.is_empty() && banded.is_empty() && thickness.is_none() {
        return Err(input_error("Give the sheet thickness: these values depend on it."));
    }
    let mut usable: Vec<&Value> = Vec::new();
    for row in banded {
        let max_setups = get(get(row, "conditions"), "max_setups");
        let limit = if truthy(max_setups) { py_int_of(max_setups)? } else { 99 };
        if ignore_setups || req.setups <= limit {
            usable.push(row);
        }
    }
    let explicit_no = usable.iter().copied().find(|row| get_str(row, "method") == Some("not_supported"));
    let mut holding: Vec<&Value> = Vec::new();
    for row in &usable {
        if row_holds(row, req)? {
            holding.push(row);
        }
    }
    let (label, _) =
        feature_spec(&req.feature_kind).ok_or_else(|| ScError::KeyError(py_repr(&json!(req.feature_kind))))?;
    let label = label.to_lowercase();
    let place = process_label(process)?;
    let in_house = min_by_sort_value(
        usable.iter().copied().filter(|row| !matches!(get_str(row, "method"), Some("not_supported") | Some("outsource"))),
    );
    let best_in_house = in_house.and_then(value_text);
    let mut out = JsonMap::new();
    if let (Some(explicit_no), true) = (explicit_no, holding.is_empty()) {
        let note = get(explicit_no, "source_note");
        let note = if truthy(note) { format!(" {}", py_str(note)) } else { String::new() };
        out.insert("status".into(), json!("not_supported"));
        out.insert("method".into(), json!("not_supported"));
        out.insert("row".into(), explicit_no.clone());
        out.insert("alternatives".into(), json!([]));
        out.insert("best_in_house".into(), json!(best_in_house));
        out.insert("reasons".into(), json!([format!("{place} does not make a {label} to a tolerance.{note}")]));
        return Ok(out);
    }
    if holding.is_empty() {
        let tightest =
            min_by_sort_value(usable.iter().copied().filter(|row| get_str(row, "method") != Some("not_supported")));
        let reason = match tightest {
            None => {
                let at = match thickness {
                    Some(value) if value != 0.0 => format!(" at {} mm", _fmt(value)),
                    _ => String::new(),
                };
                format!(
                    "No {label} value is recorded for {}{at}. Admin records one in the tolerance table.",
                    place.to_lowercase()
                )
            }
            Some(row) => format!(
                "{} is tighter than the best recorded value for {}: {} ({}).",
                req.text,
                place.to_lowercase(),
                value_text(row).unwrap_or_else(|| "None".to_string()),
                method_label(get_str(row, "method").unwrap_or(""))?.to_lowercase()
            ),
        };
        out.insert("status".into(), json!("not_supported"));
        out.insert("method".into(), json!("not_supported"));
        out.insert("row".into(), Value::Null);
        out.insert("alternatives".into(), json!([]));
        out.insert("reasons".into(), json!([reason]));
        out.insert("best".into(), json!(tightest.and_then(value_text)));
        out.insert("best_in_house".into(), json!(best_in_house));
        return Ok(out);
    }
    let chosen = holding[0];
    let chosen_method = py_str(get(chosen, "method"));
    let mut seen: Vec<String> = Vec::new();
    let mut alternatives: Vec<Value> = Vec::new();
    for row in &holding[1..] {
        if get_str(row, "method") == Some(chosen_method.as_str()) {
            continue;
        }
        let item = _summary(row);
        let method = py_str(get(&item, "method"));
        if seen.contains(&method) {
            continue;
        }
        seen.push(method);
        alternatives.push(item);
    }
    let status =
        lookup(METHOD_STATUS, &chosen_method).ok_or_else(|| ScError::KeyError(py_repr(&json!(chosen_method))))?;
    let operation = get(chosen, "operation");
    let operation = if truthy(operation) { format!(" ({})", py_str(operation)) } else { String::new() };
    let reason = format!(
        "{place}: {} by {}{operation} holds {}.",
        value_text(chosen).unwrap_or_else(|| "None".to_string()),
        method_label(&chosen_method)?.to_lowercase(),
        req.text
    );
    out.insert("status".into(), json!(status));
    out.insert("method".into(), json!(chosen_method));
    out.insert("row".into(), chosen.clone());
    out.insert("alternatives".into(), Value::Array(alternatives));
    out.insert("reasons".into(), json!([reason]));
    out.insert("best_in_house".into(), json!(best_in_house));
    Ok(out)
}

// py: backend/app/services/tolerance_capability.py::default_gauge @ 3519cfe5b8af
/// The gauge kind that a person needs to inspect this requirement (None: a caliper or rule is enough).
pub fn default_gauge(feature_kind: &str, req: &Requirement) -> Option<&'static str> {
    match feature_kind {
        "thread_internal" => return Some("thread_plug_gauge"),
        "thread_external" => return Some("thread_ring_gauge"),
        "surface_finish_ra" => return req.ra_um.filter(|ra| *ra < 3.2 - EPSILON).map(|_| "ra_tester"),
        "flatness" | "perpendicularity_parallelism" => return Some("surface_plate_indicator"),
        "runout_concentricity" => return Some("dial_indicator"),
        "bend_angle" => return req.angle_deg.filter(|angle| *angle < 1.0 - EPSILON).map(|_| "angle_gauge"),
        _ => {}
    }
    let precise = match req.size_band() {
        Some(band) => band < PRECISION_BAND_MM - EPSILON,
        None => req.it_grade.is_some_and(|grade| grade <= 9),
    };
    if !precise {
        return None;
    }
    match feature_kind {
        "position" => Some("surface_plate_indicator"),
        "hole_diameter" | "laser_hole" => Some("bore_gauge"),
        "shaft_diameter" | "length_step" => Some("outside_micrometer"),
        "flange_length" | "laser_profile" => Some("height_gauge"),
        _ => None,
    }
}

// py: backend/app/services/tolerance_capability.py::_equipment_for @ 272a0d9fadff
pub fn _equipment_for<'a>(table: &'a ToleranceTable, kind: &str, nominal: Option<f64>) -> Option<&'a Value> {
    for item in &table.equipment {
        if !row_active(item) || get_str(item, "gauge_kind") != Some(kind) {
            continue;
        }
        let (low, high) = (row_number(item, "range_min_mm"), row_number(item, "range_max_mm"));
        if let Some(nominal) = nominal {
            if low.is_some_and(|low| nominal < low - EPSILON) || high.is_some_and(|high| nominal > high + EPSILON) {
                continue;
            }
        }
        return Some(item);
    }
    None
}

// py: backend/app/services/tolerance_capability.py::_inspection @ 96c9f62b017f
pub fn _inspection(table: &ToleranceTable, feature_kind: &str, req: &Requirement, row: &Value) -> Value {
    let own = get(row, "gauge_kind");
    let kind = if truthy(own) { Some(py_str(own)) } else { default_gauge(feature_kind, req).map(str::to_string) };
    let Some(kind) = kind else {
        return json!({"required": false, "gauge_kind": null, "gauge_label": null, "available": true, "equipment": null,
                      "note": "A caliper or a steel rule is enough."});
    };
    let item = _equipment_for(table, &kind, req.nominal_mm);
    let label = lookup(GAUGE_KINDS, &kind).map(str::to_string).unwrap_or_else(|| kind.replace('_', " "));
    let size = match req.nominal_mm {
        Some(nominal) if nominal != 0.0 => format!(" for {} mm", _fmt(nominal)),
        _ => String::new(),
    };
    let note = match item {
        Some(item) => format!("Inspect with: {}.", py_str(get(item, "name"))),
        None => format!("We have no {}{size}. Buy one, or inspect the part outside.", label.to_lowercase()),
    };
    json!({"required": item.is_none(), "gauge_kind": kind, "gauge_label": label, "available": item.is_some(),
           "equipment": item.map(|item| get(item, "name").clone()).unwrap_or(Value::Null), "note": note})
}

// py: backend/app/services/tolerance_capability.py::_coating_effect @ fad4d5073d9a
pub fn _coating_effect(
    table: &ToleranceTable,
    feature_kind: &str,
    req: &Requirement,
    coating: &Value,
) -> ScResult<Option<Value>> {
    let Some(film) = _coating_film_um(table, coating)? else {
        return Ok(None);
    };
    let change_mm = py_round(2.0 * film / 1000.0, 4);
    let (mask, why) = if THREAD_KINDS.contains(&feature_kind) {
        (true, "A thread does not fit with powder in it.".to_string())
    } else if feature_kind == "surface_finish_ra" {
        (true, "The powder covers the machined surface.".to_string())
    } else if COATING_SIZE_KINDS.contains(&feature_kind) {
        let band = req.size_band();
        if let Some(grade) = req.it_grade.filter(|grade| *grade <= 8) {
            let fit = req.fit.clone().unwrap_or_else(|| format!("IT{grade}"));
            (true, format!("A fit ({fit}) does not allow a {} µm film on each side.", _fmt(film)))
        } else if let Some(band) = band.filter(|band| change_mm > band / 2.0 + EPSILON) {
            (
                true,
                format!(
                    "The film changes the size by {} mm; that is more than half of the {} mm band.",
                    _fmt(change_mm),
                    _fmt(py_round(band, 4))
                ),
            )
        } else {
            (false, format!("The film ({} mm on the size) fits inside the tolerance.", _fmt(change_mm)))
        }
    } else {
        return Ok(Some(json!({"film_um": film, "size_change_mm": null, "masking_required": false, "action": "none",
                              "text": "The powder film does not change this feature."})));
    };
    let sign = if matches!(feature_kind, "hole_diameter" | "laser_hole") { -1.0 } else { 1.0 };
    let size_change = if COATING_SIZE_KINDS.contains(&feature_kind) { json!(sign * change_mm) } else { Value::Null };
    Ok(Some(json!({
        "film_um": film, "size_change_mm": size_change, "masking_required": mask,
        "action": if mask { "mask_or_machine_after_coating" } else { "none" },
        "text": if mask { format!("{why} Mask it before coating or machine it after coating.") } else { why },
    })))
}

// py: backend/app/services/tolerance_capability.py::_grinder_ladder @ 51d75b81b379
/// The first qualified surface grinder that holds the requirement (#803).
pub fn _grinder_ladder(table: &ToleranceTable, req: &Requirement, part: &Value) -> ScResult<JsonMap<String, Value>> {
    use crate::hooks::{grinding_holds_part as holds_part, grinding_price_values as price_values, GRIND_KIND_WORDS as KIND_WORDS};
    let word = KIND_WORDS.iter().find(|(kind, _)| *kind == req.feature_kind).map(|(_, word)| *word).unwrap_or("tolerance");
    let mut reasons: Vec<String> = Vec::new();
    // `best`: None, else {"text": ...} (a dict is true even when its text is None).
    let mut best: Option<Option<String>> = None;
    let code = |row: &Value| {
        let code = get(row, "code");
        if truthy(code) {
            py_str(code)
        } else {
            String::new()
        }
    };
    let mut grinders: Vec<&Value> = table.grinders.iter().collect();
    grinders.sort_by(|a, b| (code(a), py_str(get(a, "id"))).cmp(&(code(b), py_str(get(b, "id")))));
    for record in grinders {
        let (fits, why) = holds_part(record, part)?;
        if !fits {
            if let Some(why) = why.filter(|text| !text.is_empty()) {
                if !reasons.contains(&why) {
                    reasons.push(why);
                }
            }
            continue;
        }
        let id = py_str(get(record, "id"));
        let ladder = _ladder(table, SURFACE_GRINDING, Some(&id), req, None, false)?;
        let no_row = ladder.get("row").is_none_or(Value::is_null);
        if no_row || ladder.get("status").and_then(Value::as_str) == Some("not_supported") {
            if best.is_none() {
                best = Some(ladder.get("best").and_then(Value::as_str).map(str::to_string));
            }
            continue;
        }
        let grinder =
            json!({"machine_id": get(record, "id"), "machine_code": get(record, "code"), "values": price_values(record)});
        let row = ladder.get("row").cloned().unwrap_or(Value::Null);
        let mut out = ladder;
        out.insert("machine_id".into(), get(record, "id").clone());
        out.insert("grinder".into(), grinder);
        out.insert(
            "reasons".into(),
            json!([format!("Surface grinding holds this {word}: {}.", value_text(&row).unwrap_or_else(|| "None".into()))]),
        );
        return Ok(out);
    }
    if best.is_some() && reasons.is_empty() {
        reasons.push(match best.clone().flatten().filter(|text| !text.is_empty()) {
            Some(text) => format!("Surface grinding does not hold {} either (best {text}).", req.text),
            None => format!("Surface grinding does not hold {} either.", req.text),
        });
    }
    let mut out = JsonMap::new();
    out.insert("row".into(), Value::Null);
    out.insert("machine_id".into(), Value::Null);
    out.insert("grinder".into(), Value::Null);
    out.insert("reasons".into(), json!(reasons));
    out.insert("best".into(), json!(best.flatten()));
    Ok(out)
}

// py: backend/app/services/tolerance_capability.py::_worse @ e17d31ed726f
pub fn _worse(first: &str, second: &str) -> ScResult<String> {
    // py-suspect-ok
    Ok(if status_rank(first)? >= status_rank(second)? { first.to_string() } else { second.to_string() })
}

fn reasons_of(map: &JsonMap<String, Value>) -> Vec<Value> {
    map.get("reasons").and_then(Value::as_array).cloned().unwrap_or_default()
}

fn status_of(map: &JsonMap<String, Value>) -> String {
    map.get("status").and_then(Value::as_str).unwrap_or("").to_string()
}

// py: backend/app/services/tolerance_capability.py::check @ 140c5383f6c2
/// Can D2O hold this feature tolerance, how, and what does it need? `machine`: a machine id (str), a machine dict
/// or None (`Value::Null`); `material` and `coating`: Python default None.
pub fn check(
    process: Option<&str>,
    machine: &Value,
    feature_kind: &str,
    tolerance: &Value,
    material: &Value,
    coating: &Value,
    table: &ToleranceTable,
) -> ScResult<Value> {
    let (process, machine_id, record) = _resolve_scope(table, process, machine)?;
    let process = process.as_str();
    let machine_id = machine_id.as_deref();
    let feature_kind = if process == LASER && feature_kind == "hole_diameter" { "laser_hole" } else { feature_kind };
    if feature_spec(feature_kind).is_none() {
        return Err(input_error(format!("Unknown feature kind: {feature_kind}.")));
    }
    let req = parse_requirement(feature_kind, tolerance)?;
    let thickness = _material_thickness(material)?;
    let mut flags: Vec<&str> = Vec::new();
    let mut extra_process: Option<&str> = None;
    let mut result = _ladder(table, process, machine_id, &req, thickness, false)?;
    let mut reasons: Vec<Value> = reasons_of(&result);
    let mut row: Value = result.get("row").cloned().unwrap_or(Value::Null);

    if feature_kind == "laser_hole" {
        let mut factor = 0.0_f64;
        let mut first = true;
        for r in effective_rows(table, LASER, machine_id, Some("laser_hole")) {
            if !_in_band(&r, thickness) {
                continue;
            }
            let value = get(get(&r, "conditions"), "min_diameter_over_thickness");
            let value = if truthy(value) { py_float(value)? } else { 0.0 };
            if first || value > factor {
                factor = value;
                first = false;
            }
        }
        let too_small = factor != 0.0
            && thickness.is_some_and(|t| t != 0.0)
            && req.nominal_mm.is_some_and(|nominal| nominal < factor * thickness.unwrap_or_default() - EPSILON);
        if too_small || status_of(&result) == "not_supported" {
            if too_small {
                reasons = vec![json!(format!(
                    "The laser cannot cut Ø{} in {} mm sheet: a laser hole is at least {} × the thickness.",
                    _fmt(req.nominal_mm.unwrap_or_default()),
                    _fmt(thickness.unwrap_or_default()),
                    _fmt(factor)
                ))];
            }
            let milling_req = parse_requirement("hole_diameter", tolerance)?;
            let milled = _ladder(table, MILLING, None, &milling_req, None, false)?;
            let first_reason = reasons_of(&milled).first().map(py_str).unwrap_or_default();
            reasons.push(json!(format!(
                "Leave the hole out of the laser cutting plan (or cut a pilot hole), then make it on the VMC. {first_reason}"
            )));
            row = milled.get("row").cloned().unwrap_or(Value::Null);
            extra_process = Some(MILLING);
            let status = status_of(&milled);
            let status = if matches!(status.as_str(), "outsource" | "not_supported") { status } else { "extra_operation".into() };
            result = milled;
            result.insert("status".into(), json!(status));
        }
    }

    if feature_kind == "runout_concentricity" && req.setups > 1 {
        let one_setup = _ladder(table, process, machine_id, &req, thickness, true)?;
        if one_setup.get("row").is_some_and(|value| !value.is_null()) {
            row = one_setup.get("row").cloned().unwrap_or(Value::Null);
            let status = _worse(&status_of(&one_setup), "extra_operation")?;
            let method = one_setup.get("method").and_then(Value::as_str).unwrap_or("").to_string();
            let method =
                if method_rank(&method) >= method_rank("first_piece_check") { method } else { "first_piece_check".into() };
            result = one_setup.clone();
            result.insert("status".into(), json!(status));
            result.insert("method".into(), json!(method));
        }
        let mut next = vec![json!(format!(
            "Runout over {} setups depends on the re-clamping. An engineer reviews it.",
            req.setups
        ))];
        next.extend(reasons_of(&one_setup));
        reasons = next;
        flags.push("review_two_setups");
    }

    let mut extra_machine_id: Option<Value> = None;
    let mut grinder = Value::Null;
    let status_now = status_of(&result);
    if GRINDER_KINDS.contains(&feature_kind)
        && GRINDER_PROCESSES.contains(&process)
        && matches!(status_now.as_str(), "outsource" | "not_supported")
        && is_dict(material)
        && truthy(get(material, "grindable"))
    {
        let ground = _grinder_ladder(table, &req, material)?;
        let ground_row = ground.get("row").cloned().unwrap_or(Value::Null);
        if !ground_row.is_null() {
            let best_own = result.get("best_in_house").filter(|value| truthy(value)).map(py_str);
            reasons = vec![json!(match best_own {
                Some(best) => format!("{} holds {best} at best.", process_label(process)?),
                None => format!("{} does not hold {}.", process_label(process)?, req.text),
            })];
        }
        reasons.extend(reasons_of(&ground));
        if !ground_row.is_null() {
            // The in-house grinder holds it (#803): an extra step after milling, priced, no review.
            row = ground_row.clone();
            extra_process = Some(SURFACE_GRINDING);
            extra_machine_id = ground.get("machine_id").cloned();
            grinder = ground.get("grinder").cloned().unwrap_or(Value::Null);
            let method = get(&ground_row, "method").clone();
            result = ground;
            result.insert("status".into(), json!("extra_operation"));
            result.insert("method".into(), method);
        } else if ground.get("best").is_some_and(truthy) && status_now == "not_supported" {
            // The tightest value of D2O's own machines is the grinder's.
            let best = ground.get("best").cloned().unwrap_or(Value::Null);
            result.insert("best".into(), best.clone());
            result.insert("best_in_house".into(), best);
        }
    }

    let mut status = status_of(&result);
    let mut method = result.get("method").cloned().unwrap_or(Value::Null);
    if req.ra_um.is_some() && req.measure != "ra" && status != "not_supported" {
        let ra_req = parse_requirement("surface_finish_ra", &json!({"ra_um": req.ra_um}))?;
        let ra_machine: Option<String> = if extra_process == Some(SURFACE_GRINDING) {
            extra_machine_id.as_ref().filter(|value| truthy(value)).map(py_str)
        } else if extra_process.is_some() {
            None
        } else {
            machine_id.map(str::to_string)
        };
        let ra_result =
            _ladder(table, extra_process.unwrap_or(process), ra_machine.as_deref(), &ra_req, thickness, false)?;
        reasons.extend(reasons_of(&ra_result));
        let ra_status = status_of(&ra_result);
        if status_rank(&ra_status)? > status_rank(&status)? {
            status = ra_status;
            method = ra_result.get("method").cloned().unwrap_or(Value::Null);
        }
    }

    let coating_effect = _coating_effect(table, feature_kind, &req, coating)?;
    if let Some(effect) = &coating_effect {
        if truthy(get(effect, "masking_required")) {
            flags.push("masking_required");
            reasons.push(get(effect, "text").clone());
            if status == "supported" {
                status = "extra_operation".to_string();
            }
        } else {
            reasons.push(get(effect, "text").clone());
        }
    }

    let tooling_required = truthy(get(&row, "tooling_required"));
    if tooling_required {
        flags.push("tooling_required");
        let note = get(&row, "tooling_note");
        let note = if truthy(note) { py_str(note) } else { "the tool is not confirmed".to_string() };
        reasons.push(json!(format!("Tooling required: {note}.")));
    }
    let inspection = if status != "not_supported" {
        _inspection(table, feature_kind, &req, &row)
    } else {
        json!({"required": false, "gauge_kind": null, "gauge_label": null, "available": null, "equipment": null, "note": null})
    };
    if truthy(get(&inspection, "required")) {
        flags.push("inspection_required");
        reasons.push(get(&inspection, "note").clone());
    }
    if extra_process.is_some() {
        flags.push("extra_process");
    }
    let review = matches!(status.as_str(), "outsource" | "not_supported") || flags.contains(&"review_two_setups");
    if review {
        flags.push("review_required");
    }
    let method_text = py_str(&method);
    let method_label_value = lookup(METHOD_LABELS, &method_text).map(|label| json!(label)).unwrap_or_else(|| method.clone());
    // `if row`: an empty dict is false as None is.
    let has_row = truthy(&row);
    let id = get(&row, "id");
    Ok(json!({
        "status": status,
        "method": method,
        "method_label": method_label_value,
        "process": process,
        "machine_id": machine_id,
        "machine_code": record.as_ref().map(|value| get(value, "code").clone()).unwrap_or(Value::Null),
        "feature_kind": feature_kind,
        "required": req.text,
        "achievable": if has_row { json!(value_text(&row)) } else { Value::Null },
        // Not supported: the tightest recorded value of the process, for the customer text (#207).
        "best_achievable": result.get("best").cloned().unwrap_or(Value::Null),
        // Not supported or outsource: the tightest value of D2O's own machines (#208 item L).
        "best_in_house": if matches!(status.as_str(), "not_supported" | "outsource") {
            result.get("best_in_house").cloned().unwrap_or(Value::Null)
        } else {
            Value::Null
        },
        "operation": get(&row, "operation"),
        "extra_process": extra_process,
        // The grinder of a surface grinding step and the machine values that its price uses (#803).
        "grinder": grinder,
        "ra": if has_row { json!(ra_text(&row)) } else { Value::Null },
        "tooling_required": tooling_required,
        "tooling_note": if tooling_required { get(&row, "tooling_note").clone() } else { Value::Null },
        "alternatives": result.get("alternatives").filter(|value| truthy(value)).cloned().unwrap_or_else(|| json!([])),
        "coating": coating_effect,
        "inspection": inspection,
        "basis": get(&row, "basis"),
        "source_note": get(&row, "source_note"),
        "row_id": if has_row && !id.is_null() { json!(py_str(id)) } else { Value::Null },
        "review_required": review,
        "flags": flags,
        "reasons": reasons,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seed_table() -> ToleranceTable {
        let mut table = ToleranceTable::default();
        table.rows = vec![
            json!({"id": "r1", "machine_id": null, "process": "cnc_milling", "feature_kind": "flatness", "method": "standard",
                   "value_unit": "zone_mm", "value_number": 0.05, "conditions": {}, "basis": "assumed", "source_note": "VM11",
                   "is_active": true}),
            json!({"id": "r2", "machine_id": null, "process": "cnc_milling", "feature_kind": "flatness", "method": "outsource",
                   "value_unit": "zone_mm", "value_number": 0.005, "operation": "grinding", "conditions": {}, "basis": "assumed",
                   "source_note": "VM11", "is_active": true}),
        ];
        table
    }

    #[test]
    fn flatness_ladder_takes_the_first_row_that_holds() {
        let table = seed_table();
        let result = check(Some(MILLING), &Value::Null, "flatness", &json!({"zone_mm": 0.1}), &json!({}), &Value::Null, &table)
            .unwrap();
        assert_eq!(result["status"], "supported");
        assert_eq!(result["achievable"], "50 µm");
        assert_eq!(result["reasons"][0], "CNC milling: 50 µm by standard holds 100 µm.");
        let tight = check(Some(MILLING), &Value::Null, "flatness", &json!({"zone_mm": 0.01}), &json!({}), &Value::Null, &table)
            .unwrap();
        assert_eq!(tight["status"], "outsource");
        assert_eq!(tight["review_required"], true);
        assert_eq!(tight["best_in_house"], "50 µm");
        assert_eq!(tight["reasons"][0], "CNC milling: 5 µm by outsource (grinding) holds 10 µm.");
        // The whole result as Python 3.11 gives it for the same table (zone 0.01 mm).
        let python: Value = serde_json::from_str(r#"{"status": "outsource", "method": "outsource", "method_label": "Outsource", "process": "cnc_milling", "machine_id": null, "machine_code": null, "feature_kind": "flatness", "required": "10 µm", "achievable": "5 µm", "best_achievable": null, "best_in_house": "50 µm", "operation": "grinding", "extra_process": null, "grinder": null, "ra": null, "tooling_required": false, "tooling_note": null, "alternatives": [], "coating": null, "inspection": {"required": true, "gauge_kind": "surface_plate_indicator", "gauge_label": "Surface plate and dial indicator", "available": false, "equipment": null, "note": "We have no surface plate and dial indicator. Buy one, or inspect the part outside."}, "basis": "assumed", "source_note": "VM11", "row_id": "r2", "review_required": true, "flags": ["inspection_required", "review_required"], "reasons": ["CNC milling: 5 µm by outsource (grinding) holds 10 µm.", "We have no surface plate and dial indicator. Buy one, or inspect the part outside."]}"#).unwrap();
        assert!(py_eq(&tight, &python), "{tight}");
        let loose = check(Some(MILLING), &Value::Null, "flatness", &json!({"zone_mm": 0.1}), &json!({}), &Value::Null, &table)
            .unwrap();
        assert_eq!(loose["alternatives"], json!([{"method": "outsource", "method_label": "Outsource", "achievable": "5 µm",
            "operation": "grinding", "tooling_required": false, "basis": "assumed", "row_id": "r2"}]));
        assert_eq!(loose["flags"], json!(["inspection_required"]));
    }

    #[test]
    fn requirement_texts_match_python() {
        let req = parse_requirement("hole_diameter", &json!({"nominal_mm": 30, "fit": "H7"})).unwrap();
        assert_eq!(req.text, "H7 (Ø30: 21 µm)");
        let req = parse_requirement("hole_diameter", &json!({"nominal_mm": 10, "upper_mm": 0.015, "lower_mm": 0})).unwrap();
        assert_eq!(req.text, "Ø10 +15/0 µm");
        assert!(is_input_error(&parse_requirement("flatness", &json!({})).unwrap_err()));
    }
}
