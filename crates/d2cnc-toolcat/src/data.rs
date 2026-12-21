//! Catalogue rows of the market tool families (step-classifier#158, d2o#1156).
//! Ported 1:1 from `tool_catalogue/data.py`, preserving exact Python `int` vs `float`
//! numeric types so the SHA-256 catalogue version digest matches Python byte-for-byte.

use crate::families::families;
use regex::Regex;
use sc_py::{
    py_floordiv_i64, py_format, py_int, py_round, py_round0, BTreeSet, JsonMap, PyFloat,
    PyFormatValue, ScError, ScResult, Value,
};
use std::sync::OnceLock;

pub const TYPICAL: &str =
    "standard industry reference";
pub const GROUPS_STEEL: &[&str] = &["P", "M", "K"];
pub const ALL_GROUPS: &[&str] = &["P", "M", "K", "N", "S", "H"];

/// Preserves exact Python `int` vs `float` distinction in JSON output (`2` vs `2.0`).
#[derive(Debug, Clone, Copy)]
pub enum PyNum {
    Int(i64),
    Float(f64),
}

impl PyNum {
    fn as_f64(self) -> f64 {
        match self {
            PyNum::Int(i) => i as f64,
            PyNum::Float(f) => f,
        }
    }

    fn to_value(self) -> Value {
        match self {
            PyNum::Int(i) => Value::from(i),
            PyNum::Float(f) => Value::from(f),
        }
    }

    fn fmt_g(self) -> String {
        match self {
            PyNum::Int(i) => i.to_string(),
            PyNum::Float(f) => {
                py_format("g", PyFormatValue::Float(f)).unwrap_or_else(|_| format!("{f}"))
            }
        }
    }

    fn mul_i64(self, k: i64) -> PyNum {
        match self {
            PyNum::Int(i) => PyNum::Int(i * k),
            PyNum::Float(f) => PyNum::Float((k as f64) * f),
        }
    }

    fn add_i64(self, k: i64) -> PyNum {
        match self {
            PyNum::Int(i) => PyNum::Int(i + k),
            PyNum::Float(f) => PyNum::Float(f + (k as f64)),
        }
    }

    fn sub(self, other: PyNum) -> PyNum {
        match (self, other) {
            (PyNum::Int(a), PyNum::Int(b)) => PyNum::Int(a - b),
            (a, b) => PyNum::Float(a.as_f64() - b.as_f64()),
        }
    }

    fn round(self, ndigits: i32) -> PyNum {
        match self {
            PyNum::Int(i) => {
                if ndigits >= 0 {
                    PyNum::Int(i)
                } else {
                    PyNum::Int(py_int(py_round(i as f64, ndigits)).unwrap_or(i))
                }
            }
            PyNum::Float(f) => PyNum::Float(py_round(f, ndigits)),
        }
    }

    fn min_with_i64(self, other: i64) -> PyNum {
        if self.as_f64() <= (other as f64) {
            self
        } else {
            PyNum::Int(other)
        }
    }
}

fn fmt_g_f64(v: f64) -> String {
    py_format("g", PyFormatValue::Float(v)).unwrap_or_else(|_| format!("{v}"))
}

fn pmap(entries: Vec<(&str, Value)>) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    for (k, v) in entries {
        m.insert(k.to_string(), v);
    }
    m
}

pub struct RowOptions<'a> {
    pub tool_material: &'a str,
    pub material_groups: &'a [&'a str],
    pub price_inr: Option<f64>,
    pub order_code: Option<&'a str>,
    pub pack_qty: i64,
    pub coating: Option<&'a str>,
    pub standard: Option<&'a str>,
    pub source: &'a str,
    pub extra: Vec<(&'a str, Value)>,
}

impl<'a> RowOptions<'a> {
    pub fn new(
        tool_material: &'a str,
        material_groups: &'a [&'a str],
        price_inr: Option<f64>,
        order_code: Option<&'a str>,
    ) -> Self {
        Self {
            tool_material,
            material_groups,
            price_inr,
            order_code,
            pack_qty: 1,
            coating: None,
            standard: None,
            source: TYPICAL,
            extra: Vec::new(),
        }
    }
}

// py: tool_catalogue/data.py::_slug @ fd36284c8840
pub fn _slug(text: &str) -> String {
    static RE_SLUG: OnceLock<Regex> = OnceLock::new();
    let re = RE_SLUG.get_or_init(|| Regex::new(r"[^0-9a-z]+").unwrap());
    let lowered = text.to_lowercase();
    re.replace_all(&lowered, "-").trim_matches('-').to_string()
}

// py: tool_catalogue/data.py::row @ 4d94be26db88
pub fn row(
    family: &str,
    key: &str,
    roles: &[&str],
    params: JsonMap<String, Value>,
    opts: RowOptions<'_>,
) -> ScResult<Value> {
    let fams = families();
    let spec = fams
        .get(family)
        .ok_or_else(|| ScError::KeyError(format!("unknown family: {family}")))?;

    let mut filtered_params = JsonMap::new();
    for (k, v) in params {
        if !v.is_null() {
            filtered_params.insert(k, v);
        }
    }

    let std_val = match opts.standard {
        Some(s) => Value::String(s.to_string()),
        None => spec.get("standard").cloned().unwrap_or(Value::Null),
    };
    let price_val = match opts.price_inr {
        None => Value::Null,
        Some(p) => Value::from(py_int(py_round(p, -1))?),
    };

    let mut out = JsonMap::new();
    out.insert(
        "id".to_string(),
        Value::String(format!("{family}:{}", _slug(key))),
    );
    out.insert("family".to_string(), Value::String(family.to_string()));
    out.insert(
        "item_kind".to_string(),
        spec.get("item_kind").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "machines".to_string(),
        spec.get("machines")
            .cloned()
            .unwrap_or(Value::Array(vec![])),
    );
    out.insert(
        "roles".to_string(),
        Value::Array(
            roles
                .iter()
                .map(|r| Value::String((*r).to_string()))
                .collect(),
        ),
    );
    out.insert("standard".to_string(), std_val);
    out.insert("params".to_string(), Value::Object(filtered_params));
    out.insert(
        "material_groups".to_string(),
        Value::Array(
            opts.material_groups
                .iter()
                .map(|g| Value::String((*g).to_string()))
                .collect(),
        ),
    );
    out.insert(
        "tool_material".to_string(),
        Value::String(opts.tool_material.to_string()),
    );
    out.insert(
        "coating".to_string(),
        opts.coating
            .map(|c| Value::String(c.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "order_code".to_string(),
        opts.order_code
            .map(|c| Value::String(c.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert("pack_qty".to_string(), Value::from(opts.pack_qty));
    out.insert("price_inr".to_string(), price_val);
    out.insert("source".to_string(), Value::String(opts.source.to_string()));
    out.insert(
        "price_basis".to_string(),
        Value::String("typical".to_string()),
    );
    for (k, v) in opts.extra {
        out.insert(k.to_string(), v);
    }

    let spec_params = spec
        .get("params")
        .and_then(Value::as_object)
        .expect("family spec must have params");
    let out_params = out
        .get("params")
        .and_then(Value::as_object)
        .expect("row must have params");
    let mut unknown: Vec<String> = out_params
        .keys()
        .filter(|k| !spec_params.contains_key(*k))
        .cloned()
        .collect();
    if !unknown.is_empty() {
        unknown.sort();
        return Err(ScError::ValueError(format!(
            "{family}: unknown params {}",
            sc_py::py_repr(&Value::from(unknown))
        )));
    }
    Ok(Value::Object(out))
}

// py: tool_catalogue/data.py::_steps @ d363f690d912
pub fn _steps(lo: f64, hi: f64, step: f64) -> Vec<f64> {
    let n = py_round0((hi - lo) / step).unwrap_or(0);
    (0..=n)
        .map(|i| py_round(lo + (i as f64) * step, 3))
        .collect()
}

// ---------------------------------------------------------------------------------------------- lathe inserts

fn shape_angle(shape: &str) -> Option<f64> {
    match shape {
        "C" => Some(80.0),
        "D" => Some(55.0),
        "R" => None,
        "S" => Some(90.0),
        "T" => Some(60.0),
        "V" => Some(35.0),
        "W" => Some(80.0),
        _ => None,
    }
}

fn clearance_deg(clearance: &str) -> f64 {
    match clearance {
        "N" => 0.0,
        "B" => 5.0,
        "C" => 7.0,
        "P" => 11.0,
        _ => 0.0,
    }
}

fn thickness_mm(code: &str) -> f64 {
    match code {
        "02" => 2.38,
        "03" => 3.18,
        "T3" => 3.97,
        "04" => 4.76,
        "06" => 6.35,
        _ => 0.0,
    }
}

fn shape_edges(shape: &str) -> i64 {
    match shape {
        "C" => 4,
        "D" => 4,
        "S" => 8,
        "T" => 6,
        "V" => 4,
        "W" => 6,
        "R" => 4,
        _ => 4,
    }
}

// py: tool_catalogue/data.py::turning_inserts @ eab1d9c01099
pub fn turning_inserts() -> ScResult<Vec<Value>> {
    #[allow(clippy::type_complexity)]
    let inserts: &[(
        &str,
        &str,
        &str,
        &str,
        &str,
        &str,
        f64,
        Option<f64>,
        &str,
        &[&str],
        &[&str],
    )] = &[
        (
            "CNMG",
            "C",
            "N",
            "M",
            "G",
            "09",
            9.525,
            Some(9.7),
            "04",
            &["04", "08"],
            &["od_rough", "face", "od_finish"],
        ),
        (
            "CNMG",
            "C",
            "N",
            "M",
            "G",
            "12",
            12.7,
            Some(12.9),
            "04",
            &["04", "08", "12"],
            &["od_rough", "face", "od_finish"],
        ),
        (
            "CCMT",
            "C",
            "C",
            "M",
            "T",
            "06",
            6.35,
            Some(6.4),
            "02",
            &["02", "04", "08"],
            &["bore", "od_finish"],
        ),
        (
            "CCMT",
            "C",
            "C",
            "M",
            "T",
            "09",
            9.525,
            Some(9.7),
            "T3",
            &["04", "08"],
            &["bore", "od_finish"],
        ),
        (
            "DNMG",
            "D",
            "N",
            "M",
            "G",
            "15",
            12.7,
            Some(15.5),
            "04",
            &["04", "08"],
            &["od_profile", "od_finish"],
        ),
        (
            "DCMT",
            "D",
            "C",
            "M",
            "T",
            "07",
            6.35,
            Some(7.75),
            "02",
            &["02", "04"],
            &["bore", "od_profile"],
        ),
        (
            "DCMT",
            "D",
            "C",
            "M",
            "T",
            "11",
            9.525,
            Some(11.6),
            "T3",
            &["04", "08"],
            &["bore", "od_profile"],
        ),
        (
            "TNMG",
            "T",
            "N",
            "M",
            "G",
            "16",
            9.525,
            Some(16.5),
            "04",
            &["04", "08"],
            &["od_rough", "face", "od_finish"],
        ),
        (
            "TCMT",
            "T",
            "C",
            "M",
            "T",
            "11",
            6.35,
            Some(11.0),
            "02",
            &["04", "08"],
            &["bore"],
        ),
        (
            "TCMT",
            "T",
            "C",
            "M",
            "T",
            "16",
            9.525,
            Some(16.5),
            "T3",
            &["04", "08"],
            &["bore", "od_finish"],
        ),
        (
            "VNMG",
            "V",
            "N",
            "M",
            "G",
            "16",
            9.525,
            Some(16.6),
            "04",
            &["04", "08"],
            &["od_profile", "od_finish"],
        ),
        (
            "VBMT",
            "V",
            "B",
            "M",
            "T",
            "16",
            9.525,
            Some(16.6),
            "04",
            &["02", "04", "08"],
            &["od_profile", "od_finish"],
        ),
        (
            "VCMT",
            "V",
            "C",
            "M",
            "T",
            "11",
            6.35,
            Some(11.1),
            "03",
            &["04", "08"],
            &["bore", "od_profile"],
        ),
        (
            "WNMG",
            "W",
            "N",
            "M",
            "G",
            "08",
            12.7,
            Some(8.7),
            "04",
            &["04", "08"],
            &["od_rough", "face"],
        ),
        (
            "SNMG",
            "S",
            "N",
            "M",
            "G",
            "12",
            12.7,
            Some(12.7),
            "04",
            &["08", "12"],
            &["od_rough", "face"],
        ),
        (
            "SCMT",
            "S",
            "C",
            "M",
            "T",
            "09",
            9.525,
            Some(9.525),
            "T3",
            &["04", "08"],
            &["bore", "od_rough"],
        ),
        (
            "RCMT",
            "R",
            "C",
            "M",
            "T",
            "08",
            8.0,
            None,
            "03",
            &["00"],
            &["od_profile"],
        ),
        (
            "RCMT",
            "R",
            "C",
            "M",
            "T",
            "10",
            10.0,
            None,
            "T3",
            &["00"],
            &["od_profile"],
        ),
        (
            "RCMT",
            "R",
            "C",
            "M",
            "T",
            "12",
            12.0,
            None,
            "04",
            &["00"],
            &["od_profile"],
        ),
    ];
    let grades = [
        ("P", "P (steel)", "CVD TiCN-Al2O3"),
        ("M", "M (stainless)", "PVD TiAlN"),
        ("K", "K (cast iron)", "CVD Al2O3"),
    ];
    let mut rows = Vec::new();
    for &(stem, shape, clearance, tol, typ, size, ic, edge, thick, radii, roles) in inserts {
        for &radius in radii {
            let code = format!("{stem}{size}{thick}{radius}");
            let corner = if shape == "R" {
                ic / 2.0
            } else {
                radius.parse::<i64>().unwrap_or(0) as f64 / 10.0
            };
            let chipbreaker = if corner <= 0.4 {
                "finishing"
            } else if corner <= 0.8 {
                "medium"
            } else {
                "roughing"
            };
            let edges = py_floordiv_i64(shape_edges(shape), if clearance == "N" { 1 } else { 2 })?;
            let seat = format!("{shape}{clearance}{size}{thick}");
            for &(group, label, coating) in &grades {
                let order_code = format!("{code} {}", &label[..1]);
                let mg = [group];
                let mut opts =
                    RowOptions::new("carbide", &mg, Some(1700.0 + 100.0 * ic), Some(&order_code));
                opts.coating = Some(coating);
                opts.pack_qty = 10;
                rows.push(row(
                    "turning_insert",
                    &format!("{code}-{group}"),
                    roles,
                    pmap(vec![
                        ("insert_code", Value::from(code.clone())),
                        ("shape", Value::from(shape)),
                        (
                            "included_angle_deg",
                            shape_angle(shape).map(Value::from).unwrap_or(Value::Null),
                        ),
                        ("clearance_deg", Value::from(clearance_deg(clearance))),
                        ("tolerance_class", Value::from(tol)),
                        ("insert_type", Value::from(typ)),
                        ("inscribed_circle_mm", Value::from(ic)),
                        (
                            "cutting_edge_length_mm",
                            edge.map(Value::from).unwrap_or(Value::Null),
                        ),
                        ("thickness_mm", Value::from(thickness_mm(thick))),
                        ("corner_radius_mm", Value::from(corner)),
                        ("insert_seat", Value::from(seat.clone())),
                        ("chipbreaker", Value::from(chipbreaker)),
                        ("cutting_edges", Value::from(edges)),
                    ]),
                    opts,
                )?);
            }
            if clearance != "N" && matches!(shape, "C" | "D" | "V") {
                let gcode = code.replace("MT", "GT");
                let order_code = format!("{gcode}-AK");
                let mut opts = RowOptions::new(
                    "carbide",
                    &["N"],
                    Some(1900.0 + 120.0 * ic),
                    Some(&order_code),
                );
                opts.pack_qty = 10;
                rows.push(row(
                    "turning_insert",
                    &format!("{gcode}-N"),
                    roles,
                    pmap(vec![
                        ("insert_code", Value::from(gcode.clone())),
                        ("shape", Value::from(shape)),
                        (
                            "included_angle_deg",
                            shape_angle(shape).map(Value::from).unwrap_or(Value::Null),
                        ),
                        ("clearance_deg", Value::from(clearance_deg(clearance))),
                        ("tolerance_class", Value::from("G")),
                        ("insert_type", Value::from("T")),
                        ("inscribed_circle_mm", Value::from(ic)),
                        (
                            "cutting_edge_length_mm",
                            edge.map(Value::from).unwrap_or(Value::Null),
                        ),
                        ("thickness_mm", Value::from(thickness_mm(thick))),
                        ("corner_radius_mm", Value::from(corner)),
                        ("insert_seat", Value::from(seat)),
                        ("chipbreaker", Value::from("polished")),
                        ("cutting_edges", Value::from(2_i64)),
                    ]),
                    opts,
                )?);
            }
        }
    }
    Ok(rows)
}

// ---------------------------------------------------------------------------------------------- lathe holders

fn shank_letter_len(shank: i64) -> (&'static str, i64) {
    match shank {
        16 => ("H", 100),
        20 => ("K", 125),
        25 => ("M", 150),
        32 => ("P", 170),
        _ => ("F", 80),
    }
}

fn insert_thickness_by_seat(shape: &str, size: &str) -> Option<&'static str> {
    match (shape, size) {
        ("S", "09") => Some("T3"),
        ("C", "09") => Some("04"),
        ("C", "12") => Some("04"),
        ("W", "08") => Some("04"),
        ("S", "12") => Some("04"),
        ("T", "16") => Some("04"),
        ("D", "15") => Some("04"),
        ("V", "16") => Some("04"),
        ("D", "11") => Some("T3"),
        ("R", "08") => Some("03"),
        ("R", "10") => Some("T3"),
        ("R", "12") => Some("04"),
        _ => None,
    }
}

// py: tool_catalogue/data.py::turning_holders @ 3f94a7fedcbf
pub fn turning_holders() -> ScResult<Vec<Value>> {
    #[allow(clippy::type_complexity)]
    let holder_styles: &[(
        &str,
        &str,
        &str,
        Option<PyNum>,
        &str,
        &str,
        Option<PyNum>,
        &[&str],
        &[(i64, &str)],
    )] = &[
        (
            "MCLN",
            "M",
            "L",
            Some(PyNum::Int(95)),
            "C",
            "N",
            None,
            &["od_rough", "face", "od_finish"],
            &[(16, "09"), (20, "12"), (25, "12"), (32, "12")],
        ),
        (
            "MWLN",
            "M",
            "L",
            Some(PyNum::Int(95)),
            "W",
            "N",
            None,
            &["od_rough", "face"],
            &[(20, "08"), (25, "08"), (32, "08")],
        ),
        (
            "MSKN",
            "M",
            "K",
            Some(PyNum::Int(75)),
            "S",
            "N",
            None,
            &["od_rough", "face"],
            &[(20, "12"), (25, "12"), (32, "12")],
        ),
        (
            "MTJN",
            "M",
            "J",
            Some(PyNum::Int(93)),
            "T",
            "N",
            None,
            &["od_rough", "od_finish"],
            &[(16, "16"), (20, "16"), (25, "16"), (32, "16")],
        ),
        (
            "MDJN",
            "M",
            "J",
            Some(PyNum::Int(93)),
            "D",
            "N",
            Some(PyNum::Int(27)),
            &["od_profile", "od_finish"],
            &[(20, "15"), (25, "15"), (32, "15")],
        ),
        (
            "MVJN",
            "M",
            "J",
            Some(PyNum::Int(93)),
            "V",
            "N",
            Some(PyNum::Int(50)),
            &["od_profile", "od_finish"],
            &[(20, "16"), (25, "16"), (32, "16")],
        ),
        (
            "MVVN",
            "M",
            "V",
            Some(PyNum::Float(72.5)),
            "V",
            "N",
            Some(PyNum::Float(72.5)),
            &["od_profile"],
            &[(20, "16"), (25, "16"), (32, "16")],
        ),
        (
            "SCLC",
            "S",
            "L",
            Some(PyNum::Int(95)),
            "C",
            "C",
            None,
            &["od_finish", "face"],
            &[(16, "09"), (20, "09"), (25, "09")],
        ),
        (
            "SDJC",
            "S",
            "J",
            Some(PyNum::Int(93)),
            "D",
            "C",
            Some(PyNum::Int(27)),
            &["od_profile", "od_finish"],
            &[(16, "11"), (20, "11"), (25, "11")],
        ),
        (
            "SVJB",
            "S",
            "J",
            Some(PyNum::Int(93)),
            "V",
            "B",
            Some(PyNum::Int(50)),
            &["od_profile", "od_finish"],
            &[(16, "16"), (20, "16"), (25, "16")],
        ),
        (
            "SVUB",
            "S",
            "U",
            Some(PyNum::Int(93)),
            "V",
            "B",
            Some(PyNum::Int(50)),
            &["od_profile", "od_finish"],
            &[(20, "16"), (25, "16")],
        ),
        (
            "SSKC",
            "S",
            "K",
            Some(PyNum::Int(75)),
            "S",
            "C",
            None,
            &["od_rough", "face"],
            &[(16, "09"), (20, "09"), (25, "09")],
        ),
        (
            "SRDC",
            "S",
            "D",
            None,
            "R",
            "C",
            Some(PyNum::Int(90)),
            &["od_profile"],
            &[(16, "08"), (20, "10"), (25, "12")],
        ),
    ];

    let mut rows = Vec::new();
    for &(stem, clamping, style, approach, shape, clearance, plunge, roles, seats) in holder_styles
    {
        for &(shank, size) in seats {
            let (letter, length) = shank_letter_len(shank);
            let mut thick = insert_thickness_by_seat(shape, size).unwrap_or(if clearance != "N" {
                "T3"
            } else {
                "04"
            });
            if clearance == "C" && shape == "C" {
                thick = "T3";
            }
            for hand in ["R", "L"] {
                let code = format!("{stem}{hand} {shank}{shank}{letter}{size}");
                let opts = RowOptions::new(
                    "steel",
                    ALL_GROUPS,
                    Some((800 + 12 * shank) as f64),
                    Some(&code),
                );
                rows.push(row(
                    "external_turning_holder",
                    &code,
                    roles,
                    pmap(vec![
                        ("holder_code", Value::from(code.clone())),
                        ("clamping", Value::from(clamping)),
                        ("style", Value::from(style)),
                        (
                            "approach_angle_deg",
                            approach.map(PyNum::to_value).unwrap_or(Value::Null),
                        ),
                        (
                            "max_plunge_angle_deg",
                            plunge.map(PyNum::to_value).unwrap_or(Value::Null),
                        ),
                        ("hand", Value::from(hand)),
                        ("shank_height_mm", Value::from(shank)),
                        ("shank_width_mm", Value::from(shank)),
                        ("functional_length_mm", Value::from(length)),
                        ("overall_length_mm", Value::from(length)),
                        (
                            "insert_seat",
                            Value::from(format!("{shape}{clearance}{size}{thick}")),
                        ),
                        ("coolant_through", Value::Bool(false)),
                    ]),
                    opts,
                )?);
            }
        }
    }
    Ok(rows)
}

fn bar_style(prefix: &str) -> (&'static str, i64, &'static [&'static str]) {
    match prefix {
        "VC" => ("SVUC", 93, &["bore"]),
        "CC" => ("SCLC", 95, &["bore"]),
        "DC" => ("SDUC", 93, &["bore"]),
        "TC" => ("STFC", 91, &["bore"]),
        "CN" => ("PCLN", 95, &["bore"]),
        "DN" => ("PDUN", 93, &["bore"]),
        _ => ("SCLC", 95, &["bore"]),
    }
}

// py: tool_catalogue/data.py::boring_bars @ 6b51bbe09391
pub fn boring_bars() -> ScResult<Vec<Value>> {
    let bars: &[(i64, i64, i64, Option<i64>, &[&str])] = &[
        (8, 11, 125, Some(150), &["CC0602", "DC0702"]),
        (10, 13, 125, Some(150), &["CC0602", "DC0702"]),
        (12, 16, 150, Some(180), &["CC0602", "DC0702"]),
        (
            16,
            20,
            180,
            Some(200),
            &["CC09T3", "DC11T3", "TC1102", "VC1103"],
        ),
        (
            20,
            25,
            200,
            Some(250),
            &["CC09T3", "DC11T3", "TC16T3", "VC1103"],
        ),
        (25, 32, 250, Some(300), &["CC09T3", "DC11T3", "CN1204"]),
        (32, 40, 300, Some(350), &["CN1204", "DN1504"]),
        (40, 50, 300, None, &["CN1204", "DN1504"]),
        (50, 63, 350, None, &["CN1204", "DN1504"]),
    ];

    let mut rows = Vec::new();
    for &(shank, dmin, steel_len, carbide_len, seats) in bars {
        let mut types: Vec<(&str, &str, i64, i64, i64)> =
            vec![("S", "steel", 3, steel_len, 700 + 40 * shank)];
        if shank >= 16 {
            types.push(("A", "steel", 3, steel_len, 1000 + 45 * shank));
        }
        if let Some(clen) = carbide_len {
            types.push((
                "E",
                "carbide",
                if shank <= 16 { 6 } else { 5 },
                clen,
                2000 + 150 * shank,
            ));
        }
        if shank >= 16 {
            types.push((
                "damped",
                "steel",
                10,
                10 * shank + 4 * shank,
                5000 + 300 * shank,
            ));
        }
        for (kind, material, ratio, length, price) in types {
            for &seat in seats {
                let (stem, approach, roles) = bar_style(&seat[..2]);
                let style_ch = &stem[1..2];
                for hand in ["R", "L"] {
                    let prefix = match kind {
                        "S" => "S",
                        "A" => "A",
                        "E" => "E",
                        _ => "D",
                    };
                    let code = format!("{prefix}{shank:02}-{stem}{hand}{}", &seat[2..4]);
                    let opts =
                        RowOptions::new(material, ALL_GROUPS, Some(price as f64), Some(&code));
                    rows.push(row(
                        "boring_bar",
                        &format!("{code}-{kind}"),
                        roles,
                        pmap(vec![
                            ("bar_code", Value::from(code.clone())),
                            ("shank_type", Value::from(kind)),
                            ("shank_diameter_mm", Value::from(shank)),
                            ("min_bore_mm", Value::from(dmin)),
                            ("tip_offset_mm", Value::from((dmin as f64) / 2.0 + 1.0)),
                            ("max_overhang_mm", Value::from(ratio * shank)),
                            ("overall_length_mm", Value::from(length)),
                            ("approach_angle_deg", Value::from(approach)),
                            ("style", Value::from(style_ch)),
                            ("hand", Value::from(hand)),
                            ("insert_seat", Value::from(seat)),
                            (
                                "coolant_through",
                                Value::Bool(matches!(kind, "A" | "damped")),
                            ),
                        ]),
                        opts,
                    )?);
                }
            }
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::grooving @ 3084111b76ea
pub fn grooving() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    let widths = [
        PyNum::Float(1.5),
        PyNum::Int(2),
        PyNum::Float(2.5),
        PyNum::Int(3),
        PyNum::Int(4),
        PyNum::Int(5),
        PyNum::Int(6),
    ];
    for w in widths {
        let wf = w.as_f64();
        let w100 = py_int(wf * 100.0)?;
        let radii: &[f64] = if wf >= 2.0 { &[0.2, 0.4] } else { &[0.1] };
        for &radius in radii {
            let suffix = if radius == 0.2 { "M" } else { "G" };
            let code = format!("MGMN{w100:03}-{suffix}");
            let mut opts = RowOptions::new(
                "carbide",
                GROUPS_STEEL,
                Some(1500.0 + 200.0 * wf),
                Some(&code),
            );
            opts.coating = Some("PVD TiAlN");
            opts.pack_qty = 10;
            rows.push(row(
                "grooving_insert",
                &code,
                &[
                    "groove_external",
                    "groove_internal",
                    "groove_face",
                    "partoff",
                ],
                pmap(vec![
                    ("insert_code", Value::from(code.clone())),
                    ("width_mm", w.to_value()),
                    ("corner_radius_mm", Value::from(radius)),
                    ("profile", Value::from("square")),
                    ("cutting_edges", Value::from(2_i64)),
                    ("insert_seat", Value::from(format!("MG{w100:03}"))),
                ]),
                opts,
            )?);
        }
        if wf >= 2.0 {
            let code = format!("MRMN{w100:03}");
            let mut opts = RowOptions::new(
                "carbide",
                GROUPS_STEEL,
                Some(1600.0 + 200.0 * wf),
                Some(&code),
            );
            opts.coating = Some("PVD TiAlN");
            opts.pack_qty = 10;
            rows.push(row(
                "grooving_insert",
                &code,
                &["groove_external", "groove_internal", "groove_face"],
                pmap(vec![
                    ("insert_code", Value::from(code.clone())),
                    ("width_mm", w.to_value()),
                    ("corner_radius_mm", Value::from(wf / 2.0)),
                    ("profile", Value::from("full_radius")),
                    ("cutting_edges", Value::from(2_i64)),
                    ("insert_seat", Value::from(format!("MG{w100:03}"))),
                ]),
                opts,
            )?);
        }
    }
    for shank in [16_i64, 20, 25, 32] {
        let (_letter, length) = shank_letter_len(shank);
        for w in widths {
            let wf = w.as_f64();
            if shank == 16 && wf > 3.0 {
                continue;
            }
            let w100 = py_int(wf * 100.0)?;
            let wg = w.fmt_g();
            for hand in ["R", "L"] {
                let code = format!("MGEH{hand}{shank}{shank}-{wg}");
                let limit = if shank >= 25 {
                    25
                } else if shank == 20 {
                    18
                } else {
                    12
                };
                let depth = w.mul_i64(6).min_with_i64(limit);
                let opts = RowOptions::new(
                    "steel",
                    ALL_GROUPS,
                    Some((950 + 30 * shank) as f64),
                    Some(&code),
                );
                rows.push(row(
                    "grooving_holder",
                    &code,
                    &["groove_external", "partoff"],
                    pmap(vec![
                        ("holder_code", Value::from(code.clone())),
                        ("operation", Value::from("groove_external")),
                        ("width_min_mm", w.to_value()),
                        ("width_max_mm", w.to_value()),
                        ("max_depth_mm", depth.to_value()),
                        ("max_part_off_diameter_mm", depth.mul_i64(2).to_value()),
                        ("hand", Value::from(hand)),
                        ("shank_height_mm", Value::from(shank)),
                        ("shank_width_mm", Value::from(shank)),
                        ("overall_length_mm", Value::from(length)),
                        ("insert_seat", Value::from(format!("MG{w100:03}"))),
                    ]),
                    opts,
                )?);
            }
        }
    }
    let blades: &[(i64, i64, &[PyNum])] = &[
        (26, 25, &[PyNum::Float(1.5), PyNum::Int(2), PyNum::Int(3)]),
        (32, 32, &[PyNum::Int(2), PyNum::Int(3), PyNum::Int(4)]),
    ];
    for &(height, reach, widths_blade) in blades {
        for &w in widths_blade {
            let w100 = py_int(w.as_f64() * 100.0)?;
            let code = format!("SPB{height}-{}", w.fmt_g());
            let order_code = format!("{code} + SPH block");
            let opts = RowOptions::new(
                "steel",
                ALL_GROUPS,
                Some((1800 + 20 * height) as f64),
                Some(&order_code),
            );
            rows.push(row(
                "grooving_holder",
                &code,
                &["partoff", "groove_external"],
                pmap(vec![
                    ("holder_code", Value::from(code.clone())),
                    ("operation", Value::from("part_off")),
                    ("width_min_mm", w.to_value()),
                    ("width_max_mm", w.to_value()),
                    ("max_depth_mm", Value::from(reach)),
                    ("max_part_off_diameter_mm", Value::from(2 * reach)),
                    ("shank_height_mm", Value::from(height)),
                    (
                        "overall_length_mm",
                        Value::from(if height == 26 { 110_i64 } else { 150_i64 }),
                    ),
                    ("insert_seat", Value::from(format!("MG{w100:03}"))),
                ]),
                opts,
            )?);
        }
    }
    rows.extend(long_part_off()?);
    rows.extend(face_grooving()?);
    let internal_bars: &[(i64, i64, PyNum, &[i64])] = &[
        (16, 12, PyNum::Float(2.5), &[2]),
        (20, 16, PyNum::Int(3), &[2, 3]),
        (25, 20, PyNum::Int(4), &[2, 3, 4]),
        (32, 25, PyNum::Int(5), &[3, 4]),
    ];
    for &(dmin, shank, depth, wset) in internal_bars {
        for &w in wset {
            let w100 = w * 100;
            for hand in ["R", "L"] {
                let code = format!("MGIV{hand}{shank:02}-{w} Dmin{dmin}");
                let oal = 150 + py_floordiv_i64(10 * shank, 4)?;
                let opts = RowOptions::new(
                    "steel",
                    ALL_GROUPS,
                    Some((1500 + 40 * shank) as f64),
                    Some(&code),
                );
                rows.push(row(
                    "grooving_holder",
                    &code,
                    &["groove_internal"],
                    pmap(vec![
                        ("holder_code", Value::from(code.clone())),
                        ("operation", Value::from("groove_internal")),
                        ("width_min_mm", Value::from(w)),
                        ("width_max_mm", Value::from(w)),
                        ("max_depth_mm", depth.to_value()),
                        ("min_bore_mm", Value::from(dmin)),
                        ("max_overhang_mm", Value::from(3 * shank)),
                        ("hand", Value::from(hand)),
                        ("shank_diameter_mm", Value::from(shank)),
                        ("overall_length_mm", Value::from(oal)),
                        ("insert_seat", Value::from(format!("MG{w100:03}"))),
                    ]),
                    opts,
                )?);
            }
        }
    }
    let face_ranges: &[(i64, i64)] = &[
        (14, 20),
        (18, 25),
        (22, 32),
        (30, 45),
        (40, 60),
        (55, 90),
        (85, 150),
        (140, 250),
    ];
    for w in [2_i64, 3, 4, 5, 6] {
        let w100 = w * 100;
        for &(lo, hi) in face_ranges {
            if (w == 2 && lo > 55) || (w >= 5 && lo < 30) {
                continue;
            }
            for curve in ["A", "B"] {
                let code = format!("MGFH-2525-{w}-{lo}-{hi}{curve}");
                let max_d = if w == 2 {
                    10_i64
                } else if w == 3 {
                    15
                } else {
                    20
                };
                let opts = RowOptions::new("steel", ALL_GROUPS, Some(2400.0), Some(&code));
                rows.push(row(
                    "grooving_holder",
                    &code,
                    &["groove_face"],
                    pmap(vec![
                        ("holder_code", Value::from(code.clone())),
                        ("operation", Value::from("groove_face")),
                        ("width_min_mm", Value::from(w)),
                        ("width_max_mm", Value::from(w)),
                        ("max_depth_mm", Value::from(max_d)),
                        ("first_cut_min_mm", Value::from(lo)),
                        ("first_cut_max_mm", Value::from(hi)),
                        ("curve_hand", Value::from(curve)),
                        ("hand", Value::from(if curve == "B" { "R" } else { "L" })),
                        ("shank_height_mm", Value::from(25_i64)),
                        ("shank_width_mm", Value::from(25_i64)),
                        ("overall_length_mm", Value::from(150_i64)),
                        ("insert_seat", Value::from(format!("MG{w100:03}"))),
                    ]),
                    opts,
                )?);
            }
        }
    }
    Ok(rows)
}

// ---------------------------------------------------------------------------------------------- threading

pub const SANDVIK_SOURCE: &str = "Sandvik Coromant Turning tools 2012, Parting and grooving, CoroCut 1- and 2-edge: pages B30 (blades), B32 (tool blocks), B16 (inserts); https://www.directools.com/documents/all/Sandvik_5928094_Catalog.pdf";

// py: tool_catalogue/data.py::long_part_off @ a98c6636a2db
pub fn long_part_off() -> ScResult<Vec<Value>> {
    let n123_long = [
        ("F", 2.5_f64, 2.0_f64, "N123F1-0250-0002-CM"),
        ("G", 3.0, 2.3, "N123G1-0300-0002-CM"),
        ("H", 4.0, 3.3, "N123H1-0400-0002-CM"),
        ("J", 5.0, 4.5, "N123J1-0500-0002-CM"),
    ];
    let mut rows = Vec::new();
    for (seat, w, blade, insert) in n123_long {
        let mut opts_i = RowOptions::new(
            "carbide",
            GROUPS_STEEL,
            Some(7500.0 + 500.0 * w),
            Some(insert),
        );
        opts_i.coating = Some("PVD TiAlN");
        opts_i.pack_qty = 10;
        opts_i.extra = vec![
            ("dimension_basis", Value::from("maker catalogue")),
            ("dimension_source", Value::from(SANDVIK_SOURCE)),
        ];
        rows.push(row(
            "grooving_insert",
            insert,
            &["partoff", "groove_external"],
            pmap(vec![
                ("insert_code", Value::from(insert)),
                ("width_mm", Value::from(w)),
                ("corner_radius_mm", Value::from(0.2_f64)),
                ("profile", Value::from("square")),
                ("cutting_edges", Value::from(1_i64)),
                ("insert_seat", Value::from(format!("N123{seat}"))),
            ]),
            opts_i,
        )?);

        let code = format!("N123{seat}55-25A2 + 151.2-2520-25");
        let mut opts_h = RowOptions::new("steel", ALL_GROUPS, Some(16500.0), Some(&code));
        opts_h.extra = vec![
            ("dimension_basis", Value::from("maker catalogue")),
            ("dimension_source", Value::from(SANDVIK_SOURCE)),
        ];
        rows.push(row(
            "grooving_holder",
            &format!("N123{seat}55-25A2"),
            &["partoff", "groove_external"],
            pmap(vec![
                ("holder_code", Value::from(code.clone())),
                ("operation", Value::from("part_off")),
                ("width_min_mm", Value::from(w)),
                ("width_max_mm", Value::from(w)),
                ("max_depth_mm", Value::from(55_i64)),
                ("max_part_off_diameter_mm", Value::from(110_i64)),
                ("blade_thickness_mm", Value::from(blade)),
                ("shank_height_mm", Value::from(25_i64)),
                ("shank_width_mm", Value::from(25_i64)),
                ("overall_length_mm", Value::from(150_i64)),
                ("insert_seat", Value::from(format!("N123{seat}"))),
            ]),
            opts_h,
        )?);
    }
    Ok(rows)
}

pub const SANDVIK_FACE_SOURCE: &str = "Sandvik Coromant Turning tools 2012, Parting and grooving, CoroCut 1- and 2-edge: page B42 (shank tools for face grooving), B16 (TF inserts); https://www.directools.com/documents/all/Sandvik_5928094_Catalog.pdf";

// py: tool_catalogue/data.py::face_grooving @ 8ce1a0b712bc
pub fn face_grooving() -> ScResult<Vec<Value>> {
    let n123_tf = [
        ("H", 4.0_f64, 0.4_f64, "N123H2-0400-0004-TF"),
        ("K", 6.0, 0.4, "N123K2-0600-0004-TF"),
        ("L", 8.0, 0.8, "N123L2-0800-0008-TF"),
    ];
    let lg123: &[(&str, i64, i64, i64, i64)] = &[
        ("H", 13, 40, 40, 60),
        ("H", 13, 40, 52, 72),
        ("H", 13, 40, 64, 100),
        ("H", 13, 40, 92, 140),
        ("H", 13, 40, 132, 230),
        ("H", 13, 40, 220, 500),
        ("H", 13, 40, 300, 1100),
        ("H", 20, 47, 64, 100),
        ("H", 20, 47, 92, 140),
        ("H", 20, 47, 132, 230),
        ("K", 20, 47, 58, 100),
        ("K", 20, 47, 88, 180),
        ("K", 20, 47, 168, 400),
        ("L", 20, 47, 50, 80),
        ("L", 20, 47, 75, 150),
        ("L", 20, 47, 140, 400),
    ];

    let mut rows = Vec::new();
    for &(seat, w, radius, insert) in &n123_tf {
        let mut opts = RowOptions::new(
            "carbide",
            GROUPS_STEEL,
            Some(7500.0 + 500.0 * w),
            Some(insert),
        );
        opts.coating = Some("PVD TiAlN");
        opts.pack_qty = 10;
        opts.extra = vec![
            ("dimension_basis", Value::from("maker catalogue")),
            ("dimension_source", Value::from(SANDVIK_FACE_SOURCE)),
        ];
        rows.push(row(
            "grooving_insert",
            insert,
            &["groove_face", "groove_external"],
            pmap(vec![
                ("insert_code", Value::from(insert)),
                ("width_mm", Value::from(w)),
                ("corner_radius_mm", Value::from(radius)),
                ("profile", Value::from("square")),
                ("cutting_edges", Value::from(2_i64)),
                ("insert_seat", Value::from(format!("N123{seat}2"))),
            ]),
            opts,
        )?);
    }
    for &(seat, depth, f1, lo, hi) in lg123 {
        let w = n123_tf
            .iter()
            .find(|(s, _, _, _)| *s == seat)
            .map(|(_, w, _, _)| *w)
            .unwrap_or(0.0);
        let code = format!("RLG123{seat}{depth}-2525B-{lo:03}BM");
        let mut opts = RowOptions::new("steel", ALL_GROUPS, Some(18000.0), Some(&code));
        opts.extra = vec![
            ("dimension_basis", Value::from("maker catalogue")),
            ("dimension_source", Value::from(SANDVIK_FACE_SOURCE)),
        ];
        rows.push(row(
            "grooving_holder",
            &code,
            &["groove_face"],
            pmap(vec![
                ("holder_code", Value::from(code.clone())),
                ("operation", Value::from("groove_face")),
                ("width_min_mm", Value::from(w)),
                ("width_max_mm", Value::from(w)),
                ("max_depth_mm", Value::from(depth)),
                ("first_cut_min_mm", Value::from(lo)),
                ("first_cut_max_mm", Value::from(hi)),
                ("curve_hand", Value::from("B")),
                ("hand", Value::from("R")),
                ("shank_height_mm", Value::from(25_i64)),
                ("shank_width_mm", Value::from(25_i64)),
                ("overall_length_mm", Value::from(150_i64)),
                ("f1_mm", Value::from(f1)),
                ("tip_to_shank_mm", Value::from(f1 - 25)),
                ("insert_seat", Value::from(format!("N123{seat}2"))),
            ]),
            opts,
        )?);
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::_tpi @ 43fc2c4b5c49
pub fn _tpi(n: f64) -> f64 {
    py_round(25.4 / n, 3)
}

// py: tool_catalogue/data.py::_tr_tip @ 986799e7a9f5
pub fn _tr_tip(p: f64) -> f64 {
    let ac = if p == 1.5 {
        0.15
    } else if p <= 5.0 {
        0.25
    } else if p <= 12.0 {
        0.5
    } else {
        1.0
    };
    py_round(0.366025 * p - 0.535898 * ac, 4)
}

// py: tool_catalogue/data.py::threading @ b0e0da74e967
pub fn threading() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    let price_for = |size: &str| -> i64 {
        match size {
            "11" => 3300,
            "16" => 3800,
            "22" => 4500,
            "27" => 5500,
            _ => 3800,
        }
    };
    let partial: &[(&str, &str, i64, &str, f64, f64)] = &[
        ("AG60", "metric60", 60, "16", 0.5, 3.0),
        ("A60", "metric60", 60, "11", 0.5, 1.5),
        ("A60", "metric60", 60, "16", 0.5, 1.5),
        ("G60", "metric60", 60, "16", 1.75, 3.0),
        ("N60", "metric60", 60, "22", 3.5, 5.0),
        ("AG55", "bsp55", 55, "16", _tpi(48.0), _tpi(8.0)),
        ("N55", "bsp55", 55, "22", _tpi(7.0), _tpi(5.0)),
    ];

    let mut full: Vec<(&str, i64, &str, PyNum, String)> = Vec::new();
    for p in [
        PyNum::Float(0.5),
        PyNum::Float(0.75),
        PyNum::Int(1),
        PyNum::Float(1.25),
        PyNum::Float(1.5),
        PyNum::Float(1.75),
        PyNum::Int(2),
        PyNum::Float(2.5),
        PyNum::Int(3),
    ] {
        full.push(("metric60", 60, "16", p, format!("{:.2}ISO", p.as_f64())));
    }
    for p in [
        PyNum::Float(3.5),
        PyNum::Int(4),
        PyNum::Float(4.5),
        PyNum::Int(5),
    ] {
        full.push(("metric60", 60, "22", p, format!("{:.2}ISO", p.as_f64())));
    }
    for n in [32_i64, 28, 24, 20, 18, 16, 14, 13, 12, 11, 10, 8] {
        full.push((
            "un60",
            60,
            "16",
            PyNum::Float(_tpi(n as f64)),
            format!("{n}UN"),
        ));
    }
    for n in [28_i64, 19, 14, 11] {
        full.push((
            "bsp55",
            55,
            "16",
            PyNum::Float(_tpi(n as f64)),
            format!("{n}W"),
        ));
    }
    for n in [
        PyNum::Int(27),
        PyNum::Int(18),
        PyNum::Int(14),
        PyNum::Float(11.5),
    ] {
        full.push((
            "npt60",
            60,
            "16",
            PyNum::Float(_tpi(n.as_f64())),
            format!("{}NPT", n.fmt_g()),
        ));
    }
    for p in [
        PyNum::Float(1.5),
        PyNum::Int(2),
        PyNum::Int(3),
        PyNum::Int(4),
    ] {
        full.push(("tr30", 30, "16", p, format!("{:.1}TR", p.as_f64())));
    }
    for p in [PyNum::Int(5), PyNum::Int(6)] {
        full.push(("tr30", 30, "22", p, format!("{:.1}TR", p.as_f64())));
    }
    full.push(("tr30", 30, "27", PyNum::Float(8.0), "8.0TR".to_string()));
    for n in [16_i64, 12, 10, 8] {
        full.push((
            "acme29",
            29,
            "16",
            PyNum::Float(_tpi(n as f64)),
            format!("{n}ACME"),
        ));
    }
    for n in [6_i64, 5] {
        full.push((
            "acme29",
            29,
            "22",
            PyNum::Float(_tpi(n as f64)),
            format!("{n}ACME"),
        ));
    }

    for (side, letter) in [("external", "E"), ("internal", "I")] {
        let role = if side == "external" {
            "thread_external"
        } else {
            "thread_internal"
        };
        for hand in ["R", "L"] {
            for &(stem, profile, angle, size, lo, hi) in partial {
                if side == "external" && size == "11" {
                    continue;
                }
                let code = format!("{size}{letter}{hand} {stem}");
                let mut opts = RowOptions::new(
                    "carbide",
                    GROUPS_STEEL,
                    Some(price_for(size) as f64),
                    Some(&code),
                );
                opts.coating = Some("PVD TiAlN");
                opts.pack_qty = 10;
                rows.push(row(
                    "threading_insert",
                    &code,
                    &[role],
                    pmap(vec![
                        ("insert_code", Value::from(code.clone())),
                        ("profile", Value::from(profile)),
                        ("profile_angle_deg", Value::from(angle)),
                        ("full_profile", Value::Bool(false)),
                        ("pitch_min_mm", Value::from(lo)),
                        ("pitch_max_mm", Value::from(hi)),
                        ("side", Value::from(side)),
                        ("insert_size", Value::from(size)),
                        ("hand", Value::from(hand)),
                        ("insert_seat", Value::from(format!("{size}{letter}{hand}"))),
                    ]),
                    opts,
                )?);
            }
            for &(profile, angle, size, pitch, ref suffix) in &full {
                if side == "internal" && size == "27" {
                    continue;
                }
                let code = format!("{size}{letter}{hand} {suffix}");
                let mut opts = RowOptions::new(
                    "carbide",
                    GROUPS_STEEL,
                    Some((price_for(size) + 300) as f64),
                    Some(&code),
                );
                opts.coating = Some("PVD TiAlN");
                opts.pack_qty = 10;
                let tip_val = if profile == "tr30" {
                    Value::from(_tr_tip(pitch.as_f64()))
                } else {
                    Value::Null
                };
                rows.push(row(
                    "threading_insert",
                    &code,
                    &[role],
                    pmap(vec![
                        ("insert_code", Value::from(code.clone())),
                        ("profile", Value::from(profile)),
                        ("profile_angle_deg", Value::from(angle)),
                        ("full_profile", Value::Bool(true)),
                        ("pitch_mm", pitch.to_value()),
                        ("side", Value::from(side)),
                        ("insert_size", Value::from(size)),
                        ("hand", Value::from(hand)),
                        ("insert_seat", Value::from(format!("{size}{letter}{hand}"))),
                        ("tip_width_mm", tip_val),
                    ]),
                    opts,
                )?);
            }
        }
    }
    for (shank, size) in [
        (16_i64, "16"),
        (20, "16"),
        (25, "16"),
        (25, "22"),
        (32, "22"),
        (32, "27"),
    ] {
        let (letter, length) = shank_letter_len(shank);
        for hand in ["R", "L"] {
            let code = format!("SE{hand} {shank}{shank}{letter}{size}");
            let opts = RowOptions::new(
                "steel",
                ALL_GROUPS,
                Some((700 + 20 * shank) as f64),
                Some(&code),
            );
            rows.push(row(
                "threading_holder",
                &code,
                &["thread_external"],
                pmap(vec![
                    ("holder_code", Value::from(code.clone())),
                    ("side", Value::from("external")),
                    ("insert_size", Value::from(size)),
                    ("hand", Value::from(hand)),
                    ("shank_height_mm", Value::from(shank)),
                    ("shank_width_mm", Value::from(shank)),
                    ("overall_length_mm", Value::from(length)),
                    ("insert_seat", Value::from(format!("{size}E{hand}"))),
                ]),
                opts,
            )?);
        }
    }
    for (shank, dmin, size, length) in [
        (10_i64, 13_i64, "11", 125_i64),
        (12, 15, "11", 150),
        (16, 20, "16", 180),
        (20, 24, "16", 200),
        (25, 29, "16", 250),
        (32, 40, "22", 300),
        (40, 48, "22", 300),
    ] {
        for (kind, ratio, material, extra) in
            [("S", 3_i64, "steel", 0_i64), ("E", 5, "carbide", 1500)]
        {
            if kind == "E" && shank > 25 {
                continue;
            }
            let letter = match length {
                125 => "K",
                150 => "M",
                180 => "Q",
                200 => "R",
                250 => "S",
                _ => "T",
            };
            for hand in ["R", "L"] {
                let prefix = if kind == "S" { "S" } else { "E" };
                let code = format!("{prefix}N{hand}{shank:04}{letter}{size}");
                let opts = RowOptions::new(
                    material,
                    ALL_GROUPS,
                    Some((900 + 20 * shank + extra) as f64),
                    Some(&code),
                );
                rows.push(row(
                    "threading_holder",
                    &format!("{code}-{kind}"),
                    &["thread_internal"],
                    pmap(vec![
                        ("holder_code", Value::from(code.clone())),
                        ("side", Value::from("internal")),
                        ("insert_size", Value::from(size)),
                        ("hand", Value::from(hand)),
                        ("shank_diameter_mm", Value::from(shank)),
                        ("min_bore_mm", Value::from(dmin)),
                        ("max_overhang_mm", Value::from(ratio * shank)),
                        ("overall_length_mm", Value::from(length)),
                        ("insert_seat", Value::from(format!("{size}I{hand}"))),
                    ]),
                    opts,
                )?);
            }
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::knurling @ ae5f9bd3f2da
pub fn knurling() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for pattern in ["RAA", "RBL", "RBR", "RGE", "RGV"] {
        for pitch in [0.5_f64, 0.6, 0.8, 1.0, 1.2, 1.5, 2.0] {
            for method in ["form", "cut"] {
                let code = format!("KNURL-{method}-{pattern}-{}", fmt_g_f64(pitch));
                let opts = RowOptions::new(
                    "HSS",
                    &["P", "M", "K", "N"],
                    Some(if method == "form" { 1400.0 } else { 2600.0 }),
                    Some(&code),
                );
                rows.push(row(
                    "knurling_tool",
                    &code,
                    &["knurl"],
                    pmap(vec![
                        ("pattern", Value::from(pattern)),
                        ("pitch_mm", Value::from(pitch)),
                        ("method", Value::from(method)),
                        ("wheel_diameter_mm", Value::from(20_i64)),
                        ("wheel_width_mm", Value::from(8_i64)),
                        ("shank_height_mm", Value::from(25_i64)),
                        ("shank_width_mm", Value::from(25_i64)),
                    ]),
                    opts,
                )?);
            }
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::u_drills @ 95b3217887f5
pub fn u_drills() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for d in 13_i64..41 {
        let seat = if d <= 17 {
            "WC03"
        } else if d <= 22 {
            "WC04"
        } else if d <= 30 {
            "WC05"
        } else {
            "WC06"
        };
        let shank = if d <= 17 {
            20_i64
        } else if d <= 25 {
            25
        } else {
            32
        };
        for ratio in [2_i64, 3, 4, 5] {
            let code = format!("WC{d}-{ratio}D-C{shank}");
            let opts = RowOptions::new(
                "steel",
                ALL_GROUPS,
                Some((2500 + 120 * d + 400 * ratio) as f64),
                Some(&code),
            );
            rows.push(row(
                "u_drill",
                &code,
                &["drill"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("depth_ratio", Value::from(ratio)),
                    ("max_depth_mm", Value::from(ratio * d)),
                    ("shank_diameter_mm", Value::from(shank)),
                    ("overall_length_mm", Value::from(ratio * d + 2 * shank + 30)),
                    ("insert_seat", Value::from(seat)),
                    ("coolant_through", Value::Bool(true)),
                ]),
                opts,
            )?);
        }
    }
    for (code, seat, radius) in [
        ("WCMX030208", "WC03", 0.8_f64),
        ("WCMX040208", "WC04", 0.8),
        ("WCMX050308", "WC05", 0.8),
        ("WCMX06T308", "WC06", 0.8),
    ] {
        let seat_num = seat.chars().last().unwrap().to_digit(10).unwrap_or(0) as i64;
        for &group in GROUPS_STEEL {
            let mg = [group];
            let mut opts = RowOptions::new(
                "carbide",
                &mg,
                Some((2200 + 300 * seat_num) as f64),
                Some(code),
            );
            opts.coating = Some("PVD TiAlN");
            opts.pack_qty = 10;
            rows.push(row(
                "u_drill_insert",
                &format!("{code}-{group}"),
                &["drill"],
                pmap(vec![
                    ("insert_code", Value::from(code)),
                    ("corner_radius_mm", Value::from(radius)),
                    ("insert_seat", Value::from(seat)),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

// ---------------------------------------------------------------------------------------------- holemaking

const DIN338: &[(f64, i64, i64)] = &[
    (1.06, 34, 12),
    (1.18, 36, 14),
    (1.32, 38, 16),
    (1.5, 40, 18),
    (1.7, 43, 20),
    (1.9, 46, 22),
    (2.12, 49, 24),
    (2.36, 53, 27),
    (2.65, 57, 30),
    (3.0, 61, 33),
    (3.35, 65, 36),
    (3.75, 70, 39),
    (4.25, 75, 43),
    (4.75, 80, 47),
    (5.3, 86, 52),
    (6.0, 93, 57),
    (6.7, 101, 63),
    (7.5, 109, 69),
    (8.5, 117, 75),
    (9.5, 125, 81),
    (10.6, 133, 87),
    (11.8, 142, 94),
    (13.2, 151, 101),
    (14.0, 160, 108),
    (15.0, 169, 114),
    (16.0, 178, 120),
    (17.0, 184, 125),
    (18.0, 191, 130),
    (19.0, 198, 135),
    (20.0, 205, 140),
];

const DIN340: &[(f64, i64, i64)] = &[
    (1.06, 56, 33),
    (1.18, 60, 37),
    (1.32, 65, 41),
    (1.5, 70, 45),
    (1.7, 76, 50),
    (1.9, 80, 53),
    (2.12, 85, 56),
    (2.36, 90, 59),
    (2.65, 95, 62),
    (3.0, 100, 66),
    (3.35, 106, 69),
    (3.75, 112, 73),
    (4.25, 119, 78),
    (4.75, 126, 82),
    (5.3, 132, 87),
    (6.0, 139, 91),
    (6.7, 148, 97),
    (7.5, 156, 102),
    (8.5, 165, 109),
    (9.5, 175, 115),
    (10.6, 184, 121),
    (11.8, 195, 128),
    (13.2, 205, 134),
    (14.0, 214, 140),
    (15.0, 220, 144),
    (16.0, 227, 149),
    (17.0, 235, 154),
    (18.0, 241, 158),
    (19.0, 247, 162),
    (20.0, 254, 166),
    (21.2, 261, 171),
    (22.4, 268, 176),
    (23.6, 275, 180),
    (25.0, 282, 185),
    (26.5, 290, 190),
    (28.0, 298, 195),
    (30.0, 307, 201),
    (31.5, 316, 207),
];

const DIN1869_S1: &[(f64, i64, i64)] = &[
    (3.35, 160, 110),
    (3.75, 165, 115),
    (4.25, 175, 120),
    (4.75, 185, 125),
    (5.3, 195, 135),
    (6.0, 205, 140),
    (6.7, 215, 150),
    (7.5, 225, 155),
    (8.5, 240, 165),
    (9.5, 250, 175),
    (10.6, 265, 185),
    (11.8, 280, 195),
    (13.2, 295, 205),
    (14.0, 310, 215),
    (15.0, 320, 220),
    (16.0, 330, 225),
];

const DIN6537: &[(f64, i64, i64, i64, i64)] = &[
    (3.0, 62, 20, 66, 28),
    (6.0, 66, 28, 82, 44),
    (8.0, 79, 41, 91, 53),
    (10.0, 89, 47, 103, 61),
    (12.0, 102, 55, 118, 71),
    (14.0, 107, 60, 124, 77),
    (16.0, 115, 65, 133, 83),
    (18.0, 123, 73, 143, 93),
    (20.0, 131, 79, 153, 101),
];

const DIN345: &[(i64, i64, i64, i64)] = &[
    (14, 189, 108, 1),
    (16, 218, 120, 2),
    (18, 228, 130, 2),
    (20, 238, 140, 2),
    (22, 248, 145, 2),
    (23, 253, 155, 2),
    (24, 281, 160, 3),
    (26, 286, 165, 3),
    (28, 291, 170, 3),
    (30, 296, 175, 3),
    (32, 334, 185, 4),
];

const TAP_DRILLS: &[f64] = &[
    2.5, 3.3, 4.2, 5.0, 6.8, 8.5, 10.2, 12.0, 14.0, 15.5, 17.5, 21.0, 7.0, 8.8, 9.0, 10.5, 12.5,
    14.5, 16.5, 18.5, 22.0,
];

// py: tool_catalogue/data.py::_table @ 322a961af1e5
pub fn _table(table: &[(f64, i64, i64)], d: f64) -> (i64, i64) {
    table
        .iter()
        .find(|&&(upper, _, _)| d <= upper + 1e-9)
        .map(|&(_, oal, flute)| (oal, flute))
        .expect("diameter exceeds table upper bound")
}

// py: tool_catalogue/data.py::_interp @ 8e7c36a34515
pub fn _interp(points: &[(f64, i64, i64, i64, i64)], d: f64, column: usize) -> i64 {
    let mut sorted_pts: Vec<(f64, i64, i64, i64, i64)> = points.to_vec();
    sorted_pts.sort_by(|a, b| PyFloat(a.0).cmp(&PyFloat(b.0)));
    let col_val = |pt: (f64, i64, i64, i64, i64)| -> i64 {
        match column {
            1 => pt.1,
            2 => pt.2,
            3 => pt.3,
            4 => pt.4,
            _ => pt.1,
        }
    };
    for pair in sorted_pts.windows(2) {
        let a = pair[0];
        let b = pair[1];
        if a.0 <= d && d <= b.0 {
            let t = (d - a.0) / (b.0 - a.0);
            let va = col_val(a) as f64;
            let vb = col_val(b) as f64;
            return py_round0(va + t * (vb - va)).unwrap_or(0);
        }
    }
    if d < sorted_pts[0].0 {
        col_val(sorted_pts[0])
    } else {
        col_val(*sorted_pts.last().unwrap())
    }
}

// py: tool_catalogue/data.py::_hss_price @ 5af453aa61ca
pub fn _hss_price(d: f64, material: &str) -> f64 {
    let base = 15.0 + 10.0 * d.powf(1.35);
    base * if material == "HSS-Co" { 2.2 } else { 1.0 }
}

// py: tool_catalogue/data.py::twist_drills @ cbef477f3702
pub fn twist_drills() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    let mut sizes_338: BTreeSet<PyFloat> = BTreeSet::new();
    for d in _steps(1.0, 13.0, 0.1) {
        sizes_338.insert(PyFloat(d));
    }
    for d in _steps(13.0, 20.0, 0.5) {
        sizes_338.insert(PyFloat(d));
    }
    for &d in TAP_DRILLS {
        if d <= 20.0 {
            sizes_338.insert(PyFloat(d));
        }
    }
    for PyFloat(d) in sizes_338 {
        let (oal, flute) = _table(DIN338, d);
        let dg = fmt_g_f64(d);
        for (material, point, id_suffix, code_suffix) in [
            ("HSS", 118_i64, "", ""),
            ("HSS-Co", 135_i64, "", ""),
            ("HSS-Co", 118_i64, "-118", " 118"),
        ] {
            let code = format!("DIN338 {material}{code_suffix} {dg}");
            let mgs: &[&str] = if material == "HSS-Co" {
                &["P", "M", "K", "N"]
            } else {
                &["P", "K", "N"]
            };
            let mut opts =
                RowOptions::new(material, mgs, Some(_hss_price(d, material)), Some(&code));
            opts.standard = Some("DIN 338");
            opts.coating = if material == "HSS" {
                Some("steam")
            } else {
                None
            };
            rows.push(row(
                "twist_drill",
                &format!("din338-{material}{id_suffix}-{dg}"),
                &["drill", "pilot_drill"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("length_class", Value::from("jobber")),
                    ("flute_length_mm", Value::from(flute)),
                    ("overall_length_mm", Value::from(oal)),
                    ("point_angle_deg", Value::from(point)),
                    ("shank", Value::from("straight")),
                    ("shank_diameter_mm", Value::from(d)),
                    ("max_depth_mm", Value::from((flute as f64) - d)),
                ]),
                opts,
            )?);
        }
    }

    let mut sizes_340: BTreeSet<PyFloat> = BTreeSet::new();
    for d in _steps(1.0, 13.0, 0.1) {
        sizes_340.insert(PyFloat(d));
    }
    for d in _steps(13.0, 31.5, 0.5) {
        sizes_340.insert(PyFloat(d));
    }
    for &d in TAP_DRILLS {
        sizes_340.insert(PyFloat(d));
    }
    for PyFloat(d) in sizes_340 {
        let (oal, flute) = _table(DIN340, d);
        let dg = fmt_g_f64(d);
        let code = format!("DIN340 HSS-Co {dg}");
        let mut opts = RowOptions::new(
            "HSS-Co",
            &["P", "M", "K", "N"],
            Some(1.6 * _hss_price(d, "HSS-Co")),
            Some(&code),
        );
        opts.standard = Some("DIN 340");
        rows.push(row(
            "twist_drill",
            &format!("din340-hss-co-{dg}"),
            &["drill", "pilot_drill"],
            pmap(vec![
                ("diameter_mm", Value::from(d)),
                ("length_class", Value::from("long")),
                ("flute_length_mm", Value::from(flute)),
                ("overall_length_mm", Value::from(oal)),
                ("point_angle_deg", Value::from(135_i64)),
                ("shank", Value::from("straight")),
                ("shank_diameter_mm", Value::from(d)),
                ("max_depth_mm", Value::from((flute as f64) - d)),
            ]),
            opts,
        )?);
    }

    // DIN 1869 Series 1 extra-long straight-shank HSS-Co parabolic deep-hole twist drills
    // (0.1 mm increments Ø3.0..13.0 mm and 0.5 mm increments Ø13.5..16.0 mm).
    let mut sizes_1869: BTreeSet<PyFloat> = BTreeSet::new();
    for d in _steps(3.0, 13.0, 0.1) {
        sizes_1869.insert(PyFloat(d));
    }
    for d in _steps(13.5, 16.0, 0.5) {
        sizes_1869.insert(PyFloat(d));
    }
    for PyFloat(d) in sizes_1869 {
        let (oal, flute) = _table(DIN1869_S1, d);
        let dg = fmt_g_f64(d);
        let code = format!("DIN1869 S1 HSS-Co {dg}");
        let mut opts = RowOptions::new(
            "HSS-Co",
            &["P", "M", "K", "N"],
            Some(2.6 * _hss_price(d, "HSS-Co")),
            Some(&code),
        );
        opts.standard = Some("DIN 1869");
        rows.push(row(
            "twist_drill",
            &format!("din1869-s1-hss-co-{dg}"),
            &["drill", "pilot_drill"],
            pmap(vec![
                ("diameter_mm", Value::from(d)),
                ("length_class", Value::from("extra_long")),
                ("flute_length_mm", Value::from(flute)),
                ("overall_length_mm", Value::from(oal)),
                ("point_angle_deg", Value::from(135_i64)),
                ("shank", Value::from("straight")),
                ("shank_diameter_mm", Value::from(d)),
                ("max_depth_mm", Value::from((flute as f64) - d)),
            ]),
            opts,
        )?);
    }

    for d in _steps(3.0, 20.0, 0.5) {
        let shank = if d > 6.0 {
            *[3_i64, 4, 5, 6, 8, 10, 12, 14, 16, 18, 20]
                .iter()
                .find(|&&s| (s as f64) >= d - 1e-9)
                .unwrap()
        } else {
            6
        };
        let dg = fmt_g_f64(d);
        for (cls, column_oal, column_flute, factor) in [("3xD", 1, 2, 1.0_f64), ("5xD", 3, 4, 1.25)]
        {
            let oal = _interp(DIN6537, d, column_oal);
            let flute = _interp(DIN6537, d, column_flute);
            let code = format!("DIN6537{} {dg}", if cls == "3xD" { "K" } else { "L" });
            let mut opts = RowOptions::new(
                "carbide",
                &["P", "M", "K", "N", "H"],
                Some(factor * (600.0 + 45.0 * d.powf(1.55))),
                Some(&code),
            );
            opts.standard = Some("DIN 6537");
            opts.coating = Some("TiAlN");
            opts.extra = vec![("dimension_basis", Value::from("interpolated"))];
            rows.push(row(
                "twist_drill",
                &format!("din6537-{cls}-{dg}"),
                &["drill", "pilot_drill"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("length_class", Value::from(cls)),
                    ("flute_length_mm", Value::from(flute)),
                    ("overall_length_mm", Value::from(oal)),
                    ("point_angle_deg", Value::from(140_i64)),
                    ("shank", Value::from("straight")),
                    ("shank_diameter_mm", Value::from(shank)),
                    (
                        "max_depth_mm",
                        Value::from(if cls == "3xD" { 3.0 * d } else { 5.0 * d }),
                    ),
                    ("coolant_through", Value::Bool(d >= 6.0 && cls == "5xD")),
                ]),
                opts,
            )?);
        }
    }

    for &(d, oal, flute, mt) in DIN345 {
        let code = format!("DIN345 HSS {d} MT{mt}");
        let mut opts = RowOptions::new(
            "HSS",
            &["P", "K", "N"],
            Some((250 + 25 * d) as f64),
            Some(&code),
        );
        opts.standard = Some("DIN 345");
        rows.push(row(
            "twist_drill",
            &format!("din345-hss-{d}"),
            &["drill"],
            pmap(vec![
                ("diameter_mm", Value::from(d)),
                ("length_class", Value::from("jobber")),
                ("flute_length_mm", Value::from(flute)),
                ("overall_length_mm", Value::from(oal)),
                ("point_angle_deg", Value::from(118_i64)),
                ("shank", Value::from(format!("MT{mt}"))),
                ("max_depth_mm", Value::from(flute - d)),
            ]),
            opts,
        )?);
    }
    Ok(rows)
}

pub const IS7822_SOURCE: &str = "IS 7822-1983 table (DIN 1870 extra long, Morse taper shank), reproduced at https://www.tradecombine.com/cuttingtools/addison/drills/taper_shank_twist_drills_extra_long_series.htm";

const IS7822: &[(f64, f64, i64, i64, Option<i64>, Option<i64>, i64)] = &[
    (14.0, 15.0, 340, 220, Some(425), Some(275), 2),
    (15.0, 17.0, 355, 230, Some(445), Some(295), 2),
    (17.0, 19.0, 370, 245, Some(465), Some(310), 2),
    (19.0, 21.2, 385, 260, Some(490), Some(325), 2),
    (21.2, 23.02, 405, 270, Some(515), Some(345), 2),
    (23.02, 23.6, 425, 270, None, None, 3),
    (23.6, 26.5, 440, 290, None, None, 3),
    (26.5, 30.0, 460, 305, None, None, 3),
    (30.0, 31.75, 480, 320, None, None, 3),
];

// py: tool_catalogue/data.py::extra_long_taper_drills @ 1de506c4f3f0
pub fn extra_long_taper_drills() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for d in _steps(14.5, 31.0, 0.5) {
        let &(_lo, _hi, oal1, flute1, oal2, flute2, mt) = IS7822
            .iter()
            .find(|r| r.0 < d && d <= r.1 + 1e-9)
            .expect("IS7822 diameter out of range");
        let dg = fmt_g_f64(d);
        for (series, oal_opt, flute_opt) in
            [(1_i64, Some(oal1), Some(flute1)), (2_i64, oal2, flute2)]
        {
            let (Some(oal), Some(flute)) = (oal_opt, flute_opt) else {
                continue;
            };
            let code = format!("IS7822 series {series} HSS {dg} MT{mt}");
            let factor = if series == 1 { 2.0 } else { 2.6 };
            let mut opts = RowOptions::new(
                "HSS",
                &["P", "K", "N"],
                Some(factor * (250.0 + 25.0 * d)),
                Some(&code),
            );
            opts.standard = Some("IS 7822 / DIN 1870");
            opts.coating = Some("steam");
            opts.extra = vec![
                ("dimension_basis", Value::from("standard")),
                ("dimension_source", Value::from(IS7822_SOURCE)),
            ];
            rows.push(row(
                "twist_drill",
                &format!("is7822-s{series}-hss-{dg}"),
                &["drill"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("length_class", Value::from("extra_long")),
                    ("flute_length_mm", Value::from(flute)),
                    ("overall_length_mm", Value::from(oal)),
                    ("point_angle_deg", Value::from(118_i64)),
                    ("shank", Value::from(format!("MT{mt}"))),
                    ("max_depth_mm", Value::from((flute as f64) - d)),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

pub const ADFLS_SOURCE: &str = "OSG ADF brochure VOL 5.4, page 4 (ADFLS-2D), https://cdn.shopify.com/s/files/1/0560/3747/4382/files/Brochure_ADF_OSG_EU_EN-VOL5.4_WEBL.pdf";

// py: tool_catalogue/data.py::flat_drills @ a50d625e4c5b
pub fn flat_drills() -> ScResult<Vec<Value>> {
    let adfls_2d: &[(i64, PyNum, i64, i64, i64)] = &[
        (3332950, PyNum::Float(9.5), 42, 150, 8),
        (3332980, PyNum::Float(9.8), 42, 150, 8),
        (3333000, PyNum::Int(10), 42, 150, 10),
        (3333030, PyNum::Float(10.3), 46, 160, 10),
        (3333040, PyNum::Float(10.4), 46, 160, 10),
        (3333050, PyNum::Float(10.5), 46, 160, 10),
        (3333080, PyNum::Float(10.8), 46, 160, 10),
        (3333100, PyNum::Int(11), 46, 160, 10),
        (3333110, PyNum::Float(11.1), 50, 170, 10),
        (3333150, PyNum::Float(11.5), 50, 170, 10),
        (3333180, PyNum::Float(11.8), 50, 170, 10),
        (3333200, PyNum::Int(12), 50, 170, 12),
        (3333250, PyNum::Float(12.5), 56, 180, 12),
        (3333300, PyNum::Int(13), 56, 180, 12),
        (3333350, PyNum::Float(13.5), 60, 190, 12),
        (3333400, PyNum::Int(14), 60, 190, 12),
        (3333450, PyNum::Float(14.5), 64, 200, 12),
        (3333500, PyNum::Int(15), 64, 200, 12),
        (3333550, PyNum::Float(15.5), 68, 210, 12),
        (3333600, PyNum::Int(16), 68, 210, 16),
        (3333650, PyNum::Float(16.5), 74, 220, 16),
        (3333700, PyNum::Int(17), 74, 220, 16),
        (3333750, PyNum::Float(17.5), 78, 230, 16),
        (3333800, PyNum::Int(18), 78, 230, 16),
        (3333850, PyNum::Float(18.5), 84, 240, 16),
        (3333900, PyNum::Int(19), 84, 240, 16),
        (3333950, PyNum::Float(19.5), 88, 250, 16),
        (3334000, PyNum::Int(20), 88, 250, 20),
    ];
    let mut rows = Vec::new();
    for &(edp, d, flute, oal, shank) in adfls_2d {
        let dg = d.fmt_g();
        let order_code = format!("OSG ADFLS-2D {dg} (EDP {edp})");
        let mut opts = RowOptions::new(
            "carbide",
            &["P", "M", "K", "N", "H"],
            Some(1.6 * (600.0 + 45.0 * d.as_f64().powf(1.55))),
            Some(&order_code),
        );
        opts.standard = Some("OSG ADFLS-2D");
        opts.coating = Some("EgiAs");
        opts.extra = vec![
            ("dimension_basis", Value::from("maker catalogue")),
            ("dimension_source", Value::from(ADFLS_SOURCE)),
        ];
        rows.push(row(
            "flat_bottom_drill",
            &format!("osg-adfls-2d-{dg}"),
            &["drill", "flat_bottom"],
            pmap(vec![
                ("diameter_mm", d.to_value()),
                ("length_of_cut_mm", Value::from(flute)),
                ("overall_length_mm", Value::from(oal)),
                ("shank_diameter_mm", Value::from(shank)),
                ("point_angle_deg", Value::from(180_i64)),
                ("max_depth_mm", d.mul_i64(2).to_value()),
                ("coolant_through", Value::Bool(false)),
            ]),
            opts,
        )?);
    }
    Ok(rows)
}

pub const DIN1895_SOURCE: &str = "metalmix Reibahlen catalogue, page 447 (DIN 1895 Kegelreibahlen mit Morsekegelschaft, HSS, form E), http://www.metalmix.hu/_data/VFS_32f3638393372f9c3e3f95a5c5ad7a47.pdf";
pub const EUR_INR: f64 = 95.0;

// py: tool_catalogue/data.py::taper_reamers @ e2c8b35bc912
pub fn taper_reamers() -> ScResult<Vec<Value>> {
    let din1895 = [
        (
            1_i64, 9.571_f64, 12.863_f64, 142_i64, 66_i64, 1_i64, 60.5_f64,
        ),
        (2, 14.733, 18.679, 173, 79, 2, 77.0),
        (3, 20.010, 24.829, 212, 96, 3, 96.0),
        (4, 26.229, 32.410, 263, 119, 4, 168.0),
        (5, 37.873, 45.767, 331, 150, 5, 340.0),
        (6, 54.380, 65.016, 389, 208, 5, 852.0),
    ];
    let mut rows = Vec::new();
    for (mt, d1, d3, oal, flute, shank, eur) in din1895 {
        let order_code = format!("DIN 1895 MK{mt} HSS (metalmix 750)");
        let mut opts = RowOptions::new(
            "HSS",
            &["P", "K", "N"],
            Some(eur * EUR_INR),
            Some(&order_code),
        );
        opts.extra = vec![
            ("dimension_basis", Value::from("maker catalogue")),
            ("dimension_source", Value::from(DIN1895_SOURCE)),
        ];
        rows.push(row(
            "morse_taper_reamer",
            &format!("din1895-mk{mt}"),
            &["ream", "taper_ream"],
            pmap(vec![
                ("morse_taper", Value::from(format!("MT{mt}"))),
                ("small_diameter_mm", Value::from(d1)),
                ("large_diameter_mm", Value::from(d3)),
                ("length_of_cut_mm", Value::from(flute)),
                ("overall_length_mm", Value::from(oal)),
                ("shank", Value::from(format!("MT{shank}"))),
            ]),
            opts,
        )?);
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::centre_drills @ 99b851cd86d1
pub fn centre_drills() -> ScResult<Vec<Value>> {
    let table: &[(f64, f64, f64)] = &[
        (1.0, 3.15, 31.5),
        (1.25, 3.15, 31.5),
        (1.6, 4.0, 35.5),
        (2.0, 5.0, 40.0),
        (2.5, 6.3, 45.0),
        (3.15, 8.0, 50.0),
        (4.0, 10.0, 56.0),
        (5.0, 12.5, 63.0),
        (6.3, 16.0, 71.0),
    ];
    let form_b: &[(f64, f64, f64)] = &[
        (1.0, 4.0, 35.5),
        (1.25, 5.0, 40.0),
        (1.6, 6.3, 45.0),
        (2.0, 8.0, 50.0),
        (2.5, 10.0, 56.0),
        (3.15, 11.2, 60.0),
        (4.0, 14.0, 67.0),
        (5.0, 18.0, 75.0),
        (6.3, 20.0, 80.0),
    ];
    let mut rows = Vec::new();
    for (form, angle) in [("A", Some(60_i64)), ("B", Some(60)), ("R", None)] {
        let src = if form == "B" { form_b } else { table };
        for &(pilot, body, oal) in src {
            let code = format!("DIN333 {form}{}x{}", fmt_g_f64(pilot), fmt_g_f64(body));
            let mut params = pmap(vec![
                ("form", Value::from(form)),
                ("pilot_diameter_mm", Value::from(pilot)),
                ("body_diameter_mm", Value::from(body)),
                (
                    "countersink_angle_deg",
                    angle.map(Value::from).unwrap_or(Value::Null),
                ),
                ("overall_length_mm", Value::from(oal)),
                ("shank_diameter_mm", Value::from(body)),
            ]);
            if form == "B" {
                params.insert(
                    "countersink_diameter_mm".to_string(),
                    Value::from(py_round(2.12 * pilot, 3)),
                );
                params.insert("chamfer_angle_deg".to_string(), Value::from(120_i64));
            }
            let opts = RowOptions::new(
                "HSS",
                &["P", "M", "K", "N"],
                Some(80.0 + 20.0 * body),
                Some(&code),
            );
            rows.push(row("centre_drill", &code, &["center_drill"], params, opts)?);
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::spot_drills @ 1b92c043fa90
pub fn spot_drills() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for (d, oal) in [
        (3_i64, 50_i64),
        (4, 50),
        (5, 50),
        (6, 50),
        (8, 60),
        (10, 70),
        (12, 75),
        (16, 100),
        (20, 100),
    ] {
        for angle in [90_i64, 120, 142] {
            let code = format!("NC spot drill {d} x {angle}");
            let mut opts = RowOptions::new(
                "carbide",
                &["P", "M", "K", "N", "H"],
                Some((400 + 60 * d) as f64),
                Some(&code),
            );
            opts.coating = Some("TiAlN");
            rows.push(row(
                "spot_drill",
                &format!("{d}-{angle}"),
                &["center_drill", "spot", "chamfer"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("point_angle_deg", Value::from(angle)),
                    ("length_of_cut_mm", Value::from(2 * d)),
                    ("overall_length_mm", Value::from(oal)),
                    ("shank_diameter_mm", Value::from(d)),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::step_drills @ cbd288e4578c
pub fn step_drills() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for (thread, d1, d2) in [
        ("M3", 2.5_f64, 3.4_f64),
        ("M4", 3.3, 4.5),
        ("M5", 4.2, 5.5),
        ("M6", 5.0, 6.6),
        ("M8", 6.8, 9.0),
        ("M10", 8.5, 11.0),
        ("M12", 10.2, 13.5),
    ] {
        for angle in [90_i64, 180] {
            let code = format!(
                "Step drill {thread} {}/{} {angle}",
                fmt_g_f64(d1),
                fmt_g_f64(d2)
            );
            let opts = RowOptions::new(
                "HSS-Co",
                &["P", "M", "K", "N"],
                Some(300.0 + 60.0 * d2),
                Some(&code),
            );
            rows.push(row(
                "step_drill",
                &format!("{thread}-{angle}"),
                &["drill", "chamfer"],
                pmap(vec![
                    ("d1_mm", Value::from(d1)),
                    ("d2_mm", Value::from(d2)),
                    ("step_length_mm", Value::from(py_round(1.5 * d2, 1))),
                    ("step_angle_deg", Value::from(angle)),
                    ("flute_length_mm", Value::from(py_round0(4.0 * d2)?)),
                    (
                        "overall_length_mm",
                        Value::from(py_round0(8.0 * d2 + 30.0)?),
                    ),
                    ("shank_diameter_mm", Value::from(d2)),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::reamers @ d42931454c5e
pub fn reamers() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    let mut sizes: Vec<PyNum> = _steps(2.0, 20.0, 0.5)
        .into_iter()
        .map(PyNum::Float)
        .collect();
    for d in 21_i64..33 {
        sizes.push(PyNum::Int(d));
    }
    sizes.sort_by(|a, b| PyFloat(a.as_f64()).cmp(&PyFloat(b.as_f64())));

    for d in sizes {
        let df = d.as_f64();
        let dg = d.fmt_g();
        if df <= 20.0 {
            let (oal, flute) = _table(DIN338, df);
            let code = format!("DIN212 H7 {dg}");
            let mut opts = RowOptions::new(
                "HSS-E",
                &["P", "M", "K", "N"],
                Some(300.0 + 40.0 * df),
                Some(&code),
            );
            opts.standard = Some("DIN 212");
            rows.push(row(
                "reamer",
                &format!("din212-h7-{dg}"),
                &["ream"],
                pmap(vec![
                    ("diameter_mm", d.to_value()),
                    ("tolerance", Value::from("H7")),
                    (
                        "flute_length_mm",
                        Value::from(py_round0((flute as f64) * 0.4)?),
                    ),
                    ("overall_length_mm", Value::from(oal)),
                    ("lead_angle_deg", Value::from(90_i64)),
                    ("shank", Value::from("straight")),
                    ("shank_diameter_mm", d.to_value()),
                ]),
                opts,
            )?);
        }
        if df >= 10.0 {
            let mt = if df <= 14.0 {
                1_i64
            } else if df <= 23.0 {
                2
            } else {
                3
            };
            let code = format!("DIN208 H7 {dg} MT{mt}");
            let mut opts = RowOptions::new(
                "HSS-E",
                &["P", "M", "K", "N"],
                Some(900.0 + 50.0 * df),
                Some(&code),
            );
            opts.standard = Some("DIN 208");
            rows.push(row(
                "reamer",
                &format!("din208-h7-{dg}"),
                &["ream"],
                pmap(vec![
                    ("diameter_mm", d.to_value()),
                    ("tolerance", Value::from("H7")),
                    ("flute_length_mm", Value::from(py_round0(2.5 * df + 20.0)?)),
                    ("lead_angle_deg", Value::from(90_i64)),
                    (
                        "overall_length_mm",
                        Value::from(py_round0(7.0 * df + 90.0)?),
                    ),
                    ("shank", Value::from(format!("MT{mt}"))),
                ]),
                opts,
            )?);
        }
    }
    let guhring_url = "https://guehring.com/wp-content/uploads/2018/dokumente/EN/reaming/GUE_Reibahlen_Senker_EN.pdf#page=63";
    let mut opts_g = RowOptions::new("HSS-E", &["N"], None, Some("468 10.100"));
    opts_g.standard = Some("DIN 212-2");
    opts_g.source = guhring_url;
    opts_g.extra = vec![
        ("price_basis", Value::from("none")),
        ("dimension_basis", Value::from("maker catalogue")),
        ("dimension_source", Value::from(guhring_url)),
    ];
    rows.push(row(
        "reamer",
        "guhring-468-10p1",
        &["ream"],
        pmap(vec![
            ("diameter_mm", Value::from(10.1_f64)),
            ("tolerance", Value::from("H7")),
            ("flute_length_mm", Value::from(38_i64)),
            ("overall_length_mm", Value::from(133_i64)),
            ("shank", Value::from("straight")),
            ("shank_diameter_mm", Value::from(10_i64)),
        ]),
        opts_g,
    )?);
    Ok(rows)
}

// py: tool_catalogue/data.py::taps @ fcf89c058a11
pub fn taps() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    let coarse: &[(PyNum, PyNum)] = &[
        (PyNum::Int(2), PyNum::Float(0.4)),
        (PyNum::Float(2.5), PyNum::Float(0.45)),
        (PyNum::Int(3), PyNum::Float(0.5)),
        (PyNum::Int(4), PyNum::Float(0.7)),
        (PyNum::Int(5), PyNum::Float(0.8)),
        (PyNum::Int(6), PyNum::Int(1)),
        (PyNum::Int(8), PyNum::Float(1.25)),
        (PyNum::Int(10), PyNum::Float(1.5)),
        (PyNum::Int(12), PyNum::Float(1.75)),
        (PyNum::Int(14), PyNum::Int(2)),
        (PyNum::Int(16), PyNum::Int(2)),
        (PyNum::Int(18), PyNum::Float(2.5)),
        (PyNum::Int(20), PyNum::Float(2.5)),
        (PyNum::Int(22), PyNum::Float(2.5)),
        (PyNum::Int(24), PyNum::Int(3)),
    ];
    let fine_for = |d: f64| -> &'static [PyNum] {
        match py_round0(d * 10.0).unwrap_or(0) {
            80 => &[PyNum::Int(1)],
            100 => &[PyNum::Int(1), PyNum::Float(1.25)],
            120 => &[PyNum::Float(1.25), PyNum::Float(1.5)],
            140 | 160 | 180 | 200 | 220 => &[PyNum::Float(1.5)],
            240 => &[PyNum::Int(2)],
            _ => &[],
        }
    };
    let shank_for = |d: f64| -> (PyNum, PyNum, i64) {
        match py_round0(d * 10.0).unwrap_or(0) {
            20 => (PyNum::Float(2.8), PyNum::Float(2.1), 45),
            25 => (PyNum::Float(2.8), PyNum::Float(2.1), 50),
            30 => (PyNum::Float(3.5), PyNum::Float(2.7), 56),
            40 => (PyNum::Float(4.5), PyNum::Float(3.4), 63),
            50 => (PyNum::Int(6), PyNum::Float(4.9), 70),
            60 => (PyNum::Int(6), PyNum::Float(4.9), 80),
            80 => (PyNum::Int(8), PyNum::Float(6.2), 90),
            100 => (PyNum::Int(10), PyNum::Int(8), 100),
            120 => (PyNum::Int(9), PyNum::Int(7), 110),
            140 => (PyNum::Int(11), PyNum::Int(9), 110),
            160 => (PyNum::Int(12), PyNum::Int(9), 110),
            180 => (PyNum::Int(14), PyNum::Int(11), 125),
            200 => (PyNum::Int(16), PyNum::Int(12), 140),
            220 => (PyNum::Int(18), PyNum::Float(14.5), 140),
            _ => (PyNum::Int(18), PyNum::Float(14.5), 160),
        }
    };

    for &(d, coarse_pitch) in coarse {
        let df = d.as_f64();
        let mut pitches = vec![coarse_pitch];
        pitches.extend_from_slice(fine_for(df));
        let (shank, square, oal) = shank_for(df);
        for pitch in pitches {
            let pf = pitch.as_f64();
            let is_fine = pf != coarse_pitch.as_f64();
            let standard = if is_fine && df >= 10.0 {
                "DIN 374"
            } else if df <= 10.0 {
                "DIN 371"
            } else {
                "DIN 376"
            };
            let thread = if is_fine {
                format!("M{}x{}", d.fmt_g(), pitch.fmt_g())
            } else {
                format!("M{}", d.fmt_g())
            };
            for (tap_type, hole) in [
                ("spiral_point", "through"),
                ("spiral_flute", "blind"),
                ("forming", "through"),
            ] {
                let drill = if tap_type != "forming" {
                    d.sub(pitch).round(2)
                } else {
                    PyNum::Float(py_round(df - 0.45 * pf, 2))
                };
                let code = format!("{standard} {thread} 6H {tap_type}");
                let mut opts = RowOptions::new(
                    "HSS-E",
                    &["P", "M", "K", "N"],
                    Some((250.0 + 45.0 * df) * if tap_type == "forming" { 1.4 } else { 1.0 }),
                    Some(&code),
                );
                opts.standard = Some(standard);
                opts.coating = Some(if tap_type != "forming" { "TiN" } else { "TiCN" });
                rows.push(row(
                    "tap",
                    &format!("{thread}-{tap_type}"),
                    &["tap"],
                    pmap(vec![
                        ("thread", Value::from(thread.clone())),
                        ("thread_diameter_mm", d.to_value()),
                        ("pitch_mm", pitch.to_value()),
                        ("tolerance", Value::from("6H")),
                        ("tap_type", Value::from(tap_type)),
                        ("hole_type", Value::from(hole)),
                        ("tap_drill_mm", drill.to_value()),
                        ("shank_diameter_mm", shank.to_value()),
                        ("square_mm", square.to_value()),
                        ("overall_length_mm", Value::from(oal)),
                        (
                            "thread_length_mm",
                            Value::from(py_round(2.5 * pf + df * 0.6, 1)),
                        ),
                    ]),
                    opts,
                )?);
            }
        }
    }

    for (size, major, tpi, drill) in [
        ("1/8", 9.728_f64, 28.0_f64, 8.8_f64),
        ("1/4", 13.157, 19.0, 11.8),
        ("3/8", 16.662, 19.0, 15.25),
        ("1/2", 20.955, 14.0, 19.0),
        ("3/4", 26.441, 14.0, 24.5),
        ("1", 33.249, 11.0, 30.75),
    ] {
        for (tap_type, hole) in [("spiral_point", "through"), ("spiral_flute", "blind")] {
            let thread = format!("G{size}");
            let code = format!("ISO 228 {thread} {tap_type}");
            let mut opts = RowOptions::new(
                "HSS-E",
                &["P", "M", "K", "N"],
                Some(600.0 + 60.0 * major),
                Some(&code),
            );
            opts.standard = Some("ISO 228");
            opts.coating = Some("TiN");
            rows.push(row(
                "tap",
                &format!("g{size}-{tap_type}"),
                &["tap"],
                pmap(vec![
                    ("thread", Value::from(thread)),
                    ("thread_diameter_mm", Value::from(major)),
                    ("pitch_mm", Value::from(_tpi(tpi))),
                    ("tolerance", Value::from("ISO 228")),
                    ("tap_type", Value::from(tap_type)),
                    ("hole_type", Value::from(hole)),
                    ("tap_drill_mm", Value::from(drill)),
                    (
                        "overall_length_mm",
                        Value::from(py_round0(60.0 + 3.0 * major)?),
                    ),
                    ("thread_length_mm", Value::from(py_round(0.9 * major, 1))),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

// ---------------------------------------------------------------------------------------------- lathe tool holding

// py: tool_catalogue/data.py::lathe_holding @ e86535e6fd0d
pub fn lathe_holding() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for bore in [8_i64, 10, 12, 16, 20, 25, 32] {
        let code = format!("OD40-ID{bore}");
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(650.0), Some(&code));
        rows.push(row(
            "boring_bar_sleeve",
            &code,
            &["bore", "thread_internal", "groove_internal", "drill"],
            pmap(vec![
                ("outer_diameter_mm", Value::from(40_i64)),
                ("bore_mm", Value::from(bore)),
                ("length_mm", Value::from(80_i64)),
            ]),
            opts,
        )?);
    }
    for (outer, inner) in [
        ("OD40", "MT4"),
        ("OD40", "MT3"),
        ("OD40", "MT2"),
        ("MT4", "MT3"),
        ("MT4", "MT2"),
        ("MT3", "MT2"),
        ("MT3", "MT1"),
        ("MT2", "MT1"),
    ] {
        let code = format!("{outer}-{inner}");
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(450.0), Some(&code));
        rows.push(row(
            "morse_sleeve",
            &code,
            &["drill", "ream", "center_drill"],
            pmap(vec![
                ("outer", Value::from(outer)),
                ("inner", Value::from(inner)),
            ]),
            opts,
        )?);
    }
    for (lo, hi, taper, keyless, price, body, length) in [
        (
            PyNum::Float(0.5),
            8_i64,
            "B16",
            false,
            700_i64,
            36_i64,
            62_i64,
        ),
        (PyNum::Int(1), 13, "JT6", true, 1600, 50, 88),
        (PyNum::Int(1), 13, "JT6", false, 900, 53, 85),
        (PyNum::Int(1), 16, "B16", true, 2200, 57, 100),
        (PyNum::Int(3), 16, "JT3", false, 1100, 57, 100),
    ] {
        let code = format!(
            "Drill chuck {}-{hi} {taper}{}",
            lo.fmt_g(),
            if keyless { " keyless" } else { "" }
        );
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(price as f64), Some(&code));
        rows.push(row(
            "drill_chuck",
            &code,
            &["drill", "center_drill", "ream"],
            pmap(vec![
                ("range_min_mm", lo.to_value()),
                ("range_max_mm", Value::from(hi)),
                ("taper", Value::from(taper)),
                ("keyless", Value::Bool(keyless)),
                ("body_diameter_mm", Value::from(body)),
                ("body_length_mm", Value::from(length)),
            ]),
            opts,
        )?);
    }
    for mt in ["MT2", "MT3", "MT4"] {
        for chuck in ["JT6", "B16", "JT3"] {
            let code = format!("{mt}-{chuck}");
            let opts = RowOptions::new("steel", ALL_GROUPS, Some(350.0), Some(&code));
            rows.push(row(
                "drill_arbor",
                &code,
                &["drill"],
                pmap(vec![
                    ("taper_from", Value::from(mt)),
                    ("taper_to", Value::from(chuck)),
                ]),
                opts,
            )?);
        }
    }
    for (size, fit) in [
        ("ER16", "OD40"),
        ("ER25", "OD40"),
        ("ER32", "OD40"),
        ("ER25", "MT4"),
        ("ER32", "MT4"),
    ] {
        let code = format!("{fit}-{size} collet chuck");
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(1800.0), Some(&code));
        rows.push(row(
            "er_collet_chuck",
            &code,
            &["drill", "ream", "tap"],
            pmap(vec![
                ("er_size", Value::from(size)),
                ("fit", Value::from(fit)),
            ]),
            opts,
        )?);
    }
    for (size, lo_n, hi_n) in [
        ("ER16", 1_i64, 11_i64),
        ("ER25", 2, 17),
        ("ER32", 3, 21),
        ("ER40", 4, 27),
    ] {
        for nominal in lo_n..hi_n {
            let code = format!("{size} {nominal}");
            let rmin = if (nominal - 1) as f64 >= 0.5 {
                PyNum::Int(nominal - 1)
            } else {
                PyNum::Float(0.5)
            };
            let opts = RowOptions::new("steel", ALL_GROUPS, Some(300.0), Some(&code));
            rows.push(row(
                "er_collet",
                &code,
                &["drill", "ream", "tap", "mill_side"],
                pmap(vec![
                    ("er_size", Value::from(size)),
                    ("nominal_mm", Value::from(nominal)),
                    ("range_min_mm", rmin.to_value()),
                    ("range_max_mm", Value::from(nominal)),
                    ("runout_mm", Value::from(0.008_f64)),
                ]),
                opts,
            )?);
        }
    }
    for taper in ["MT3", "MT4", "MT5"] {
        let code = format!("Live centre {taper}");
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(2500.0), Some(&code));
        rows.push(row(
            "live_centre",
            &code,
            &[],
            pmap(vec![
                ("taper", Value::from(taper)),
                ("point_angle_deg", Value::from(60_i64)),
            ]),
            opts,
        )?);
    }
    Ok(rows)
}

// ---------------------------------------------------------------------------------------------- VMC

// py: tool_catalogue/data.py::_shank @ 9b75e165609f
pub fn _shank(d: f64) -> i64 {
    if d < 4.0 {
        4
    } else if d <= 6.0 {
        6
    } else if d <= 8.0 {
        8
    } else if d <= 10.0 {
        10
    } else if d <= 12.0 {
        12
    } else if d <= 16.0 {
        16
    } else if d <= 20.0 {
        20
    } else {
        25
    }
}

// py: tool_catalogue/data.py::end_mills @ 25601caeab9b
pub fn end_mills() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    let sizes = [
        PyNum::Int(1),
        PyNum::Float(1.5),
        PyNum::Int(2),
        PyNum::Float(2.5),
        PyNum::Int(3),
        PyNum::Int(4),
        PyNum::Int(5),
        PyNum::Int(6),
        PyNum::Int(8),
        PyNum::Int(10),
        PyNum::Int(12),
        PyNum::Int(14),
        PyNum::Int(16),
        PyNum::Int(18),
        PyNum::Int(20),
        PyNum::Int(25),
    ];
    for d in sizes {
        let df = d.as_f64();
        let dg = d.fmt_g();
        let shank = _shank(df);
        for flutes in [2_i64, 3, 4] {
            for (reach, factor) in [("standard", 1.0_f64), ("long", 1.6)] {
                let loc = if reach == "standard" {
                    PyNum::Float(py_round(2.5 * df, 1))
                } else {
                    d.mul_i64(4).round(1)
                };
                let oal = py_round0((loc.as_f64() + 2.5 * (shank as f64) + 20.0).max(50.0))?;
                let code = format!(
                    "Carbide end mill {flutes}F D{dg}{}",
                    if reach == "long" { " long" } else { "" }
                );
                let mgs: &[&str] = if flutes > 2 {
                    &["P", "M", "K", "N", "H"]
                } else {
                    &["N", "P"]
                };
                let mut opts = RowOptions::new(
                    "carbide",
                    mgs,
                    Some(factor * 30.0 * df.max(2.0).powf(1.6)),
                    Some(&code),
                );
                opts.coating = if flutes > 2 { Some("AlTiN") } else { None };
                rows.push(row(
                    "end_mill",
                    &format!("carbide-{flutes}f-{dg}-{reach}"),
                    &["mill_side", "mill_slot", "mill_profile"],
                    pmap(vec![
                        ("diameter_mm", d.to_value()),
                        ("flutes", Value::from(flutes)),
                        ("length_of_cut_mm", loc.to_value()),
                        ("reach_mm", loc.to_value()),
                        ("shank_diameter_mm", Value::from(shank)),
                        ("overall_length_mm", Value::from(oal)),
                        (
                            "helix_angle_deg",
                            Value::from(if flutes < 4 { 35_i64 } else { 40 }),
                        ),
                        ("centre_cutting", Value::Bool(true)),
                        ("max_hardness_hrc", Value::from(55_i64)),
                        (
                            "ramp_angle_deg",
                            Value::from(if flutes == 2 { 15_i64 } else { 5 }),
                        ),
                    ]),
                    opts,
                )?);
            }
        }
        if df >= 3.0 {
            let loc = d.mul_i64(2).add_i64(5).round(1);
            let oal = py_round0(4.0 * df + 50.0)?;
            let code = format!("HSS end mill 4F D{dg}");
            let opts = RowOptions::new(
                "HSS-Co",
                &["P", "K", "N"],
                Some(150.0 + 30.0 * df),
                Some(&code),
            );
            rows.push(row(
                "end_mill",
                &format!("hss-4f-{dg}"),
                &["mill_side", "mill_slot", "mill_profile"],
                pmap(vec![
                    ("diameter_mm", d.to_value()),
                    ("flutes", Value::from(4_i64)),
                    ("length_of_cut_mm", loc.to_value()),
                    ("reach_mm", loc.to_value()),
                    ("shank_diameter_mm", Value::from(shank)),
                    ("overall_length_mm", Value::from(oal)),
                    ("helix_angle_deg", Value::from(30_i64)),
                    ("centre_cutting", Value::Bool(true)),
                    ("ramp_angle_deg", Value::from(5_i64)),
                ]),
                opts,
            )?);
        }
        if (1.0..=12.0).contains(&df) {
            // Industrial relieved-neck carbide long-neck end mills:
            // D1..D2.5: 3D/4D/6D; D3..D12: 3D/4D/6D/8D/10D with strictly monotonic pricing so
            // stub/shorter-neck reaches always win over slender deep-reach cutters.
            let reaches: &[i64] = if df >= 3.0 {
                &[3, 4, 6, 8, 10]
            } else {
                &[3, 4, 6]
            };
            for &neck_reach in reaches {
                let code = format!("Long-neck end mill D{dg} reach {neck_reach}D");
                let mult_price = match neck_reach {
                    ..=3 => 1.9,
                    4 => 2.1,
                    5..=6 => 2.4,
                    7..=8 => 2.9,
                    _ => 3.5,
                };
                let mut opts = RowOptions::new(
                    "carbide",
                    &["P", "M", "K", "N", "H"],
                    Some(mult_price * 30.0 * df.max(2.0).powf(1.6)),
                    Some(&code),
                );
                opts.coating = Some("AlTiN");
                rows.push(row(
                    "end_mill",
                    &format!("long-neck-{dg}-{neck_reach}d"),
                    &["mill_side", "mill_slot"],
                    pmap(vec![
                        ("diameter_mm", d.to_value()),
                        ("flutes", Value::from(2_i64)),
                        ("length_of_cut_mm", Value::from(py_round(1.5 * df, 1))),
                        ("reach_mm", d.mul_i64(neck_reach).to_value()),
                        ("neck_diameter_mm", Value::from(py_round(0.92 * df, 2))),
                        ("shank_diameter_mm", Value::from(shank.max(4))),
                        (
                            "overall_length_mm",
                            Value::from(py_round0((neck_reach as f64) * df + 50.0)?),
                        ),
                        ("centre_cutting", Value::Bool(true)),
                        ("max_hardness_hrc", Value::from(60_i64)),
                    ]),
                    opts,
                )?);
            }
        } else if (14.0..=25.0).contains(&df) {
            // Heavy-plate relieved-neck 4-flute carbide end mills for deep bores and tall pockets.
            for (neck_reach, mult_price) in [(5_i64, 2.3_f64), (8, 3.1)] {
                let code = format!("Long-neck end mill 4F D{dg} reach {neck_reach}D");
                let mut opts = RowOptions::new(
                    "carbide",
                    &["P", "M", "K", "N", "H"],
                    Some(mult_price * 30.0 * df.powf(1.6)),
                    Some(&code),
                );
                opts.coating = Some("AlTiN");
                rows.push(row(
                    "end_mill",
                    &format!("long-neck-{dg}-{neck_reach}d"),
                    &["mill_side", "mill_slot", "mill_profile"],
                    pmap(vec![
                        ("diameter_mm", d.to_value()),
                        ("flutes", Value::from(4_i64)),
                        ("length_of_cut_mm", Value::from(py_round(2.0 * df, 1))),
                        ("reach_mm", d.mul_i64(neck_reach).to_value()),
                        ("neck_diameter_mm", Value::from(py_round(0.92 * df, 2))),
                        ("shank_diameter_mm", Value::from(shank)),
                        (
                            "overall_length_mm",
                            Value::from(py_round0((neck_reach as f64) * df + 55.0)?),
                        ),
                        ("centre_cutting", Value::Bool(true)),
                        ("max_hardness_hrc", Value::from(58_i64)),
                    ]),
                    opts,
                )?);
            }
        }
    }
    for d in [1_i64, 2, 3, 4, 5, 6, 8, 10, 12, 16, 20] {
        let df = d as f64;
        let shank = _shank(df);
        let code = format!("Ball nose 2F R{}", fmt_g_f64(df / 2.0));
        let mut opts = RowOptions::new(
            "carbide",
            &["P", "M", "K", "N", "H"],
            Some(1.2 * 30.0 * df.max(2.0).powf(1.6)),
            Some(&code),
        );
        opts.coating = Some("AlTiN");
        rows.push(row(
            "ball_end_mill",
            &format!("2f-{d}"),
            &["mill_profile"],
            pmap(vec![
                ("diameter_mm", Value::from(d)),
                ("flutes", Value::from(2_i64)),
                ("corner_radius_mm", Value::from(df / 2.0)),
                ("length_of_cut_mm", Value::from(py_round(1.5 * df, 1))),
                ("reach_mm", Value::from(2 * d)),
                ("shank_diameter_mm", Value::from(shank)),
                ("overall_length_mm", Value::from((4 * d + 40).max(50))),
                ("centre_cutting", Value::Bool(true)),
                ("max_hardness_hrc", Value::from(55_i64)),
            ]),
            opts,
        )?);
        if (2..=12).contains(&d) {
            for (neck_reach, factor) in [(4_i64, 1.8_f64), (6, 2.4)] {
                let code = format!(
                    "Long-neck ball nose 2F R{} reach {neck_reach}D",
                    fmt_g_f64(df / 2.0)
                );
                let mut opts = RowOptions::new(
                    "carbide",
                    &["P", "M", "K", "N", "H"],
                    Some(factor * 30.0 * df.max(2.0).powf(1.6)),
                    Some(&code),
                );
                opts.coating = Some("AlTiN");
                rows.push(row(
                    "ball_end_mill",
                    &format!("long-neck-{d}-{neck_reach}d"),
                    &["mill_profile"],
                    pmap(vec![
                        ("diameter_mm", Value::from(d)),
                        ("flutes", Value::from(2_i64)),
                        ("corner_radius_mm", Value::from(df / 2.0)),
                        ("length_of_cut_mm", Value::from(py_round(1.5 * df, 1))),
                        ("reach_mm", Value::from(neck_reach * d)),
                        ("neck_diameter_mm", Value::from(py_round(0.92 * df, 2))),
                        ("shank_diameter_mm", Value::from(shank.max(4))),
                        (
                            "overall_length_mm",
                            Value::from(py_round0((neck_reach as f64) * df + 50.0)?),
                        ),
                        ("centre_cutting", Value::Bool(true)),
                        ("max_hardness_hrc", Value::from(60_i64)),
                    ]),
                    opts,
                )?);
            }
        }
    }
    for d in [4_i64, 6, 8, 10, 12, 16, 20] {
        let df = d as f64;
        let shank = _shank(df);
        for r in [0.2_f64, 0.5, 1.0, 2.0] {
            if r >= df / 4.0 {
                continue;
            }
            let rg = fmt_g_f64(r);
            for (series, factor) in [("standard", 1.0_f64), ("long", 1.6)] {
                let (id_suffix, name_suffix, loc, oal) = if series == "standard" {
                    (
                        String::new(),
                        "",
                        py_round(2.5 * df, 1),
                        (5 * d + 30).max(50),
                    )
                } else {
                    let l = py_round(4.0 * df, 1);
                    let o = py_round0((l + 2.5 * (shank as f64) + 20.0).max(55.0))?;
                    ("-long".to_string(), " long", l, o)
                };
                let code = format!("Corner radius 4F D{d} R{rg}{name_suffix}");
                let mut opts = RowOptions::new(
                    "carbide",
                    &["P", "M", "K", "H"],
                    Some(factor * 1.15 * 30.0 * df.powf(1.6)),
                    Some(&code),
                );
                opts.coating = Some("AlTiN");
                rows.push(row(
                    "corner_radius_end_mill",
                    &format!("4f-{d}-r{rg}{id_suffix}"),
                    &["mill_side", "mill_slot", "mill_profile"],
                    pmap(vec![
                        ("diameter_mm", Value::from(d)),
                        ("flutes", Value::from(4_i64)),
                        ("corner_radius_mm", Value::from(r)),
                        ("length_of_cut_mm", Value::from(loc)),
                        ("reach_mm", Value::from(loc)),
                        ("shank_diameter_mm", Value::from(shank)),
                        ("overall_length_mm", Value::from(oal)),
                        ("centre_cutting", Value::Bool(true)),
                        ("max_hardness_hrc", Value::from(55_i64)),
                    ]),
                    opts,
                )?);
            }
        }
    }
    for d in [6_i64, 8, 10, 12, 16, 20, 25] {
        let df = d as f64;
        for (material, factor) in [("HSS-Co", None), ("carbide", Some(1.3_f64))] {
            let code = format!("Roughing end mill {material} D{d}");
            let price = match factor {
                None => (250 + 40 * d) as f64,
                Some(f) => f * 30.0 * df.powf(1.6),
            };
            let mgs: &[&str] = if material == "HSS-Co" {
                &["P", "K", "N"]
            } else {
                &["P", "M", "K"]
            };
            let mut opts = RowOptions::new(material, mgs, Some(price), Some(&code));
            opts.standard = Some("DIN 844");
            rows.push(row(
                "roughing_end_mill",
                &format!("{material}-{d}"),
                &["mill_side", "mill_slot"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("flutes", Value::from(if d < 10 { 3_i64 } else { 4 })),
                    ("length_of_cut_mm", Value::from(2 * d + 5)),
                    ("reach_mm", Value::from(2 * d + 5)),
                    ("shank_diameter_mm", Value::from(_shank(df))),
                    ("overall_length_mm", Value::from(4 * d + 50)),
                    ("centre_cutting", Value::Bool(material == "carbide")),
                    ("helix_angle_deg", Value::from(30_i64)),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::special_cutters @ e350ded4b6a4
pub fn special_cutters() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for d in [6_i64, 8, 10, 12, 16] {
        let df = d as f64;
        for angle in [60_i64, 90, 120] {
            let code = format!("Chamfer mill D{d} {angle}");
            let mut opts = RowOptions::new(
                "carbide",
                &["P", "M", "K", "N"],
                Some((600 + 70 * d) as f64),
                Some(&code),
            );
            opts.coating = Some("TiAlN");
            rows.push(row(
                "chamfer_mill",
                &format!("{d}-{angle}"),
                &["chamfer", "spot"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("angle_deg", Value::from(angle)),
                    ("tip_diameter_mm", Value::from(py_round(df * 0.1, 1))),
                    (
                        "max_chamfer_mm",
                        Value::from(py_round((df - df * 0.1) / 2.0, 2)),
                    ),
                    ("shank_diameter_mm", Value::from(d)),
                    (
                        "overall_length_mm",
                        Value::from(if d < 12 { 60_i64 } else { 75 }),
                    ),
                ]),
                opts,
            )?);
        }
    }
    for (slot, d, width, neck, reach) in [
        (8_i64, PyNum::Float(14.5), 7_i64, 7_i64, 18_i64),
        (10, PyNum::Int(16), 7, 8, 20),
        (12, PyNum::Int(21), 9, 10, 25),
        (14, PyNum::Int(25), 11, 12, 30),
        (18, PyNum::Int(32), 14, 15, 37),
        (22, PyNum::Int(40), 18, 19, 45),
    ] {
        let code = format!("T-slot cutter DIN851 {slot}");
        let opts = RowOptions::new(
            "HSS-Co",
            &["P", "K", "N"],
            Some(900.0 + 60.0 * d.as_f64()),
            Some(&code),
        );
        rows.push(row(
            "t_slot_cutter",
            &format!("din851-{slot}"),
            &["mill_slot"],
            pmap(vec![
                ("diameter_mm", d.to_value()),
                ("width_mm", Value::from(width)),
                ("neck_diameter_mm", Value::from(neck)),
                ("reach_mm", Value::from(reach)),
                ("slot_width_mm", Value::from(slot)),
                (
                    "shank_diameter_mm",
                    Value::from(if d.as_f64() < 25.0 { 16_i64 } else { 20 }),
                ),
                ("overall_length_mm", Value::from(70 + reach)),
            ]),
            opts,
        )?);
    }
    for d in [16_i64, 20, 25, 32] {
        let df = d as f64;
        for angle in [45_i64, 60] {
            let code = format!("Dovetail cutter D{d} {angle}");
            let mut opts = RowOptions::new(
                "HSS-Co",
                &["P", "K", "N"],
                Some((900 + 50 * d) as f64),
                Some(&code),
            );
            opts.standard = Some("DIN 1833");
            rows.push(row(
                "dovetail_cutter",
                &format!("{d}-{angle}"),
                &["mill_side"],
                pmap(vec![
                    ("diameter_mm", Value::from(d)),
                    ("angle_deg", Value::from(angle)),
                    ("height_mm", Value::from(py_round(df * 0.3, 1))),
                    (
                        "shank_diameter_mm",
                        Value::from(if d < 25 { 12_i64 } else { 16 }),
                    ),
                    ("overall_length_mm", Value::from(60 + d)),
                ]),
                opts,
            )?);
        }
    }
    for (d, lo, hi, hole) in [
        (3.8_f64, 0.5_f64, 1.0_f64, 5_i64),
        (5.8, 0.75, 1.5, 7),
        (9.6, 1.0, 2.0, 12),
        (12.6, 1.5, 3.0, 16),
    ] {
        let dg = fmt_g_f64(d);
        let code = format!("Thread mill single tooth D{dg}");
        let mut opts = RowOptions::new(
            "carbide",
            &["P", "M", "K", "N", "H"],
            Some(2500.0 + 250.0 * d),
            Some(&code),
        );
        opts.coating = Some("TiAlN");
        rows.push(row(
            "thread_mill",
            &format!("single-{dg}"),
            &["thread_mill"],
            pmap(vec![
                ("profile", Value::from("metric60")),
                ("single_tooth", Value::Bool(true)),
                ("pitch_min_mm", Value::from(lo)),
                ("pitch_max_mm", Value::from(hi)),
                ("diameter_mm", Value::from(d)),
                ("cutting_length_mm", Value::from(py_round0(2.5 * d)?)),
                ("min_hole_mm", Value::from(hole)),
                ("shank_diameter_mm", Value::from(_shank(d))),
                (
                    "overall_length_mm",
                    Value::from(if d < 8.0 { 60_i64 } else { 75 }),
                ),
            ]),
            opts,
        )?);
    }
    for (thread, pitch, d) in [
        ("M6", 1.0_f64, 4.8_f64),
        ("M8", 1.25, 6.0),
        ("M10", 1.5, 8.0),
        ("M12", 1.75, 9.5),
        ("M16", 2.0, 12.0),
        ("M20", 2.5, 16.0),
    ] {
        let nom: i64 = thread[1..].parse().unwrap_or(0);
        let code = format!("Thread mill full profile {thread}");
        let mut opts = RowOptions::new(
            "carbide",
            &["P", "M", "K", "N"],
            Some(3000.0 + 300.0 * d),
            Some(&code),
        );
        opts.coating = Some("TiAlN");
        rows.push(row(
            "thread_mill",
            &format!("full-{thread}"),
            &["thread_mill"],
            pmap(vec![
                ("profile", Value::from("metric60")),
                ("single_tooth", Value::Bool(false)),
                ("pitch_mm", Value::from(pitch)),
                ("diameter_mm", Value::from(d)),
                ("cutting_length_mm", Value::from(2 * nom)),
                ("min_hole_mm", Value::from((nom as f64) - pitch)),
                ("shank_diameter_mm", Value::from(_shank(d))),
                (
                    "overall_length_mm",
                    Value::from(if d < 8.0 { 60_i64 } else { 75 }),
                ),
            ]),
            opts,
        )?);
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::indexable_mills @ 33d88bc337ac
pub fn indexable_mills() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for (d, pockets, seat, ap) in [
        (16_i64, 2_i64, "AP11", 10_i64),
        (20, 3, "AP11", 10),
        (25, 3, "AP11", 10),
        (32, 4, "AP16", 15),
        (40, 5, "AP16", 15),
        (50, 5, "AP16", 15),
        (63, 6, "AP16", 15),
    ] {
        let code = if seat == "AP11" {
            format!("BAP300R-{d}")
        } else {
            format!("BAP400R-{d}")
        };
        let opts = RowOptions::new(
            "steel",
            ALL_GROUPS,
            Some((1800 + 90 * d) as f64),
            Some(&code),
        );
        rows.push(row(
            "shoulder_mill",
            &code,
            &["mill_side", "mill_face", "mill_slot"],
            pmap(vec![
                ("diameter_mm", Value::from(d)),
                ("pockets", Value::from(pockets)),
                ("approach_angle_deg", Value::from(90_i64)),
                ("max_depth_mm", Value::from(ap)),
                ("insert_seat", Value::from(seat)),
                (
                    "shank_diameter_mm",
                    if d <= 32 { Value::from(d) } else { Value::Null },
                ),
                (
                    "arbor_bore_mm",
                    if d >= 40 {
                        Value::from(22_i64)
                    } else {
                        Value::Null
                    },
                ),
            ]),
            opts,
        )?);
    }
    for (d, pockets, arbor) in [
        (50_i64, 4_i64, 22_i64),
        (63, 5, 22),
        (80, 6, 27),
        (100, 7, 32),
        (125, 8, 40),
    ] {
        let code = format!("KM12 face mill 45 D{d}");
        let opts = RowOptions::new(
            "steel",
            ALL_GROUPS,
            Some((3000 + 60 * d) as f64),
            Some(&code),
        );
        rows.push(row(
            "face_mill",
            &code,
            &["mill_face"],
            pmap(vec![
                ("diameter_mm", Value::from(d)),
                ("pockets", Value::from(pockets)),
                ("approach_angle_deg", Value::from(45_i64)),
                ("max_depth_mm", Value::from(6_i64)),
                ("insert_seat", Value::from("SE12")),
                ("arbor_bore_mm", Value::from(arbor)),
            ]),
            opts,
        )?);
    }
    for (d, pockets, shank) in [
        (16_i64, 2_i64, Some(16_i64)),
        (20, 3, Some(20)),
        (25, 3, Some(25)),
        (32, 4, Some(32)),
        (40, 4, None),
        (50, 5, None),
        (63, 6, None),
    ] {
        let code = format!("High-feed mill D{d}");
        let opts = RowOptions::new(
            "steel",
            &["P", "M", "K", "H"],
            Some((3500 + 80 * d) as f64),
            Some(&code),
        );
        rows.push(row(
            "high_feed_mill",
            &code,
            &["mill_face", "mill_slot"],
            pmap(vec![
                ("diameter_mm", Value::from(d)),
                ("pockets", Value::from(pockets)),
                ("approach_angle_deg", Value::from(15_i64)),
                ("max_depth_mm", Value::from(1.0_f64)),
                ("insert_seat", Value::from("LN03")),
                (
                    "shank_diameter_mm",
                    shank.map(Value::from).unwrap_or(Value::Null),
                ),
                (
                    "arbor_bore_mm",
                    if shank.is_none() {
                        Value::from(22_i64)
                    } else {
                        Value::Null
                    },
                ),
            ]),
            opts,
        )?);
    }
    for (code, seat, radius) in [
        ("APMT1135PDER", "AP11", 0.8_f64),
        ("APMT1604PDER", "AP16", 0.8),
        ("SEKT1204AFTN", "SE12", 1.2),
        ("LNMU0303ZER", "LN03", 0.8),
    ] {
        let edges = if code.starts_with("SE") || code.starts_with("LN") {
            4_i64
        } else {
            2
        };
        for group in ["P", "M", "K", "N"] {
            let mg = [group];
            let mut opts = RowOptions::new("carbide", &mg, Some(1800.0), Some(code));
            opts.coating = Some("PVD TiAlN");
            opts.pack_qty = 10;
            rows.push(row(
                "milling_insert",
                &format!("{code}-{group}"),
                &["mill_side", "mill_face"],
                pmap(vec![
                    ("insert_code", Value::from(code)),
                    ("corner_radius_mm", Value::from(radius)),
                    ("insert_seat", Value::from(seat)),
                    ("cutting_edges", Value::from(edges)),
                ]),
                opts,
            )?);
        }
    }
    for (lo, hi, step) in [(6_i64, 50_i64, 0.01_f64), (8, 280, 0.01)] {
        let code = format!("Boring head {lo}-{hi}");
        let opts = RowOptions::new(
            "steel",
            ALL_GROUPS,
            Some(if hi < 100 { 6000.0 } else { 14000.0 }),
            Some(&code),
        );
        rows.push(row(
            "boring_head",
            &code,
            &["bore"],
            pmap(vec![
                ("range_min_mm", Value::from(lo)),
                ("range_max_mm", Value::from(hi)),
                ("step_mm", Value::from(step)),
            ]),
            opts,
        )?);
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::bt40_holders @ 3ffd9d5744f3
pub fn bt40_holders() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    let with_base = |entries: Vec<(&str, Value)>| -> JsonMap<String, Value> {
        let mut m = pmap(vec![
            ("pull_stud_angle_deg", Value::from(45_i64)),
            ("max_rpm", Value::from(20000_i64)),
            ("balance", Value::from("G2.5 at 25000 rpm")),
        ]);
        for (k, v) in entries {
            m.insert(k.to_string(), v);
        }
        m
    };

    for (size, lo, hi) in [
        ("ER16", 1_i64, 10_i64),
        ("ER25", 1, 16),
        ("ER32", 2, 20),
        ("ER40", 3, 26),
    ] {
        for gauge in [70_i64, 100] {
            let code = format!("BT40-{size}-{gauge}");
            let opts = RowOptions::new(
                "steel",
                ALL_GROUPS,
                Some((1700 + 3 * gauge) as f64),
                Some(&code),
            );
            rows.push(row(
                "bt40_holder",
                &code,
                &["mill_side", "drill", "ream", "tap"],
                with_base(vec![
                    ("type", Value::from("er_chuck")),
                    ("size", Value::from(size)),
                    ("gauge_length_mm", Value::from(gauge)),
                    ("range_min_mm", Value::from(lo)),
                    ("range_max_mm", Value::from(hi)),
                ]),
                opts,
            )?);
        }
    }
    for d in [6_i64, 8, 10, 12, 14, 16, 20, 25, 32] {
        let code = format!("BT40-SLA{d}-90");
        let mut opts = RowOptions::new("steel", ALL_GROUPS, Some(1800.0), Some(&code));
        opts.standard = Some("DIN 6535 HB");
        rows.push(row(
            "bt40_holder",
            &code,
            &["mill_side", "drill"],
            with_base(vec![
                ("type", Value::from("side_lock")),
                ("size", Value::from(d.to_string())),
                ("gauge_length_mm", Value::from(90_i64)),
                ("range_min_mm", Value::from(d)),
                ("range_max_mm", Value::from(d)),
            ]),
            opts,
        )?);
    }
    for arbor in [16_i64, 22, 27, 32, 40] {
        let code = format!("BT40-FMB{arbor}-60");
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(2200.0), Some(&code));
        rows.push(row(
            "bt40_holder",
            &code,
            &["mill_face"],
            with_base(vec![
                ("type", Value::from("shell_mill_arbor")),
                ("size", Value::from(arbor.to_string())),
                ("gauge_length_mm", Value::from(60_i64)),
            ]),
            opts,
        )?);
    }
    for mt in ["MT1", "MT2", "MT3", "MT4"] {
        let code = format!("BT40-{mt}");
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(1900.0), Some(&code));
        rows.push(row(
            "bt40_holder",
            &code,
            &["drill", "ream"],
            with_base(vec![
                ("type", Value::from("morse")),
                ("size", Value::from(mt)),
                ("gauge_length_mm", Value::from(120_i64)),
            ]),
            opts,
        )?);
    }
    for (lo, hi) in [(1_i64, 13_i64), (3, 16)] {
        let code = format!("BT40-APU{hi}");
        let opts = RowOptions::new("steel", ALL_GROUPS, Some(3500.0), Some(&code));
        rows.push(row(
            "bt40_holder",
            &code,
            &["drill", "center_drill"],
            with_base(vec![
                ("type", Value::from("drill_chuck")),
                ("size", Value::from(format!("APU{hi}"))),
                ("gauge_length_mm", Value::from(110_i64)),
                ("range_min_mm", Value::from(lo)),
                ("range_max_mm", Value::from(hi)),
            ]),
            opts,
        )?);
    }
    for (kind, lo, hi) in [
        ("rigid", 3_i64, 12_i64),
        ("rigid", 8, 20),
        ("floating", 3, 12),
        ("floating", 8, 20),
    ] {
        let code = format!("BT40 tapping {kind} M{lo}-M{hi}");
        let opts = RowOptions::new(
            "steel",
            ALL_GROUPS,
            Some(if kind == "floating" { 4500.0 } else { 3000.0 }),
            Some(&code),
        );
        rows.push(row(
            "bt40_holder",
            &code,
            &["tap"],
            with_base(vec![
                ("type", Value::from("tapping")),
                ("size", Value::from(kind)),
                ("gauge_length_mm", Value::from(100_i64)),
                ("range_min_mm", Value::from(lo)),
                ("range_max_mm", Value::from(hi)),
            ]),
            opts,
        )?);
    }
    let code = "BT40-NBH2084";
    let opts = RowOptions::new("steel", ALL_GROUPS, Some(4000.0), Some(code));
    rows.push(row(
        "bt40_holder",
        code,
        &["bore"],
        with_base(vec![
            ("type", Value::from("boring_head")),
            ("size", Value::from("NBH2084")),
            ("gauge_length_mm", Value::from(100_i64)),
        ]),
        opts,
    )?);
    Ok(rows)
}

fn owned_source(key: &str) -> String {
    match key {
        "tdc" => "https://www.imc-companies.com/taegutec/ttkCatalog/Family.aspx?fnum=10329&mapp=TG&GFSTYP=M".to_string(),
        "tter" => "https://www.imc-companies.com/taegutec/ttkCatalog/Family.aspx?fnum=649&mapp=TG&GFSTYP=M".to_string(),
        "ttir" => "https://www.imc-companies.com/taegutec/ttkCatalog/Family.aspx?fnum=657&mapp=TG&GFSTYP=M".to_string(),
        "pdjn" => "https://www.imc-companies.com/taegutec/ttkCatalog/Family.aspx?fnum=124&mapp=IS&GFSTYP=M".to_string(),
        "mdjn" => "https://www.imc-companies.com/taegutec/ttkCatalog/Family.aspx?fnum=112&mapp=IS&GFSTYP=M".to_string(),
        "dnmg" => "https://www.imc-companies.com/taegutec/ttkCatalog/Family.aspx?fnum=103&mapp=IS&GFSTYP=M".to_string(),
        "tpgh" => "https://mitsubishicarbide.net/mmus/enus/turning_inserts/no_srs/20045758".to_string(),
        "pcbnr" => "https://www.zedaro.com/products/0710426".to_string(),
        _ => String::new(),
    }
}

// py: tool_catalogue/data.py::owned_tool_rows @ 8f4e4119134f
pub fn owned_tool_rows() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();

    let mut opts_tdc = RowOptions::new("carbide", GROUPS_STEEL, Some(4500.0), Some("TDC 3 TT9080"));
    opts_tdc.coating = Some("PVD");
    opts_tdc.pack_qty = 10;
    opts_tdc.extra = vec![
        ("dimension_source", Value::from(owned_source("tdc"))),
        ("dimension_basis", Value::from("maker catalogue")),
    ];
    rows.push(row(
        "grooving_insert",
        "TDC 3",
        &["groove_external", "groove_internal", "partoff"],
        pmap(vec![
            ("insert_code", Value::from("TDC 3")),
            ("width_mm", Value::from(3.0_f64)),
            ("corner_radius_mm", Value::from(0.2_f64)),
            ("profile", Value::from("square")),
            ("cutting_edges", Value::from(2_i64)),
            ("insert_seat", Value::from("TDC3")),
        ]),
        opts_tdc,
    )?);

    for hand in ["R", "L"] {
        let code = format!("TTE{hand} 2525-3T20");
        let mut opts = RowOptions::new("steel", ALL_GROUPS, Some(4500.0), Some(&code));
        opts.extra = vec![
            ("dimension_source", Value::from(owned_source("tter"))),
            ("dimension_basis", Value::from("maker catalogue")),
        ];
        rows.push(row(
            "grooving_holder",
            &code,
            &["groove_external", "partoff"],
            pmap(vec![
                ("holder_code", Value::from(code.clone())),
                ("operation", Value::from("groove_external")),
                ("width_min_mm", Value::from(3.0_f64)),
                ("width_max_mm", Value::from(3.0_f64)),
                ("max_depth_mm", Value::from(20.0_f64)),
                ("blade_thickness_mm", Value::from(2.4_f64)),
                ("hand", Value::from(hand)),
                ("shank_height_mm", Value::from(25_i64)),
                ("shank_width_mm", Value::from(25_i64)),
                ("overall_length_mm", Value::from(150_i64)),
                ("insert_seat", Value::from("TDC3")),
            ]),
            opts,
        )?);
    }

    for hand in ["R", "L"] {
        let code = format!("TTI{hand} 20-3C");
        let mut opts = RowOptions::new("steel", ALL_GROUPS, Some(6500.0), Some(&code));
        opts.extra = vec![
            ("dimension_source", Value::from(owned_source("ttir"))),
            ("dimension_basis", Value::from("maker catalogue")),
        ];
        rows.push(row(
            "grooving_holder",
            &code,
            &["groove_internal"],
            pmap(vec![
                ("holder_code", Value::from(code.clone())),
                ("operation", Value::from("groove_internal")),
                ("width_min_mm", Value::from(3.0_f64)),
                ("width_max_mm", Value::from(3.0_f64)),
                ("max_depth_mm", Value::from(6.0_f64)),
                ("min_bore_mm", Value::from(25_i64)),
                ("max_overhang_mm", Value::from(60_i64)),
                ("hand", Value::from(hand)),
                ("shank_diameter_mm", Value::from(20_i64)),
                ("overall_length_mm", Value::from(160_i64)),
                ("coolant_through", Value::Bool(true)),
                ("insert_seat", Value::from("TDC3")),
            ]),
            opts,
        )?);
    }

    let mut opts_dnmg = RowOptions::new(
        "carbide",
        &["P"],
        Some(4200.0),
        Some("DNMG 150604 MT TT8125B"),
    );
    opts_dnmg.coating = Some("CVD");
    opts_dnmg.pack_qty = 10;
    opts_dnmg.extra = vec![
        ("dimension_source", Value::from(owned_source("dnmg"))),
        ("dimension_basis", Value::from("maker catalogue")),
    ];
    rows.push(row(
        "turning_insert",
        "DNMG150604-MT",
        &["od_rough", "od_finish"],
        pmap(vec![
            ("insert_code", Value::from("DNMG150604")),
            ("shape", Value::from("D")),
            ("included_angle_deg", Value::from(55.0_f64)),
            ("clearance_deg", Value::from(0.0_f64)),
            ("tolerance_class", Value::from("M")),
            ("insert_type", Value::from("G")),
            ("inscribed_circle_mm", Value::from(12.7_f64)),
            ("cutting_edge_length_mm", Value::from(15.5_f64)),
            ("thickness_mm", Value::from(6.35_f64)),
            ("corner_radius_mm", Value::from(0.4_f64)),
            ("insert_seat", Value::from("DN1506")),
            ("chipbreaker", Value::from("medium")),
            ("cutting_edges", Value::from(4_i64)),
        ]),
        opts_dnmg,
    )?);

    for (stem, clamping, source) in [("PDJN", "P", "pdjn"), ("MDJN", "M", "mdjn")] {
        for hand in ["R", "L"] {
            let code = format!(
                "{stem}{hand} 2525M15{}",
                if stem == "MDJN" { "A" } else { "" }
            );
            let mut opts = RowOptions::new("steel", ALL_GROUPS, Some(3600.0), Some(&code));
            opts.extra = vec![
                ("dimension_source", Value::from(owned_source(source))),
                ("dimension_basis", Value::from("maker catalogue")),
            ];
            rows.push(row(
                "external_turning_holder",
                &code,
                &["od_rough", "od_finish"],
                pmap(vec![
                    ("holder_code", Value::from(code.clone())),
                    ("clamping", Value::from(clamping)),
                    ("style", Value::from("J")),
                    ("approach_angle_deg", Value::from(93_i64)),
                    ("max_plunge_angle_deg", Value::from(27_i64)),
                    ("hand", Value::from(hand)),
                    ("shank_height_mm", Value::from(25_i64)),
                    ("shank_width_mm", Value::from(25_i64)),
                    ("functional_length_mm", Value::from(150_i64)),
                    ("overall_length_mm", Value::from(150_i64)),
                    ("insert_seat", Value::from("DN1506")),
                    ("coolant_through", Value::Bool(false)),
                ]),
                opts,
            )?);
        }
    }

    for hand in ["R", "L"] {
        let code = format!("MCBN{hand} 2525M12");
        let mut opts = RowOptions::new("steel", ALL_GROUPS, Some(3200.0), Some(&code));
        opts.extra = vec![
            ("dimension_source", Value::from(owned_source("pcbnr"))),
            (
                "dimension_basis",
                Value::from(
                    "standard-derived: ISO 5608 style B; length 150 and f 22 of the Ceratizit PCBNR 2525 M12-T",
                ),
            ),
        ];
        rows.push(row(
            "external_turning_holder",
            &code,
            &["od_rough"],
            pmap(vec![
                ("holder_code", Value::from(code.clone())),
                ("clamping", Value::from("M")),
                ("style", Value::from("B")),
                ("approach_angle_deg", Value::from(75_i64)),
                ("hand", Value::from(hand)),
                ("shank_height_mm", Value::from(25_i64)),
                ("shank_width_mm", Value::from(25_i64)),
                ("functional_length_mm", Value::from(150_i64)),
                ("overall_length_mm", Value::from(150_i64)),
                ("insert_seat", Value::from("CN1204")),
                ("coolant_through", Value::Bool(false)),
            ]),
            opts,
        )?);
    }

    for (size, ic, thick, basis) in [
        ("0902", 5.56_f64, 2.38_f64, "maker catalogue"),
        ("1103", 6.35, 3.18, "standard"),
    ] {
        for nose in ["02", "04"] {
            let code = format!("TPGH{size}{nose}");
            let order_code = format!("{code}L-FS");
            let mut opts =
                RowOptions::new("carbide", &["P", "M", "K"], Some(4000.0), Some(&order_code));
            opts.coating = Some("PVD");
            opts.pack_qty = 10;
            opts.extra = vec![
                ("dimension_source", Value::from(owned_source("tpgh"))),
                ("dimension_basis", Value::from(basis)),
            ];
            let corner = nose.parse::<i64>().unwrap_or(0) as f64 / 10.0;
            rows.push(row(
                "turning_insert",
                &code,
                &["bore", "od_finish"],
                pmap(vec![
                    ("insert_code", Value::from(code.clone())),
                    ("shape", Value::from("T")),
                    ("included_angle_deg", Value::from(60.0_f64)),
                    ("clearance_deg", Value::from(11.0_f64)),
                    ("tolerance_class", Value::from("G")),
                    ("insert_type", Value::from("H")),
                    ("inscribed_circle_mm", Value::from(ic)),
                    (
                        "cutting_edge_length_mm",
                        Value::from(py_round(ic * 3.0_f64.powf(0.5), 2)),
                    ),
                    ("thickness_mm", Value::from(thick)),
                    ("corner_radius_mm", Value::from(corner)),
                    ("chipbreaker", Value::from("finishing")),
                    ("cutting_edges", Value::from(3_i64)),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::form_tools @ 72c3707f6683
pub fn form_tools() -> ScResult<Vec<Value>> {
    let mut rows = Vec::new();
    for m in [1.0_f64, 1.5, 2.0, 2.5] {
        let tip = py_round(
            (std::f64::consts::PI / 2.0 - 2.4 * (20.0_f64.to_radians()).tan()) * m,
            4,
        );
        for hand in ["R", "L"] {
            let code = format!("25E{hand} M{m:.1} ZA");
            let mut opts = RowOptions::new("hss", GROUPS_STEEL, None, None);
            opts.source = "engine form-tool specification; no market price source";
            opts.extra = vec![("price_basis", Value::from("none"))];
            rows.push(row(
                "form_tool",
                &code,
                &["thread_external"],
                pmap(vec![
                    ("tool_code", Value::from(code.clone())),
                    ("profile", Value::from("za40")),
                    ("profile_angle_deg", Value::from(40.0_f64)),
                    ("module_mm", Value::from(m)),
                    ("pitch_mm", Value::from(std::f64::consts::PI * m)),
                    ("tip_width_mm", Value::from(tip)),
                    ("depth_mm", Value::from(py_round(2.2 * m, 4))),
                    ("side", Value::from("external")),
                    ("hand", Value::from(hand)),
                    ("shank_height_mm", Value::from(25_i64)),
                    ("shank_width_mm", Value::from(25_i64)),
                    ("overall_length_mm", Value::from(200_i64)),
                    (
                        "blank_standard",
                        Value::from("ISO 5421 square HSS tool bit 25 x 25 x 200"),
                    ),
                ]),
                opts,
            )?);
        }
    }
    Ok(rows)
}

// py: tool_catalogue/data.py::all_rows @ d229e858bf5f
pub fn all_rows() -> ScResult<Vec<Value>> {
    let generators: [fn() -> ScResult<Vec<Value>>; 23] = [
        turning_inserts,
        turning_holders,
        boring_bars,
        grooving,
        threading,
        knurling,
        u_drills,
        twist_drills,
        extra_long_taper_drills,
        flat_drills,
        taper_reamers,
        centre_drills,
        spot_drills,
        step_drills,
        reamers,
        taps,
        lathe_holding,
        end_mills,
        special_cutters,
        indexable_mills,
        bt40_holders,
        owned_tool_rows,
        form_tools,
    ];
    let mut rows: Vec<Value> = Vec::new();
    for generate in generators {
        rows.extend(generate()?);
    }
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut duplicates: BTreeSet<String> = BTreeSet::new();
    for r in &rows {
        let id = r
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if !seen.insert(id.clone()) {
            duplicates.insert(id);
        }
    }
    if !duplicates.is_empty() {
        let sample: Vec<String> = duplicates.into_iter().take(5).collect();
        return Err(ScError::ValueError(format!(
            "duplicate catalogue ids: {}",
            sc_py::py_repr(&Value::from(sample))
        )));
    }
    Ok(rows)
}
