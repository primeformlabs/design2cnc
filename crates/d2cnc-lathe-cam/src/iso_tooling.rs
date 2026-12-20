use std::f64::consts::PI;
use std::sync::LazyLock;

use regex::Regex;

use sc_py::{
    py_hypot, py_mod_f64, py_round, IndexMap, IndexSet, JsonMap, ScError, ScResult, Value,
};

static WS_RE: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"\s+").unwrap());
static RE_THREAD_AG: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^(\d{2})([EI])([RL])-?AG(55|60)$").unwrap());
static RE_GROOVE_MGMN: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"^MGMN(\d{3})$").unwrap());
static RE_THREAD_PARTIAL: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^(\d{2})([EI])([RL])-?([AGN])(55|60)$").unwrap());
static RE_THREAD_FULL: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^(\d{2})([EI])([RL])-?(\d+(?:\.\d+)?)(ISO|W)$").unwrap());
static RE_THREAD_TR: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^(\d{2})([EI])([RL])-?(\d+(?:\.\d+)?)TR$").unwrap());
static RE_THREAD_WORM: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^(\d{2})([EI])([RL])-?M(\d+(?:\.\d+)?)ZA$").unwrap());
static RE_ISO_INSERT: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^([A-Z]{4})(\d{2})([A-Z0-9]{2})(\d{2}|M0)(?:-(.+))?$").unwrap());

static RE_BAR: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^([A-Z])(\d{2})([A-Z])([A-Z]{5})(\d{2})$").unwrap());
static RE_BAR_NOLEN: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^([A-Z])(\d{2})()([A-Z]{5})(\d{2})$").unwrap());
static RE_SHORT_BAR: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^([A-Z]{5})(\d{2})D(\d{2})$").unwrap());
static RE_EXTERNAL: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^([A-Z]{5})(\d{2})(\d{2})(?:([A-Z])(\d{2}))?$").unwrap());
static RE_MGEH: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^MGEH([RL])(\d{2})(\d{2})(?:-?(\d+))?$").unwrap());
static RE_SER_SIR: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^S([EI])([RL])(\d{2})(\d{2})([A-Z])(\d{2})$").unwrap());
static RE_SIN: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^SIN([RL])(\d{3})-?([A-Z])(\d{2})$").unwrap());
static RE_16I_BAR: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^16I([RL])-BAR-D(\d+)$").unwrap());
static RE_UDRILL: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^WC(\d+)-(\d+)D-UDRILL$").unwrap());
static RE_TTE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^TTE([RL])-(\d{2})(\d{2})-T(\d+)$").unwrap());
static RE_TDC_INT: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"^TDC-(\d+)-INTERNAL$").unwrap());

fn shape_info(code: &str) -> Option<(&'static str, Option<f64>)> {
    match code {
        "C" => Some(("rhombic", Some(80.0))),
        "D" => Some(("rhombic", Some(55.0))),
        "T" => Some(("triangle", Some(60.0))),
        "V" => Some(("rhombic", Some(35.0))),
        "W" => Some(("trigon", Some(80.0))),
        "S" => Some(("square", Some(90.0))),
        "R" => Some(("round", None)),
        "K" => Some(("parallelogram", Some(55.0))),
        _ => None,
    }
}

fn clearance_deg(code: &str) -> Option<f64> {
    match code {
        "A" => Some(3.0),
        "B" => Some(5.0),
        "C" => Some(7.0),
        "D" => Some(15.0),
        "E" => Some(20.0),
        "F" => Some(25.0),
        "G" => Some(30.0),
        "N" => Some(0.0),
        "P" => Some(11.0),
        _ => None,
    }
}

fn ic_mm(shape: &str, size: &str) -> Option<f64> {
    match (shape, size) {
        ("C", "06") => Some(6.35),
        ("C", "09") => Some(9.525),
        ("C", "12") => Some(12.7),
        ("C", "16") => Some(15.875),
        ("C", "19") => Some(19.05),
        ("D", "07") => Some(6.35),
        ("D", "11") => Some(9.525),
        ("D", "15") => Some(12.7),
        ("D", "19") => Some(15.875),
        ("V", "11") => Some(6.35),
        ("V", "16") => Some(9.525),
        ("V", "22") => Some(12.7),
        ("T", "11") => Some(6.35),
        ("T", "16") => Some(9.525),
        ("T", "22") => Some(12.7),
        ("T", "27") => Some(15.875),
        ("S", "06") => Some(6.35),
        ("S", "09") => Some(9.525),
        ("S", "12") => Some(12.7),
        ("S", "15") => Some(15.875),
        ("S", "19") => Some(19.05),
        ("W", "04") => Some(6.35),
        ("W", "06") => Some(9.525),
        ("W", "08") => Some(12.7),
        _ => None,
    }
}

fn thickness_mm(code: &str) -> Option<f64> {
    match code {
        "01" => Some(1.59),
        "T1" => Some(1.98),
        "02" => Some(2.38),
        "03" => Some(3.18),
        "T3" => Some(3.97),
        "04" => Some(4.76),
        "05" => Some(5.56),
        "06" => Some(6.35),
        "07" => Some(7.94),
        "09" => Some(9.52),
        "11" => Some(11.11),
        "12" => Some(12.70),
        _ => None,
    }
}

fn nose_radius_mm(code: &str) -> Option<f64> {
    match code {
        "00" => Some(0.0),
        "01" => Some(0.1),
        "02" => Some(0.2),
        "04" => Some(0.4),
        "08" => Some(0.8),
        "12" => Some(1.2),
        "16" => Some(1.6),
        "20" => Some(2.0),
        "24" => Some(2.4),
        "28" => Some(2.8),
        "32" => Some(3.2),
        _ => None,
    }
}

fn insert_type(code: &str) -> Option<&'static str> {
    match code {
        "N" => Some("no hole, no chipbreaker"),
        "A" => Some("hole, no chipbreaker"),
        "M" => Some("hole, single-sided chipbreaker"),
        "G" => Some("hole, double-sided chipbreaker"),
        "W" => Some("countersunk hole, no chipbreaker"),
        "T" => Some("countersunk hole, single-sided chipbreaker"),
        _ => None,
    }
}

fn external_angle(style: &str) -> Option<f64> {
    match style {
        "A" | "C" | "F" | "G" => Some(90.0),
        "B" | "K" | "R" => Some(75.0),
        "D" | "S" => Some(45.0),
        "E" | "T" | "W" => Some(60.0),
        "H" => Some(107.5),
        "J" | "U" => Some(93.0),
        "L" => Some(95.0),
        "M" => Some(50.0),
        "N" => Some(63.0),
        "V" => Some(72.5),
        "Y" => Some(85.0),
        _ => None,
    }
}

fn internal_angle(style: &str) -> Option<f64> {
    match style {
        "F" => Some(90.0),
        "K" => Some(75.0),
        "L" => Some(95.0),
        "P" => Some(117.5),
        "Q" => Some(107.5),
        "S" => Some(45.0),
        "U" => Some(93.0),
        "W" => Some(60.0),
        "Y" => Some(85.0),
        _ => None,
    }
}

fn holder_length_mm(code: &str) -> Option<i64> {
    match code {
        "A" => Some(32),
        "B" => Some(40),
        "C" => Some(50),
        "D" => Some(60),
        "E" => Some(70),
        "F" => Some(80),
        "G" => Some(90),
        "H" => Some(100),
        "J" => Some(110),
        "K" => Some(125),
        "L" => Some(140),
        "M" => Some(150),
        "N" => Some(160),
        "P" => Some(170),
        "Q" => Some(180),
        "R" => Some(200),
        "S" => Some(250),
        "T" => Some(300),
        "U" => Some(350),
        "V" => Some(400),
        "W" => Some(450),
        "Y" => Some(500),
        _ => None,
    }
}

fn clamp_name(code: &str) -> Option<&'static str> {
    match code {
        "C" => Some("top"),
        "M" => Some("top_and_hole"),
        "P" => Some("hole"),
        "S" => Some("screw"),
        _ => None,
    }
}

fn bar_type_name(code: &str) -> Option<&'static str> {
    match code {
        "S" => Some("steel"),
        "A" => Some("steel_with_coolant"),
        "B" => Some("steel_antivibration"),
        "D" => Some("steel_antivibration_with_coolant"),
        "C" => Some("carbide_with_steel_head"),
        "E" => Some("carbide_with_steel_head_and_coolant"),
        "F" => Some("carbide_antivibration"),
        "G" => Some("carbide_antivibration_with_coolant"),
        "H" => Some("heavy_metal"),
        "J" => Some("heavy_metal_with_coolant"),
        _ => None,
    }
}

fn steel_bar_dims(diameter: i64) -> Option<(i64, i64)> {
    match diameter {
        8 => Some((6, 11)),
        10 => Some((7, 13)),
        12 => Some((9, 16)),
        16 => Some((11, 20)),
        20 => Some((13, 25)),
        25 => Some((17, 32)),
        32 => Some((22, 40)),
        40 => Some((27, 50)),
        50 => Some((35, 63)),
        60 => Some((43, 80)),
        _ => None,
    }
}

// py: lathe_cam/iso_tooling.py::_normalized @ 25e8f5180905
pub fn _normalized(code: Option<&str>) -> String {
    let upper = code.unwrap_or("").to_uppercase();
    WS_RE.replace_all(&upper, "").into_owned()
}

// py: lathe_cam/iso_tooling.py::_edge_length @ a164fcddfb3a
pub fn _edge_length(shape: &str, ic: Option<f64>) -> Option<f64> {
    let ic_val = ic?;
    if matches!(shape, "C" | "D" | "V" | "S") {
        let ang = shape_info(shape)?.1?;
        return Some(ic_val / ang.to_radians().sin());
    }
    if shape == "T" {
        return Some(ic_val * 3.0_f64.sqrt());
    }
    if shape == "W" {
        return Some(ic_val / 2.0 * (50.0_f64.to_radians().tan() + 10.0_f64.to_radians().tan()));
    }
    None
}

// py: lathe_cam/iso_tooling.py::decode_insert @ 44add588a970
pub fn decode_insert(code: Option<&str>) -> JsonMap<String, Value> {
    let mut result = JsonMap::new();
    result.insert(
        "code".to_string(),
        code.map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    for k in [
        "standard",
        "family",
        "shape_code",
        "shape",
        "included_angle_deg",
        "clearance_code",
        "clearance_angle_deg",
        "tolerance_class",
        "type_code",
        "type",
        "size_code",
        "cutting_edge_length_mm",
        "inscribed_circle_mm",
        "thickness_code",
        "thickness_mm",
        "nose_radius_code",
        "nose_radius_mm",
        "groove_width_mm",
        "thread_angle_deg",
        "hand",
        "side",
        "suffix",
    ] {
        result.insert(k.to_string(), Value::Null);
    }
    let mut reasons: Vec<Value> = Vec::new();
    let text = _normalized(code);

    if let Some(caps) = RE_THREAD_AG.captures(&text) {
        let size = caps.get(1).unwrap().as_str();
        let side = if caps.get(2).unwrap().as_str() == "E" {
            "external"
        } else {
            "internal"
        };
        let hand = caps.get(3).unwrap().as_str();
        let angle: f64 = caps.get(4).unwrap().as_str().parse().unwrap_or(0.0);
        result.insert("family".to_string(), Value::String("threading".to_string()));
        result.insert("size_code".to_string(), Value::String(size.to_string()));
        result.insert("side".to_string(), Value::String(side.to_string()));
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("thread_angle_deg".to_string(), Value::from(angle));
        reasons.push(Value::String(
            "AG partial-profile threading code does not fix tip radius/flat, thickness or full insert outline"
                .to_string(),
        ));
        result.insert("reasons".to_string(), Value::Array(reasons));
        return result;
    }

    if let Some(caps) = RE_THREAD_PARTIAL.captures(&text) {
        let size = caps.get(1).unwrap().as_str();
        let side = if caps.get(2).unwrap().as_str() == "E" {
            "external"
        } else {
            "internal"
        };
        let hand = caps.get(3).unwrap().as_str();
        let angle: f64 = caps.get(5).unwrap().as_str().parse().unwrap_or(0.0);
        result.insert("family".to_string(), Value::String("threading".to_string()));
        result.insert("size_code".to_string(), Value::String(size.to_string()));
        result.insert("side".to_string(), Value::String(side.to_string()));
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("thread_angle_deg".to_string(), Value::from(angle));
        reasons.push(Value::String(
            "partial-profile threading code does not fix tip radius/flat, thickness or full insert outline"
                .to_string(),
        ));
        result.insert("reasons".to_string(), Value::Array(reasons));
        return result;
    }

    if let Some(caps) = RE_THREAD_FULL.captures(&text) {
        let size = caps.get(1).unwrap().as_str();
        let side = if caps.get(2).unwrap().as_str() == "E" {
            "external"
        } else {
            "internal"
        };
        let hand = caps.get(3).unwrap().as_str();
        let val: f64 = caps.get(4).unwrap().as_str().parse().unwrap_or(0.0);
        let kind = caps.get(5).unwrap().as_str();
        let pitch = if kind == "ISO" {
            val
        } else {
            py_round(25.4 / val, 3)
        };
        result.insert("family".to_string(), Value::String("threading".to_string()));
        result.insert("size_code".to_string(), Value::String(size.to_string()));
        result.insert("side".to_string(), Value::String(side.to_string()));
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert(
            "thread_angle_deg".to_string(),
            Value::from(if kind == "ISO" { 60.0 } else { 55.0 }),
        );
        result.insert("thread_pitch_mm".to_string(), Value::from(pitch));
        result.insert(
            "thread_form".to_string(),
            Value::String(if kind == "ISO" { "metric" } else { "bsp" }.to_string()),
        );
        reasons.push(Value::String(
            "full-profile threading code fixes the pitch; thickness and outline are not fixed"
                .to_string(),
        ));
        result.insert("reasons".to_string(), Value::Array(reasons));
        return result;
    }

    if let Some(caps) = RE_THREAD_TR.captures(&text) {
        let size = caps.get(1).unwrap().as_str();
        let side = if caps.get(2).unwrap().as_str() == "E" {
            "external"
        } else {
            "internal"
        };
        let hand = caps.get(3).unwrap().as_str();
        let pitch: f64 = caps.get(4).unwrap().as_str().parse().unwrap_or(0.0);
        result.insert("family".to_string(), Value::String("threading".to_string()));
        result.insert("size_code".to_string(), Value::String(size.to_string()));
        result.insert("side".to_string(), Value::String(side.to_string()));
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("thread_angle_deg".to_string(), Value::from(30.0));
        result.insert(
            "thread_form".to_string(),
            Value::String("trapezoidal".to_string()),
        );
        result.insert("thread_pitch_mm".to_string(), Value::from(pitch));
        reasons.push(Value::String(
            "TR full-profile code fixes the pitch and the ISO 2904 profile; thickness and outline are not fixed"
                .to_string(),
        ));
        result.insert("reasons".to_string(), Value::Array(reasons));
        return result;
    }

    if let Some(caps) = RE_THREAD_WORM.captures(&text) {
        let size = caps.get(1).unwrap().as_str();
        let side = if caps.get(2).unwrap().as_str() == "E" {
            "external"
        } else {
            "internal"
        };
        let hand = caps.get(3).unwrap().as_str();
        let module: f64 = caps.get(4).unwrap().as_str().parse().unwrap_or(0.0);
        result.insert("family".to_string(), Value::String("threading".to_string()));
        result.insert("size_code".to_string(), Value::String(size.to_string()));
        result.insert("side".to_string(), Value::String(side.to_string()));
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("thread_angle_deg".to_string(), Value::from(40.0));
        result.insert("thread_form".to_string(), Value::String("worm".to_string()));
        result.insert("thread_module_mm".to_string(), Value::from(module));
        result.insert("thread_pitch_mm".to_string(), Value::from(PI * module));
        reasons.push(Value::String(
            "ZA worm code fixes the module and the DIN 3975 profile; thickness and outline are not fixed"
                .to_string(),
        ));
        result.insert("reasons".to_string(), Value::Array(reasons));
        return result;
    }

    let groove = RE_GROOVE_MGMN.captures(&text);
    if groove.is_some() || text == "TDC3" {
        result.insert("family".to_string(), Value::String("grooving".to_string()));
        let w = match groove {
            Some(caps) => caps.get(1).unwrap().as_str().parse::<i64>().unwrap_or(0) as f64 / 100.0,
            None => 3.0,
        };
        if w <= 0.0 {
            result.insert("groove_width_mm".to_string(), Value::Null);
            reasons.push(Value::String("invalid zero groove-width code".to_string()));
        } else {
            result.insert("groove_width_mm".to_string(), Value::from(w));
        }
        reasons.push(Value::String(
            "shop groove code fixes width only; corner radius, insert length and thickness unknown"
                .to_string(),
        ));
        result.insert("reasons".to_string(), Value::Array(reasons));
        return result;
    }

    let Some(caps) = RE_ISO_INSERT.captures(&text) else {
        reasons.push(Value::String(
            "unrecognized or incomplete insert designation".to_string(),
        ));
        result.insert("reasons".to_string(), Value::Array(reasons));
        return result;
    };
    let letters = caps.get(1).unwrap().as_str();
    let size = caps.get(2).unwrap().as_str();
    let thick = caps.get(3).unwrap().as_str();
    let nose = caps.get(4).unwrap().as_str();
    let suffix = caps.get(5).map(|m| m.as_str());

    let shape = &letters[0..1];
    let clearance = &letters[1..2];
    let tolerance = &letters[2..3];
    let kind = &letters[3..4];

    result.insert(
        "standard".to_string(),
        Value::String("ISO 1832".to_string()),
    );
    result.insert("family".to_string(), Value::String("indexable".to_string()));
    result.insert("shape_code".to_string(), Value::String(shape.to_string()));
    result.insert(
        "clearance_code".to_string(),
        Value::String(clearance.to_string()),
    );
    let tol_valid = "ABCDEFGHJKLMNPU".contains(tolerance);
    result.insert(
        "tolerance_class".to_string(),
        if tol_valid {
            Value::String(tolerance.to_string())
        } else {
            Value::Null
        },
    );
    result.insert("type_code".to_string(), Value::String(kind.to_string()));
    result.insert(
        "type".to_string(),
        insert_type(kind)
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    result.insert("size_code".to_string(), Value::String(size.to_string()));
    result.insert(
        "thickness_code".to_string(),
        Value::String(thick.to_string()),
    );
    result.insert(
        "thickness_mm".to_string(),
        thickness_mm(thick).map(Value::from).unwrap_or(Value::Null),
    );
    result.insert(
        "nose_radius_code".to_string(),
        Value::String(nose.to_string()),
    );
    result.insert(
        "suffix".to_string(),
        suffix
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );

    let (shape_name, included_ang) = shape_info(shape).unwrap_or(("", None));
    result.insert(
        "shape".to_string(),
        if !shape_name.is_empty() {
            Value::String(shape_name.to_string())
        } else {
            Value::Null
        },
    );
    result.insert(
        "included_angle_deg".to_string(),
        included_ang.map(Value::from).unwrap_or(Value::Null),
    );
    result.insert(
        "clearance_angle_deg".to_string(),
        clearance_deg(clearance)
            .map(Value::from)
            .unwrap_or(Value::Null),
    );

    let mut ic = ic_mm(shape, size);
    if shape == "R" && nose == "M0" {
        let sz: i64 = size.parse().unwrap_or(0);
        ic = if sz > 0 { Some(sz as f64) } else { None };
    } else if shape == "R" && nose == "00" {
        ic = match size {
            "06" => Some(6.35),
            "09" => Some(9.525),
            "12" => Some(12.7),
            "15" => Some(15.875),
            "19" => Some(19.05),
            "25" => Some(25.4),
            _ => None,
        };
    }
    result.insert(
        "inscribed_circle_mm".to_string(),
        ic.map(Value::from).unwrap_or(Value::Null),
    );
    result.insert(
        "cutting_edge_length_mm".to_string(),
        _edge_length(shape, ic)
            .map(Value::from)
            .unwrap_or(Value::Null),
    );

    if shape == "R" {
        let nr = if matches!(nose, "00" | "M0") {
            ic.map(|v| v / 2.0)
        } else {
            None
        };
        result.insert(
            "nose_radius_mm".to_string(),
            nr.map(Value::from).unwrap_or(Value::Null),
        );
    } else if nose != "M0" {
        result.insert(
            "nose_radius_mm".to_string(),
            nose_radius_mm(nose).map(Value::from).unwrap_or(Value::Null),
        );
    } else {
        reasons.push(Value::String(
            "M0 round-insert corner code conflicts with non-round shape".to_string(),
        ));
    }

    for key in [
        "shape",
        "clearance_angle_deg",
        "tolerance_class",
        "type",
        "inscribed_circle_mm",
        "thickness_mm",
        "nose_radius_mm",
    ] {
        if matches!(result.get(key), None | Some(Value::Null)) {
            reasons.push(Value::String(format!(
                "{key} not established by supported code table"
            )));
        }
    }
    if shape == "K" {
        reasons.push(Value::String(
            "parallelogram short side/aspect ratio is not fixed by size digits".to_string(),
        ));
    }
    result.insert("reasons".to_string(), Value::Array(reasons));
    result
}

// py: lathe_cam/iso_tooling.py::decode_holder @ 2e6be9842dd9
pub fn decode_holder(code: Option<&str>) -> JsonMap<String, Value> {
    let mut result = JsonMap::new();
    result.insert(
        "code".to_string(),
        code.map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    for k in [
        "standard",
        "family",
        "clamping_code",
        "clamping",
        "insert_shape_code",
        "style_code",
        "approach_angle_deg",
        "lead_angle_deg",
        "clearance_code",
        "clearance_angle_deg",
        "hand",
        "shank_height_mm",
        "shank_width_mm",
        "shank_diameter_mm",
        "shank_material",
        "length_code",
        "length_mm",
        "insert_size_code",
        "cutting_edge_length_mm",
        "f_mm",
        "min_bore_mm",
        "drill_diameter_mm",
        "depth_ratio",
        "max_depth_mm",
        "groove_width_mm",
    ] {
        result.insert(k.to_string(), Value::Null);
    }
    let mut reasons: Vec<Value> = Vec::new();
    let text = _normalized(code);
    let compact = text.replace('-', "");

    let bar = RE_BAR
        .captures(&compact)
        .or_else(|| RE_BAR_NOLEN.captures(&compact));
    let short_bar = RE_SHORT_BAR.captures(&compact);
    let external = RE_EXTERNAL.captures(&compact);

    if bar.is_some() || short_bar.is_some() || external.is_some() {
        let (letters, size_opt): (String, Option<String>) = if let Some(caps) = bar {
            let material = caps.get(1).unwrap().as_str();
            let diameter: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
            let length = caps.get(3).unwrap().as_str();
            let letters = caps.get(4).unwrap().as_str().to_string();
            let size = caps.get(5).unwrap().as_str().to_string();
            result.insert(
                "standard".to_string(),
                Value::String("ISO 6261".to_string()),
            );
            result.insert("family".to_string(), Value::String("boring".to_string()));
            result.insert("shank_diameter_mm".to_string(), Value::from(diameter));
            let shank_mat = bar_type_name(material);
            result.insert(
                "shank_material".to_string(),
                shank_mat
                    .map(|s| Value::String(s.to_string()))
                    .unwrap_or(Value::Null),
            );
            result.insert(
                "length_code".to_string(),
                if length.is_empty() {
                    Value::Null
                } else {
                    Value::String(length.to_string())
                },
            );
            result.insert(
                "length_mm".to_string(),
                holder_length_mm(length)
                    .map(Value::from)
                    .unwrap_or(Value::Null),
            );
            result.insert("insert_size_code".to_string(), Value::String(size.clone()));

            let shape_ch = &letters[1..2];
            let style_ch = &letters[2..3];
            let clr_ch = &letters[3..4];
            let hand_ch = &letters[4..5];
            if material == "S"
                && shape_info(shape_ch).is_some()
                && internal_angle(style_ch).is_some()
                && clearance_deg(clr_ch).is_some()
                && matches!(hand_ch, "R" | "L")
            {
                if let Some((f_mm, min_bore)) = steel_bar_dims(diameter) {
                    result.insert("f_mm".to_string(), Value::from(f_mm));
                    result.insert("min_bore_mm".to_string(), Value::from(min_bore));
                }
            }
            if shank_mat.is_none() {
                reasons.push(Value::String(
                    "unknown boring-bar material/type letter".to_string(),
                ));
            }
            (letters, Some(size))
        } else if let Some(caps) = short_bar {
            let letters = caps.get(1).unwrap().as_str().to_string();
            let size = caps.get(2).unwrap().as_str().to_string();
            let diameter: i64 = caps.get(3).unwrap().as_str().parse().unwrap_or(0);
            result.insert("family".to_string(), Value::String("boring".to_string()));
            result.insert("shank_diameter_mm".to_string(), Value::from(diameter));
            result.insert("insert_size_code".to_string(), Value::String(size.clone()));
            reasons.push(Value::String(
                "abbreviated shop boring code omits material and length; ISO steel f/Dmin table cannot be assumed"
                    .to_string(),
            ));
            (letters, Some(size))
        } else {
            let caps = external.unwrap();
            let letters = caps.get(1).unwrap().as_str().to_string();
            let height: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
            let width: i64 = caps.get(3).unwrap().as_str().parse().unwrap_or(0);
            let length = caps.get(4).map(|m| m.as_str());
            let size = caps.get(5).map(|m| m.as_str().to_string());
            result.insert(
                "standard".to_string(),
                Value::String("ISO 5608".to_string()),
            );
            result.insert("family".to_string(), Value::String("external".to_string()));
            result.insert("shank_height_mm".to_string(), Value::from(height));
            result.insert("shank_width_mm".to_string(), Value::from(width));
            result.insert(
                "length_code".to_string(),
                length
                    .map(|s| Value::String(s.to_string()))
                    .unwrap_or(Value::Null),
            );
            result.insert(
                "length_mm".to_string(),
                length
                    .and_then(holder_length_mm)
                    .map(Value::from)
                    .unwrap_or(Value::Null),
            );
            result.insert(
                "insert_size_code".to_string(),
                size.clone().map(Value::String).unwrap_or(Value::Null),
            );
            (letters, size)
        };

        let clamp = &letters[0..1];
        let shape = &letters[1..2];
        let style = &letters[2..3];
        let clearance = &letters[3..4];
        let hand = &letters[4..5];
        let is_boring = result.get("family").and_then(|v| v.as_str()) == Some("boring");
        let approach = if is_boring {
            internal_angle(style)
        } else {
            external_angle(style)
        };
        result.insert(
            "clamping_code".to_string(),
            Value::String(clamp.to_string()),
        );
        result.insert(
            "clamping".to_string(),
            clamp_name(clamp)
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        result.insert(
            "insert_shape_code".to_string(),
            Value::String(shape.to_string()),
        );
        result.insert("style_code".to_string(), Value::String(style.to_string()));
        result.insert(
            "approach_angle_deg".to_string(),
            approach.map(Value::from).unwrap_or(Value::Null),
        );
        if let Some(a) = approach {
            result.insert("lead_angle_deg".to_string(), Value::from(90.0 - a));
        }
        result.insert(
            "clearance_code".to_string(),
            Value::String(clearance.to_string()),
        );
        result.insert(
            "clearance_angle_deg".to_string(),
            clearance_deg(clearance)
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
        result.insert(
            "hand".to_string(),
            if matches!(hand, "R" | "L" | "N") {
                Value::String(hand.to_string())
            } else {
                Value::Null
            },
        );
        if let Some(ref sz) = size_opt {
            if !sz.is_empty() {
                result.insert(
                    "cutting_edge_length_mm".to_string(),
                    _edge_length(shape, ic_mm(shape, sz))
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
            }
        }
        for key in [
            "clamping",
            "approach_angle_deg",
            "clearance_angle_deg",
            "hand",
            "length_mm",
            "insert_size_code",
        ] {
            if matches!(result.get(key), None | Some(Value::Null)) {
                reasons.push(Value::String(format!(
                    "{key} unknown or omitted in holder designation"
                )));
            }
        }
        if shape_info(shape).is_none() {
            reasons.push(Value::String(
                "unknown insert shape in holder designation".to_string(),
            ));
        }
        if is_boring && matches!(result.get("min_bore_mm"), None | Some(Value::Null)) {
            reasons.push(Value::String(
                "minimum bore not established by applicable ISO f/Dmin table".to_string(),
            ));
        }
    } else if let Some(caps) = RE_MGEH.captures(&text) {
        let hand = caps.get(1).unwrap().as_str();
        let height: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
        let width: i64 = caps.get(3).unwrap().as_str().parse().unwrap_or(0);
        let groove = caps.get(4).and_then(|m| m.as_str().parse::<f64>().ok());
        result.insert("family".to_string(), Value::String("grooving".to_string()));
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("shank_height_mm".to_string(), Value::from(height));
        result.insert("shank_width_mm".to_string(), Value::from(width));
        result.insert(
            "groove_width_mm".to_string(),
            groove.map(Value::from).unwrap_or(Value::Null),
        );
        reasons.push(Value::String(
            "MGEH shop family does not fix blade length, corner radius or maximum groove depth"
                .to_string(),
        ));
    } else if let Some(caps) = RE_SER_SIR.captures(&compact) {
        let side = caps.get(1).unwrap().as_str();
        let hand = caps.get(2).unwrap().as_str();
        let a = caps.get(3).unwrap().as_str();
        let b = caps.get(4).unwrap().as_str();
        let length = caps.get(5).unwrap().as_str();
        let size = caps.get(6).unwrap().as_str();
        result.insert(
            "family".to_string(),
            Value::String(
                if side == "E" {
                    "thread_external"
                } else {
                    "thread_internal"
                }
                .to_string(),
            ),
        );
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("length_code".to_string(), Value::String(length.to_string()));
        result.insert(
            "length_mm".to_string(),
            holder_length_mm(length)
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
        result.insert(
            "insert_size_code".to_string(),
            Value::String(size.to_string()),
        );
        if side == "E" {
            result.insert(
                "shank_height_mm".to_string(),
                Value::from(a.parse::<i64>().unwrap_or(0)),
            );
            result.insert(
                "shank_width_mm".to_string(),
                Value::from(b.parse::<i64>().unwrap_or(0)),
            );
        } else {
            let combined = format!("{a}{b}");
            result.insert(
                "shank_diameter_mm".to_string(),
                Value::from(combined.parse::<i64>().unwrap_or(0)),
            );
        }
        reasons.push(Value::String(
            "thread-holder code does not establish head outline, seat inclination or minimum bore"
                .to_string(),
        ));
    } else if let Some(caps) = RE_SIN.captures(&text) {
        let hand = caps.get(1).unwrap().as_str();
        let diameter: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
        let length = caps.get(3).unwrap().as_str();
        let size = caps.get(4).unwrap().as_str();
        result.insert(
            "family".to_string(),
            Value::String("thread_internal".to_string()),
        );
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("shank_diameter_mm".to_string(), Value::from(diameter));
        result.insert("length_code".to_string(), Value::String(length.to_string()));
        result.insert(
            "length_mm".to_string(),
            holder_length_mm(length)
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
        result.insert(
            "insert_size_code".to_string(),
            Value::String(size.to_string()),
        );
        reasons.push(Value::String(
            "SIN shop family does not establish minimum bore or holder head geometry".to_string(),
        ));
    } else if let Some(caps) = RE_16I_BAR.captures(&text) {
        let hand = caps.get(1).unwrap().as_str();
        let diameter: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
        result.insert(
            "family".to_string(),
            Value::String("thread_internal".to_string()),
        );
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("shank_diameter_mm".to_string(), Value::from(diameter));
        result.insert(
            "insert_size_code".to_string(),
            Value::String("16".to_string()),
        );
        reasons.push(Value::String(
            "shop thread-bar SKU omits length and minimum bore".to_string(),
        ));
    } else if let Some(caps) = RE_UDRILL.captures(&text) {
        let diameter: i64 = caps.get(1).unwrap().as_str().parse().unwrap_or(0);
        let ratio: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
        result.insert("family".to_string(), Value::String("udrill".to_string()));
        result.insert("drill_diameter_mm".to_string(), Value::from(diameter));
        result.insert("depth_ratio".to_string(), Value::from(ratio));
        reasons.push(Value::String(
            "U-drill D ratio is a catalogue class, not a proven usable depth; point and body profiles unknown"
                .to_string(),
        ));
    } else if let Some(caps) = RE_TTE.captures(&text) {
        let hand = caps.get(1).unwrap().as_str();
        let height: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
        let width: i64 = caps.get(3).unwrap().as_str().parse().unwrap_or(0);
        let seat = caps.get(4).unwrap().as_str();
        result.insert("family".to_string(), Value::String("grooving".to_string()));
        result.insert("hand".to_string(), Value::String(hand.to_string()));
        result.insert("shank_height_mm".to_string(), Value::from(height));
        result.insert("shank_width_mm".to_string(), Value::from(width));
        result.insert(
            "insert_size_code".to_string(),
            Value::String(seat.to_string()),
        );
        reasons.push(Value::String(
            "TTER is the shop TDC groove family, not ISO external threading; T22 does not fix groove width or depth"
                .to_string(),
        ));
    } else if text == "AFQCR" || text == "MGMN-BLADE+AFQCR" {
        result.insert(
            "family".to_string(),
            Value::String("blade_support".to_string()),
        );
        reasons.push(Value::String(
            "AFQCR/blade SKU omits block dimensions, blade height/length and insert setback"
                .to_string(),
        ));
    } else if let Some(caps) = RE_TDC_INT.captures(&text) {
        let diameter: i64 = caps.get(1).unwrap().as_str().parse().unwrap_or(0);
        result.insert(
            "family".to_string(),
            Value::String("groove_internal".to_string()),
        );
        result.insert("shank_diameter_mm".to_string(), Value::from(diameter));
        reasons.push(Value::String(
            "TDC shop code omits head dimensions and minimum bore".to_string(),
        ));
    } else {
        reasons.push(Value::String(
            "unrecognized or incomplete holder designation".to_string(),
        ));
    }

    for field in [
        "shank_height_mm",
        "shank_width_mm",
        "shank_diameter_mm",
        "drill_diameter_mm",
        "depth_ratio",
        "groove_width_mm",
    ] {
        let is_nonpos = result
            .get(field)
            .and_then(|v| v.as_f64())
            .map(|x| x <= 0.0)
            .unwrap_or(false);
        if is_nonpos {
            result.insert(field.to_string(), Value::Null);
            reasons.push(Value::String(format!(
                "{field} has invalid zero dimension code"
            )));
        }
    }
    reasons.push(Value::String(
        "holder head/clamp outline and nose-to-shank position not fixed by designation".to_string(),
    ));
    result.insert("reasons".to_string(), Value::Array(reasons));
    result
}

// py: lathe_cam/iso_tooling.py::_rounded_polygon @ 5c13af97816b
pub fn _rounded_polygon(
    vertices: &[[f64; 2]],
    radius: f64,
    core_only: bool,
) -> ScResult<Vec<[f64; 2]>> {
    if radius == 0.0 {
        let mut out = vertices.to_vec();
        if let Some(&first) = vertices.first() {
            out.push(first);
        }
        return Ok(out);
    }
    let n = vertices.len();
    let mut points: Vec<[f64; 2]> = Vec::new();
    for i in 0..n {
        let vertex = vertices[i];
        let previous = vertices[(i + n - 1) % n];
        let following = vertices[(i + 1) % n];
        let unit = |other: [f64; 2]| -> (f64, f64) {
            let dx = other[0] - vertex[0];
            let dy = other[1] - vertex[1];
            // Python math.hypot / math.dist are not the libm hypot: one ulp here moves the arc step count.
            let length = py_hypot(dx, dy);
            (dx / length, dy / length)
        };
        let u = unit(previous);
        let v = unit(following);
        let angle = (u.0 * v.0 + u.1 * v.1).clamp(-1.0, 1.0).acos();
        let distance = radius / (angle / 2.0).tan();
        let dist_prev = py_hypot(vertex[0] - previous[0], vertex[1] - previous[1]);
        let dist_next = py_hypot(vertex[0] - following[0], vertex[1] - following[1]);
        let min_edge = if dist_prev <= dist_next {
            dist_prev
        } else {
            dist_next
        };
        if distance * 2.0 >= min_edge {
            return Err(ScError::ValueError(
                "nose radius too large for supported insert outline".to_string(),
            ));
        }
        let bx = u.0 + v.0;
        let by = u.1 + v.1;
        let scale = radius / (angle / 2.0).sin() / py_hypot(bx, by);
        let centre = [vertex[0] + bx * scale, vertex[1] + by * scale];
        if core_only {
            let c0 = if centre[0].abs() < 1e-12 {
                0.0
            } else {
                centre[0]
            };
            let c1 = if centre[1].abs() < 1e-12 {
                0.0
            } else {
                centre[1]
            };
            points.push([c0, c1]);
            continue;
        }
        let start = [vertex[0] + u.0 * distance, vertex[1] + u.1 * distance];
        let end = [vertex[0] + v.0 * distance, vertex[1] + v.1 * distance];
        let a = (start[1] - centre[1]).atan2(start[0] - centre[0]);
        let b = (end[1] - centre[1]).atan2(end[0] - centre[0]);
        let sweep = py_mod_f64(b - a, 2.0 * PI)?;
        let steps = ((sweep / 2.0_f64.to_radians()).ceil() as usize).max(1);
        let delta = sweep / (steps as f64);
        points.push(start);
        for j in 0..steps {
            let mid = a + (j as f64 + 0.5) * delta;
            let r = radius / (delta / 2.0).cos();
            points.push([centre[0] + r * mid.cos(), centre[1] + r * mid.sin()]);
        }
        points.push(end);
    }
    if let Some(&first) = points.first() {
        points.push(first);
    }
    Ok(points)
}

// py: lathe_cam/iso_tooling.py::_insert_polygon @ 7a8513049c9c
pub fn _insert_polygon(
    insert: &JsonMap<String, Value>,
    holder: &JsonMap<String, Value>,
    internal: bool,
    core_only: bool,
    cuts_toward_chuck_override: bool,
) -> ScResult<Option<Vec<[f64; 2]>>> {
    let shape = insert
        .get("shape_code")
        .and_then(|v| v.as_str())
        .unwrap_or("");
    let angle = insert.get("included_angle_deg").and_then(|v| v.as_f64());
    let edge = insert
        .get("cutting_edge_length_mm")
        .and_then(|v| v.as_f64());
    let radius = insert.get("nose_radius_mm").and_then(|v| v.as_f64());
    if !matches!(shape, "C" | "D" | "V" | "S" | "T")
        || edge.is_none()
        || radius.is_none()
        || angle.is_none()
    {
        return Ok(None);
    }
    let Some(approach) = holder.get("approach_angle_deg").and_then(|v| v.as_f64()) else {
        return Ok(None);
    };
    let hand = holder.get("hand").and_then(|v| v.as_str()).unwrap_or("");
    if !matches!(hand, "R" | "L") {
        return Ok(None);
    }

    let angle_val = angle.unwrap();
    let edge_val = edge.unwrap();
    let radius_val = radius.unwrap();
    let principal = (180.0 - approach).to_radians();
    let secondary = principal - angle_val.to_radians();
    let u = [edge_val * secondary.cos(), edge_val * secondary.sin()];
    let v = [edge_val * principal.cos(), edge_val * principal.sin()];
    let base_verts: Vec<[f64; 2]> = if shape == "T" {
        vec![[0.0, 0.0], u, v]
    } else {
        vec![[0.0, 0.0], u, [u[0] + v[0], u[1] + v[1]], v]
    };
    let bisector = (secondary + principal) / 2.0;
    let shift = radius_val / (angle_val / 2.0).to_radians().sin();
    let vertices: Vec<[f64; 2]> = base_verts
        .into_iter()
        .map(|[z, r]| [z - shift * bisector.cos(), r - shift * bisector.sin()])
        .collect();
    let mut polygon = _rounded_polygon(&vertices, radius_val, core_only)?;
    let z_sign = if hand == "L" && !cuts_toward_chuck_override {
        -1.0
    } else {
        1.0
    };
    let r_sign = if internal { -1.0 } else { 1.0 };
    for pt in &mut polygon {
        pt[0] *= z_sign;
        pt[1] *= r_sign;
    }
    if z_sign * r_sign < 0.0 {
        polygon.reverse();
    }
    Ok(Some(polygon))
}

// py: lathe_cam/iso_tooling.py::nominal_tool_geometry @ 15f907fcfff3
pub fn nominal_tool_geometry(assembly_row: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let row = assembly_row;
    let insert_code = row
        .get("insert_iso")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .or_else(|| row.get("insert_code").and_then(|v| v.as_str()));
    let holder_code = row
        .get("holder_iso")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .or_else(|| row.get("holder_sku").and_then(|v| v.as_str()));

    let insert = decode_insert(insert_code);
    let holder = decode_holder(holder_code);

    let mut missing: Vec<String> = Vec::new();
    if let Some(arr) = insert.get("reasons").and_then(|v| v.as_array()) {
        for r in arr {
            if let Some(s) = r.as_str() {
                missing.push(format!("insert: {s}"));
            }
        }
    }
    if let Some(arr) = holder.get("reasons").and_then(|v| v.as_array()) {
        for r in arr {
            if let Some(s) = r.as_str() {
                missing.push(format!("holder: {s}"));
            }
        }
    }

    let role = row.get("role").and_then(|v| v.as_str());
    let holder_fam = holder.get("family").and_then(|v| v.as_str());
    let internal = matches!(role, Some("bore" | "thread_internal" | "groove_internal"))
        || matches!(
            holder_fam,
            Some("boring" | "thread_internal" | "groove_internal")
        );
    let directional = matches!(
        role,
        Some(
            "od_rough"
                | "od_finish"
                | "od_profile"
                | "face"
                | "bore"
                | "thread_external"
                | "thread_internal"
        )
    ) || matches!(
        holder_fam,
        Some("external" | "boring" | "thread_external" | "thread_internal")
    );

    let hand = holder.get("hand").and_then(|v| v.as_str());
    let m04_left_toward_chuck = !internal
        && hand == Some("L")
        && (row.get("layout_code").and_then(|v| v.as_str()) == Some("M04")
            || row.get("tool_side").and_then(|v| v.as_str()) == Some("x_positive")
            || row.get("d2o_tip_direction").and_then(|v| v.as_i64()) == Some(3)
            || row.get("tip_direction").and_then(|v| v.as_i64()) == Some(3));
    let mut tip: Option<i64> = if directional {
        match (internal, hand) {
            (true, Some("R")) => Some(2),
            (true, Some("L")) => Some(1),
            (false, Some("R")) => Some(3),
            (false, Some("L")) if m04_left_toward_chuck => Some(3),
            (false, Some("L")) => Some(4),
            _ => None,
        }
    } else {
        None
    };

    let mut conflicts = false;
    let expected_hand = match row.get("orientation").and_then(|v| v.as_str()) {
        Some("right_hand") => Some("R"),
        Some("left_hand") => Some("L"),
        _ => None,
    };
    if let (Some(eh), Some(h)) = (expected_hand, hand) {
        if eh != h {
            missing
                .push("orientation conflicts with holder hand; confirm installed tool".to_string());
            tip = None;
            conflicts = true;
        }
    }
    for (insert_key, holder_key) in [
        ("shape_code", "insert_shape_code"),
        ("clearance_code", "clearance_code"),
        ("size_code", "insert_size_code"),
    ] {
        let a = insert.get(insert_key).and_then(|v| v.as_str());
        let b = holder.get(holder_key).and_then(|v| v.as_str());
        if let (Some(av), Some(bv)) = (a, b) {
            if !av.is_empty() && !bv.is_empty() && av != bv {
                missing.push(format!("{insert_key} conflicts between insert and holder"));
                conflicts = true;
            }
        }
    }

    let mut radius = insert.get("nose_radius_mm").and_then(|v| v.as_f64());
    if let (Some(row_nr), Some(r)) = (row.get("nose_radius_mm").and_then(|v| v.as_f64()), radius) {
        if row_nr != r {
            missing.push("nose radius conflicts with assembly declaration".to_string());
            radius = None;
            conflicts = true;
        }
    }

    let mut polygon: Option<Vec<[f64; 2]>> = None;
    let mut core: Option<Vec<[f64; 2]>> = None;
    if !conflicts && matches!(holder_fam, Some("external" | "boring")) {
        match _insert_polygon(&insert, &holder, internal, false, m04_left_toward_chuck) {
            Ok(p) => {
                polygon = p;
                if polygon.is_some() && radius.map(|r| r != 0.0).unwrap_or(false) {
                    match _insert_polygon(&insert, &holder, internal, true, m04_left_toward_chuck) {
                        Ok(c) => core = c,
                        Err(e) => missing.push(e.message().to_string()),
                    }
                }
            }
            Err(e) => missing.push(e.message().to_string()),
        }
    }

    if polygon.is_none() {
        missing.push(
            "cutting_polygon_zr_mm: complete supported insert outline and unambiguous seat orientation required"
                .to_string(),
        );
        missing.push(
            "reference_point: active nose-centre placement unresolved without a supported polygon"
                .to_string(),
        );
    }
    if tip.is_none() {
        missing
            .push("tip_direction: active tip position is unresolved for this assembly".to_string());
    }
    if radius.is_none() {
        missing.push("nose_radius_mm: not fixed by code".to_string());
    }
    if internal && matches!(holder.get("min_bore_mm"), None | Some(Value::Null)) {
        missing.push("min_bore_mm: code does not establish head clearance".to_string());
    }
    missing.push(
        "holder_outline_zr_mm: head/clamp dimensions and nose-to-shank position required"
            .to_string(),
    );
    missing.push(
        "seat rake/tilt: polygon is the nominal planar insert silhouette; mounted ZR projection unconfirmed"
            .to_string(),
    );
    missing.push("max_depth_mm: usable projection/reach is not holder overall length".to_string());
    missing.push(
        "installation: turret station, projection, centre height and offsets unmeasured"
            .to_string(),
    );

    let mut unique_missing: IndexSet<String> = IndexSet::new();
    for m in missing {
        unique_missing.insert(m);
    }

    let poly_to_val = |opt: Option<Vec<[f64; 2]>>| -> Value {
        match opt {
            Some(pts) => Value::Array(
                pts.into_iter()
                    .map(|p| Value::Array(vec![Value::from(p[0]), Value::from(p[1])]))
                    .collect(),
            ),
            None => Value::Null,
        }
    };

    let has_poly = polygon.is_some();
    let polygon_excess = if has_poly {
        if let Some(r) = radius.filter(|&x| x != 0.0) {
            Value::from(r * (1.0 / 1.0_f64.to_radians().cos() - 1.0))
        } else {
            Value::from(0.0)
        }
    } else {
        Value::Null
    };

    let groove_w = insert
        .get("groove_width_mm")
        .cloned()
        .unwrap_or(Value::Null);
    let min_bore = holder.get("min_bore_mm").cloned().unwrap_or(Value::Null);

    let mut out = JsonMap::new();
    out.insert(
        "assembly_id".to_string(),
        row.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("insert".to_string(), Value::Object(insert));
    out.insert("holder".to_string(), Value::Object(holder));
    out.insert(
        "nose_radius_mm".to_string(),
        radius.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "tip_direction".to_string(),
        tip.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert("cutting_polygon_zr_mm".to_string(), poly_to_val(polygon));
    out.insert("rounded_insert_core_zr_mm".to_string(), poly_to_val(core));
    out.insert("holder_outline_zr_mm".to_string(), Value::Null);
    out.insert("min_bore_mm".to_string(), min_bore);
    out.insert("max_depth_mm".to_string(), Value::Null);
    out.insert("groove_width_mm".to_string(), groove_w);
    out.insert(
        "geometry_basis".to_string(),
        Value::String("iso_nominal".to_string()),
    );
    out.insert(
        "reference_point".to_string(),
        if has_poly {
            Value::String("nose_centre".to_string())
        } else {
            Value::Null
        },
    );
    out.insert(
        "reference_zr_mm".to_string(),
        if has_poly {
            Value::Array(vec![Value::from(0.0), Value::from(0.0)])
        } else {
            Value::Null
        },
    );
    out.insert(
        "orientation_basis".to_string(),
        Value::String(
            "canonical_positive_R_mounting_requires_installation_confirmation".to_string(),
        ),
    );
    out.insert("polygon_excess_mm".to_string(), polygon_excess);
    out.insert(
        "missing".to_string(),
        Value::Array(unique_missing.into_iter().map(Value::String).collect()),
    );
    out
}

// py: lathe_cam/iso_tooling.py::nominal_tooling @ 99333dc2e3a3
pub fn nominal_tooling(
    machine: &JsonMap<String, Value>,
) -> ScResult<IndexMap<String, JsonMap<String, Value>>> {
    let mut result: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let empty: Vec<Value> = Vec::new();
    let rows: &[Value] = machine
        .get("catalogue_assemblies")
        .and_then(|v| v.as_array())
        .filter(|a| !a.is_empty())
        .or_else(|| {
            machine
                .get("assemblies")
                .and_then(|v| v.as_array())
                .filter(|a| !a.is_empty())
        })
        .map(|a| a.as_slice())
        .unwrap_or(&empty);
    for row_val in rows {
        let Some(row) = row_val.as_object() else {
            return Err(ScError::ValueError(
                "unique nonempty assembly_id required".to_string(),
            ));
        };
        let Some(assembly_id) = row
            .get("assembly_id")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
        else {
            return Err(ScError::ValueError(
                "unique nonempty assembly_id required".to_string(),
            ));
        };
        if result.contains_key(assembly_id) {
            return Err(ScError::ValueError(
                "unique nonempty assembly_id required".to_string(),
            ));
        }
        result.insert(assembly_id.to_string(), nominal_tool_geometry(row));
    }
    Ok(result)
}
