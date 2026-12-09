use std::f64::consts::PI;
use std::sync::OnceLock;

use sc_py::{
    py_floor, py_format, py_round, py_sum_f64, IndexMap, JsonMap, PyFormatValue, ScError, ScResult,
    Value,
};

use crate::iso_tooling::decode_insert;
use crate::material_classes::resolve_material;

const CUTTING_DATA_JSON: &[u8] =
    include_bytes!("../resources/feeds/cutting_data.json");

pub const ROLES: &[&str] = &[
    "face",
    "od_rough",
    "od_finish",
    "id_rough",
    "id_finish",
    "groove",
    "part_off",
    "drill",
    "ream",
    "thread",
    "knurl",
];
pub const HARDNESS_FEED_ROLES: &[&str] = &[
    "face", "od_rough", "id_rough", "groove", "part_off", "drill",
];
pub const SPEED_ROLES: &[&str] = &["face", "od_rough", "id_rough", "od_finish", "id_finish"];
pub const FEED_ROLES: &[&str] = &["face", "od_rough", "id_rough"];
pub const POWER_USE: f64 = 0.8;

static CACHED_CUTTING_DATA: OnceLock<JsonMap<String, Value>> = OnceLock::new();

fn finite_val(value: Option<&Value>) -> Option<f64> {
    match value {
        Some(Value::Number(n)) => n.as_f64().filter(|f| f.is_finite()),
        _ => None,
    }
}

// py: lathe_cam/cutting_data.py::load_cutting_data @ 6d1dd55eee1d
pub fn load_cutting_data() -> ScResult<JsonMap<String, Value>> {
    if let Some(cached) = CACHED_CUTTING_DATA.get() {
        return Ok(cached.clone());
    }
    let parsed: Value = serde_json::from_slice(CUTTING_DATA_JSON)?;
    let map = match parsed {
        Value::Object(m) => m,
        _ => {
            return Err(ScError::ValueError(
                "cutting_data.json is not a JSON object".to_string(),
            ))
        }
    };
    let _ = CACHED_CUTTING_DATA.set(map.clone());
    Ok(map)
}

// py: lathe_cam/cutting_data.py::material_key @ e78e33c6db27
pub fn material_key(material: &Value) -> ScResult<(String, Option<String>)> {
    let resolved = resolve_material(material)?;
    let group = resolved.iso_group.unwrap_or_else(|| "plastic".to_string());
    Ok((group, resolved.cutting_grade))
}

// py: lathe_cam/cutting_data.py::hardness_correction @ f3adbde7dd40
pub fn hardness_correction(material: &Value) -> ScResult<Option<JsonMap<String, Value>>> {
    let resolved = resolve_material(material)?;
    let root = load_cutting_data()?;
    let empty = JsonMap::new();
    let data = root
        .get("hardness_correction")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty);
    let iso_key = resolved.iso_group.as_deref().unwrap_or("");
    let group = data
        .get("groups")
        .and_then(|v| v.as_object())
        .and_then(|g| g.get(iso_key))
        .and_then(|v| v.as_object());
    let (Some(hb), Some(group_map)) = (resolved.hardness_hb, group) else {
        return Ok(None);
    };
    let reference = group_map
        .get("reference_hardness_hb")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing reference_hardness_hb".to_string()))?;
    let iso_h_limit = data
        .get("iso_h_limit_hb")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing iso_h_limit_hb".to_string()))?;
    if hb > iso_h_limit {
        let hb_s = py_format("g", hb)?;
        let lim_s = py_format("g", iso_h_limit)?;
        return Err(ScError::ValueError(format!(
            "The bar is {hb_s} HB, harder than {lim_s} HB (about 45 HRC, ISO H). No P, M or K insert grade cuts it."
        )));
    }
    let vc_range = data
        .get("vc_factor_range")
        .and_then(|v| v.as_array())
        .ok_or_else(|| ScError::KeyError("missing vc_factor_range".to_string()))?;
    let low = vc_range.first().and_then(|v| v.as_f64()).unwrap_or(0.0);
    let high = vc_range.get(1).and_then(|v| v.as_f64()).unwrap_or(1.0);
    let vc_exp = data
        .get("vc_exponent")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let feed_exp = data
        .get("feed_exponent")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let kc1_exp = data
        .get("kc1_exponent")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);

    let vc = (reference / hb).powf(vc_exp).max(low).min(high);
    let feed = (reference / hb).powf(feed_exp).min(1.0);
    let kc = (hb / reference).powf(kc1_exp).max(1.0);

    let mut out = JsonMap::new();
    out.insert("hardness_hb".to_string(), Value::from(hb));
    out.insert("reference_hardness_hb".to_string(), Value::from(reference));
    out.insert("vc_factor".to_string(), Value::from(vc));
    out.insert("feed_factor".to_string(), Value::from(feed));
    out.insert("kc1_factor".to_string(), Value::from(kc));
    Ok(Some(out))
}

// py: lathe_cam/cutting_data.py::iso_h_hardness @ 1752371929fb
pub fn iso_h_hardness(material: &Value) -> ScResult<Option<JsonMap<String, Value>>> {
    let resolved = resolve_material(material)?;
    let root = load_cutting_data()?;
    let empty = JsonMap::new();
    let data = root
        .get("hardness_correction")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty);
    let groups = data
        .get("groups")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty);
    let iso_h_limit = data
        .get("iso_h_limit_hb")
        .and_then(|v| v.as_f64())
        .unwrap_or(f64::INFINITY);
    let Some(hb) = resolved.hardness_hb else {
        return Ok(None);
    };
    let Some(ref iso) = resolved.iso_group else {
        return Ok(None);
    };
    if !groups.contains_key(iso.as_str()) || hb <= iso_h_limit {
        return Ok(None);
    }
    let mut out = JsonMap::new();
    out.insert("hardness_hb".to_string(), Value::from(hb));
    out.insert("iso_h_limit_hb".to_string(), Value::from(iso_h_limit));
    Ok(Some(out))
}

// py: lathe_cam/cutting_data.py::lookup_cutting_data @ 3473e7b0313a
pub fn lookup_cutting_data(
    material: &Value,
    role: &str,
    substrate: &str,
) -> ScResult<JsonMap<String, Value>> {
    let (group, mut grade) = material_key(material)?;
    if !ROLES.contains(&role) {
        return Err(ScError::ValueError(format!(
            "The tool role has no cutting data: {role}"
        )));
    }
    let root = load_cutting_data()?;
    let table = root
        .get("materials")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get(&group))
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::KeyError(format!("missing material group '{group}'")))?;
    let correction = if role != "knurl" {
        hardness_correction(material)?
    } else {
        None
    };
    if correction.is_some() {
        grade = None;
    }

    let base_roles = table
        .get("roles")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::KeyError("missing roles".to_string()))?;
    let mut roles = if let Some(ref g) = grade {
        table
            .get("grades")
            .and_then(|v| v.as_object())
            .and_then(|gm| gm.get(g.as_str()))
            .and_then(|v| v.as_object())
            .and_then(|t| t.get("roles"))
            .and_then(|v| v.as_object())
            .unwrap_or(base_roles)
    } else {
        base_roles
    };
    if role == "knurl" && !roles.contains_key(role) {
        roles = base_roles;
    }
    let Some(role_val) = roles.get(role).and_then(|v| v.as_object()) else {
        return Err(ScError::ValueError(format!(
            "The material has no cutting data for the {role} role: {group}."
        )));
    };
    let mut row = role_val.clone();
    if matches!(role, "drill" | "ream") && substrate.to_uppercase().starts_with("HSS") {
        if let Some(hss) = row.get("hss").and_then(|v| v.as_object()).cloned() {
            for (k, v) in hss {
                row.insert(k, v);
            }
        }
    }
    row.shift_remove("hss");
    if let Some(ref corr) = correction {
        let vc_factor = corr
            .get("vc_factor")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.0);
        if let Some(vc_arr) = row.get("vc_m_min").and_then(|v| v.as_array()).cloned() {
            let scaled: Vec<Value> = vc_arr
                .iter()
                .map(|v| Value::from(v.as_f64().unwrap_or(0.0) * vc_factor))
                .collect();
            row.insert("vc_m_min".to_string(), Value::Array(scaled));
        }
        if HARDNESS_FEED_ROLES.contains(&role) {
            if let Some(feed_arr) = row.get("feed_mm_rev").and_then(|v| v.as_array()).cloned() {
                let feed_factor = corr
                    .get("feed_factor")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(1.0);
                let scaled: Vec<Value> = feed_arr
                    .iter()
                    .map(|v| Value::from(v.as_f64().unwrap_or(0.0) * feed_factor))
                    .collect();
                row.insert("feed_mm_rev".to_string(), Value::Array(scaled));
            }
        }
        row.insert("hardness".to_string(), Value::Object(corr.clone()));
    }

    let resolved = resolve_material(material)?;
    row.insert(
        "iso_group".to_string(),
        resolved.iso_group.map(Value::String).unwrap_or(Value::Null),
    );
    row.insert(
        "grade".to_string(),
        grade.map(Value::String).unwrap_or(Value::Null),
    );
    row.insert("role".to_string(), Value::String(role.to_string()));
    row.insert(
        "substrate".to_string(),
        Value::String(substrate.to_string()),
    );
    if group != "P" {
        row.insert("material_class".to_string(), Value::String(resolved.name));
        row.insert("abrasive".to_string(), Value::Bool(resolved.abrasive));
    }
    Ok(row)
}

// py: lathe_cam/cutting_data.py::finish_feed @ ef454be09ee2
pub fn finish_feed(ra_um: f64, nose_radius_mm: f64) -> ScResult<f64> {
    if !(ra_um.is_finite() && ra_um > 0.0 && nose_radius_mm.is_finite() && nose_radius_mm > 0.0) {
        return Err(ScError::ValueError(
            "Positive Ra and nose radius are required for the finish feed equation.".to_string(),
        ));
    }
    Ok((ra_um * 8.0 * nose_radius_mm / 1000.0).sqrt())
}

// py: lathe_cam/cutting_data.py::specific_cutting_force @ f7e4d00997d3
pub fn specific_cutting_force(material: &Value, feed_mm_rev: f64) -> ScResult<f64> {
    let (group, _) = material_key(material)?;
    let root = load_cutting_data()?;
    let data = root
        .get("materials")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get(&group))
        .and_then(|v| v.as_object())
        .and_then(|g| g.get("specific_cutting_force"))
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::KeyError("missing specific_cutting_force".to_string()))?;
    let correction = hardness_correction(material)?;
    let kc1_base = data
        .get("kc1_n_mm2")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing kc1_n_mm2".to_string()))?;
    let kc1_factor = correction
        .as_ref()
        .and_then(|c| c.get("kc1_factor"))
        .and_then(|v| v.as_f64())
        .unwrap_or(1.0);
    let mc = data
        .get("mc")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing mc".to_string()))?;
    let kc1 = kc1_base * kc1_factor;
    Ok(kc1 * feed_mm_rev.powf(-mc))
}

// py: lathe_cam/cutting_data.py::cutting_power_kw @ 2b33eb9186bc
pub fn cutting_power_kw(
    material: &Value,
    vc_m_min: f64,
    ap_mm: f64,
    feed_mm_rev: f64,
) -> ScResult<f64> {
    let kc = specific_cutting_force(material, feed_mm_rev)?;
    Ok(vc_m_min * ap_mm * feed_mm_rev * kc / 60000.0)
}

// py: lathe_cam/cutting_data.py::spindle_power_limit_kw @ 7d14d538ad4b
pub fn spindle_power_limit_kw(machine: Option<&JsonMap<String, Value>>) -> Option<f64> {
    let m = machine?;
    let power = m
        .get("spindle")
        .and_then(|v| v.as_object())
        .and_then(|s| s.get("power_kw"))
        .filter(|v| !v.is_null())
        .or_else(|| {
            m.get("envelope")
                .and_then(|v| v.as_object())
                .and_then(|e| e.get("spindle_power_kw"))
                .filter(|v| !v.is_null())
        })?;
    let values: Vec<f64> = match power {
        Value::Array(arr) => arr
            .iter()
            .filter_map(|v| finite_val(Some(v)).filter(|&x| x > 0.0))
            .collect(),
        other => finite_val(Some(other))
            .filter(|&x| x > 0.0)
            .into_iter()
            .collect(),
    };
    if values.is_empty() {
        None
    } else {
        let min_v = values.into_iter().fold(f64::INFINITY, f64::min);
        Some(POWER_USE * min_v)
    }
}

// py: lathe_cam/cutting_data.py::selection_fraction @ c261a84c0e19
pub fn selection_fraction(
    selection: Option<&JsonMap<String, Value>>,
    name: &str,
) -> ScResult<Option<f64>> {
    let value = selection.and_then(|s| s.get(name));
    let Some(val) = value else {
        return Ok(None);
    };
    if val.is_null() {
        return Ok(None);
    }
    match finite_val(Some(val)) {
        Some(v) if (0.0..=1.0).contains(&v) => Ok(Some(v)),
        _ => Err(ScError::ValueError(format!(
            "The cutting selection {name} must be from 0 to 1."
        ))),
    }
}

// py: lathe_cam/cutting_data.py::parameters @ b2668b2e60e2
#[allow(clippy::too_many_arguments)]
pub fn parameters(
    material: &Value,
    role: &str,
    tool_row: &JsonMap<String, Value>,
    diameter_mm: f64,
    max_rpm: f64,
    ra_um: f64,
    limits: Option<&JsonMap<String, Value>>,
    selection: Option<&JsonMap<String, Value>>,
    power_limit_kw: Option<f64>,
) -> ScResult<JsonMap<String, Value>> {
    if !(diameter_mm.is_finite()
        && diameter_mm > 0.0
        && max_rpm.is_finite()
        && max_rpm > 0.0
        && ra_um.is_finite()
        && ra_um > 0.0)
    {
        return Err(ScError::ValueError(
            "Positive diameter, spindle limit, and Ra are required.".to_string(),
        ));
    }
    let substrate = tool_row
        .get("substrate")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("carbide");
    let row = lookup_cutting_data(material, role, substrate)?;
    if role == "knurl" {
        return _knurl_parameters(&row, tool_row, diameter_mm, max_rpm, limits);
    }

    let feed_range = row
        .get("feed_mm_rev")
        .and_then(|v| v.as_array())
        .ok_or_else(|| ScError::KeyError("missing feed_mm_rev".to_string()))?;
    let mut lo = feed_range.first().and_then(|v| v.as_f64()).unwrap_or(0.0);
    let mut hi = feed_range.get(1).and_then(|v| v.as_f64()).unwrap_or(0.0);
    let preferred_feed = (lo + hi) / 2.0;

    let vc_range: Vec<f64> = row
        .get("vc_m_min")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_f64()).collect())
        .unwrap_or_default();
    let mut vc = py_sum_f64(vc_range.iter().copied(), 0.0) / 2.0;
    let mut speed_fraction = 0.5;
    if role == "thread" && tool_row.get("role").and_then(|v| v.as_str()) == Some("thread_internal")
    {
        speed_fraction = 0.25;
        if vc_range.len() >= 2 {
            vc = vc_range[0] + speed_fraction * (vc_range[1] - vc_range[0]);
        }
    }
    let mut ap = row.get("max_ap_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    // Python keeps the JSON number type (int or float) of the value that min() returns.
    let mut ap_val: Value = row
        .get("max_ap_mm")
        .filter(|v| v.is_number())
        .cloned()
        .unwrap_or_else(|| Value::from(ap));

    let chip_name = tool_row
        .get("chipbreaker")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or(if role.ends_with("finish") {
            "finish"
        } else {
            "medium"
        });
    let root = load_cutting_data()?;
    let Some(chip) = root
        .get("chipbreakers")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get(chip_name))
        .and_then(|v| v.as_object())
    else {
        return Err(ScError::ValueError(format!(
            "The chipbreaker has no cutting limits: {chip_name}"
        )));
    };
    let mut chip_lo: Option<f64> = None;
    if matches!(
        role,
        "face" | "od_rough" | "od_finish" | "id_rough" | "id_finish"
    ) {
        let chip_feed = chip
            .get("feed_mm_rev")
            .and_then(|v| v.as_array())
            .ok_or_else(|| ScError::KeyError("missing chip feed_mm_rev".to_string()))?;
        let c_lo = chip_feed.first().and_then(|v| v.as_f64()).unwrap_or(0.0);
        let c_hi = chip_feed.get(1).and_then(|v| v.as_f64()).unwrap_or(0.0);
        let c_ap = chip.get("max_ap_mm").and_then(|v| v.as_f64()).unwrap_or(ap);
        chip_lo = Some(c_lo);
        lo = lo.max(c_lo);
        hi = hi.min(c_hi);
        if c_ap < ap {
            ap_val = chip
                .get("max_ap_mm")
                .filter(|v| v.is_number())
                .cloned()
                .unwrap_or_else(|| Value::from(c_ap));
        }
        ap = ap.min(c_ap);
    }

    let nose_val = tool_row.get("nose_radius_mm").filter(|v| !v.is_null());
    let nose: Option<f64> = if let Some(nv) = nose_val {
        match finite_val(Some(nv)) {
            Some(v) if v >= 0.0 => Some(v),
            _ => {
                return Err(ScError::ValueError(
                    "The tool nose radius must be finite and nonnegative.".to_string(),
                ))
            }
        }
    } else {
        let code = tool_row
            .get("insert_iso")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .or_else(|| tool_row.get("insert_code").and_then(|v| v.as_str()));
        let decoded = decode_insert(code);
        match decoded.get("nose_radius_mm").filter(|v| !v.is_null()) {
            Some(dv) => match finite_val(Some(dv)) {
                Some(v) if v >= 0.0 => Some(v),
                _ => {
                    return Err(ScError::ValueError(
                        "The tool nose radius must be finite and nonnegative.".to_string(),
                    ))
                }
            },
            None => None,
        }
    };

    let mut feed = preferred_feed.max(lo).min(hi);
    let mut feed_basis = "catalogue_range_midpoint";
    if let Some(nr) = nose {
        if nr > 0.0 && matches!(role, "face" | "od_rough" | "id_rough") {
            hi = hi.min(0.5 * nr);
            // When a small-nose finishing insert (e.g. R0.2 CCMT060202 / VBMT160402) is used
            // for light roughing, its nose-radius feed cap (0.5 * nr) can sit below the generic
            // roughing table floor (e.g. 0.12 mm/rev in ISO M); allow the feed floor down to
            // the finishing chipbreaker's own minimum (0.05 mm/rev).
            if matches!(chip_name, "finish" | "polished_positive") {
                if let Some(c_lo) = chip_lo {
                    if hi < lo && c_lo <= hi {
                        lo = c_lo;
                    }
                }
            }
            feed = feed.min(hi).max(lo);
        }
    }
    if role.ends_with("finish") {
        if let Some(nr) = nose.filter(|&v| v > 0.0) {
            hi = hi.min(finish_feed(ra_um, nr)?);
            feed_basis = "sqrt(Ra_um*8*nose_radius_mm/1000)";
        } else {
            return Err(ScError::ValueError(
                "The standard finishing insert needs a positive nose radius.".to_string(),
            ));
        }
        feed = hi;
    }
    if matches!(role, "drill" | "ream") {
        let factor = if role == "drill" { 0.012 } else { 0.02 };
        feed = (diameter_mm * factor).min(hi).max(lo);
    }

    let mut lim_map: IndexMap<String, f64> = IndexMap::new();
    // The JSON value of limits["maximum_doc"] (Python keeps its int or float type).
    let mut max_doc_val: Option<Value> = None;
    if let Some(lim) = limits {
        for (k, v) in lim {
            match finite_val(Some(v)) {
                Some(fv) if fv > 0.0 => {
                    if k == "maximum_doc" {
                        max_doc_val = Some(v.clone());
                    }
                    lim_map.insert(k.clone(), fv);
                }
                _ => {
                    return Err(ScError::ValueError(
                        "The configured cutting limits must be finite and positive.".to_string(),
                    ))
                }
            }
        }
    }
    for name in ["maximum_feed", "maximum_doc", "max_rpm"] {
        if let Some(tv) = tool_row.get(name).filter(|v| !v.is_null()) {
            match finite_val(Some(tv)) {
                Some(fv) if fv > 0.0 => {
                    let prev = lim_map.get(name).copied().unwrap_or(f64::INFINITY);
                    if name == "maximum_doc" && fv < prev {
                        max_doc_val = Some(tv.clone());
                    }
                    lim_map.insert(name.to_string(), prev.min(fv));
                }
                _ => {
                    return Err(ScError::ValueError(
                        "The catalogue cutting limits must be finite and positive.".to_string(),
                    ))
                }
            }
        }
    }
    let feed_unit = tool_row
        .get("maximum_feed_unit")
        .and_then(|v| v.as_str())
        .unwrap_or("mm/rev");
    if let Some(&max_f) = lim_map.get("maximum_feed") {
        if feed_unit == "mm/rev" {
            hi = hi.min(max_f);
            feed = feed.min(hi);
        }
    }
    if let Some(&max_doc) = lim_map.get("maximum_doc") {
        if max_doc < ap {
            ap_val = max_doc_val.clone().unwrap_or_else(|| Value::from(max_doc));
        }
        ap = ap.min(max_doc);
    }
    let lim_rpm = lim_map.get("max_rpm").copied().unwrap_or(f64::INFINITY);
    let clamp = py_floor(max_rpm.min(lim_rpm))?;
    if lo > hi || !(feed.is_finite() && feed > 0.0 && ap.is_finite() && ap > 0.0 && clamp > 0) {
        return Err(ScError::ValueError(
            "The tool limits and cutting data have no valid intersection.".to_string(),
        ));
    }

    let vc_fraction = selection_fraction(selection, "vc_fraction")?;
    if let Some(vf) = vc_fraction {
        if SPEED_ROLES.contains(&role) {
            speed_fraction = vf;
            if vc_range.len() >= 2 {
                vc = vc_range[0] + vf * (vc_range[1] - vc_range[0]);
            }
        }
    }
    let feed_fraction = selection_fraction(selection, "feed_fraction")?;
    if let Some(ff) = feed_fraction {
        if FEED_ROLES.contains(&role) {
            feed = lo + ff * (hi - lo);
            feed_basis = "optimizer_fraction_of_limited_range";
        }
    }

    let mut power: Option<f64> = None;
    if FEED_ROLES.contains(&role) {
        let mut p = cutting_power_kw(material, vc, ap, feed)?;
        if let Some(plim) = power_limit_kw {
            if p > plim {
                let (grp, _) = material_key(material)?;
                let mc = root
                    .get("materials")
                    .and_then(|v| v.as_object())
                    .and_then(|m| m.get(&grp))
                    .and_then(|v| v.as_object())
                    .and_then(|g| g.get("specific_cutting_force"))
                    .and_then(|v| v.as_object())
                    .and_then(|s| s.get("mc"))
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                let kc1 = specific_cutting_force(material, 1.0)?;
                feed = feed.min((plim * 60000.0 / (vc * ap * kc1)).powf(1.0 / (1.0 - mc)));
                if feed < lo {
                    feed = lo;
                    ap = plim * 60000.0 / (vc * lo * specific_cutting_force(material, lo)?);
                    ap_val = Value::from(ap);
                }
                feed_basis = "spindle_power_limited";
                p = cutting_power_kw(material, vc, ap, feed)?;
                if !(ap > 0.05) {
                    return Err(ScError::ValueError(
                        "The usable spindle power cannot support this cut.".to_string(),
                    ));
                }
            }
        }
        power = Some(p);
    }

    let mut cutting_data_out = row.clone();
    cutting_data_out.insert(
        "feed_basis".to_string(),
        Value::String(feed_basis.to_string()),
    );
    cutting_data_out.insert("ra_target_um".to_string(), Value::from(ra_um));
    cutting_data_out.insert(
        "speed_selection_fraction".to_string(),
        Value::from(speed_fraction),
    );
    cutting_data_out.insert(
        "nose_radius_mm".to_string(),
        nose.map(Value::from).unwrap_or(Value::Null),
    );
    cutting_data_out.insert(
        "chipbreaker".to_string(),
        Value::String(chip_name.to_string()),
    );
    cutting_data_out.insert(
        "source_family".to_string(),
        row.get("_comment").cloned().unwrap_or(Value::Null),
    );

    // Python min(clamp, rpm): the int clamp unless the float rpm is smaller.
    let rpm_f = 1000.0 * vc / (PI * diameter_mm);
    let rpm = if rpm_f < clamp as f64 {
        Value::from(rpm_f)
    } else {
        Value::from(clamp)
    };
    let mut out = JsonMap::new();
    out.insert("feed".to_string(), Value::from(feed));
    out.insert("rpm".to_string(), rpm);
    out.insert(
        "cutting_power_kw".to_string(),
        power.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert("vc_m_min".to_string(), Value::from(vc));
    out.insert("max_rpm".to_string(), Value::from(clamp));
    out.insert("radial_step_mm".to_string(), ap_val);
    out.insert(
        "finish_allowance_mm".to_string(),
        root.get("finish_allowance_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert("cutting_data".to_string(), Value::Object(cutting_data_out));
    Ok(out)
}

// py: lathe_cam/cutting_data.py::_knurl_parameters @ 525110ad0045
pub fn _knurl_parameters(
    row: &JsonMap<String, Value>,
    tool_row: &JsonMap<String, Value>,
    diameter_mm: f64,
    max_rpm: f64,
    limits: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let dr = row
        .get("diameter_range_mm")
        .and_then(|v| v.as_array())
        .ok_or_else(|| ScError::KeyError("missing diameter_range_mm".to_string()))?;
    let lo = dr.first().and_then(|v| v.as_f64()).unwrap_or(0.0);
    let hi = dr.get(1).and_then(|v| v.as_f64()).unwrap_or(0.0);
    if !(lo <= diameter_mm && diameter_mm <= hi) {
        return Err(ScError::ValueError(
            "The knurl diameter is outside the sourced cutting data range.".to_string(),
        ));
    }
    let mut lim_map: IndexMap<String, f64> = IndexMap::new();
    if let Some(lim) = limits {
        for (k, v) in lim {
            match finite_val(Some(v)) {
                Some(fv) if fv > 0.0 => {
                    lim_map.insert(k.clone(), fv);
                }
                _ => {
                    return Err(ScError::ValueError(
                        "The configured cutting limits must be finite and positive.".to_string(),
                    ))
                }
            }
        }
    }
    for name in ["maximum_feed", "max_rpm"] {
        if let Some(tv) = tool_row.get(name).filter(|v| !v.is_null()) {
            match finite_val(Some(tv)) {
                Some(fv) if fv > 0.0 => {
                    let prev = lim_map.get(name).copied().unwrap_or(f64::INFINITY);
                    lim_map.insert(name.to_string(), prev.min(fv));
                }
                _ => {
                    return Err(ScError::ValueError(
                        "The catalogue cutting limits must be finite and positive.".to_string(),
                    ))
                }
            }
        }
    }
    let clamp = py_floor(max_rpm.min(lim_map.get("max_rpm").copied().unwrap_or(f64::INFINITY)))?;
    let vc_range: Vec<f64> = row
        .get("vc_m_min")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_f64()).collect())
        .unwrap_or_default();
    let vc = py_sum_f64(vc_range.iter().copied(), 0.0) / 2.0;
    let rpm = py_floor((clamp as f64).min(1000.0 * vc / (PI * diameter_mm)))?;
    let radial_feed = row
        .get("radial_feed_mm_rev")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let axial_feed = row
        .get("axial_feed_mm_rev")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let max_f = lim_map
        .get("maximum_feed")
        .copied()
        .unwrap_or(f64::INFINITY);
    if rpm < 1
        || !(vc.is_finite()
            && vc > 0.0
            && radial_feed.is_finite()
            && radial_feed > 0.0
            && axial_feed.is_finite()
            && axial_feed > 0.0)
        || radial_feed.max(axial_feed) > max_f
    {
        return Err(ScError::ValueError(
            "The tool limits and knurl cutting data have no valid intersection.".to_string(),
        ));
    }

    let mut cutting_data_out = row.clone();
    cutting_data_out.insert(
        "feed_basis".to_string(),
        Value::String("manufacturer_directional_reference_values".to_string()),
    );
    cutting_data_out.insert(
        "source_family".to_string(),
        row.get("_comment").cloned().unwrap_or(Value::Null),
    );

    let mut out = JsonMap::new();
    out.insert("feed".to_string(), Value::from(radial_feed));
    out.insert("axial_feed_mm_rev".to_string(), Value::from(axial_feed));
    out.insert("rpm".to_string(), Value::from(rpm));
    out.insert("vc_m_min".to_string(), Value::from(vc));
    out.insert("max_rpm".to_string(), Value::from(clamp));
    out.insert("cutting_data".to_string(), Value::Object(cutting_data_out));
    Ok(out)
}

// py: lathe_cam/cutting_data.py::edge_life_min @ f33f0c8c60c7
pub fn edge_life_min(cutting_data: Option<&JsonMap<String, Value>>) -> ScResult<Option<f64>> {
    let root = load_cutting_data()?;
    let empty = JsonMap::new();
    let data = root
        .get("hardness_correction")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty);
    let Some(cd) = cutting_data else {
        return Ok(None);
    };
    let Some(vc_arr) = cd.get("vc_m_min").and_then(|v| v.as_array()) else {
        return Ok(None);
    };
    if vc_arr.len() != 2 {
        return Ok(None);
    }
    let (Some(v0), Some(v1)) = (finite_val(vc_arr.first()), finite_val(vc_arr.get(1))) else {
        return Ok(None);
    };
    if !(v0 > 0.0 && v1 > 0.0) {
        return Ok(None);
    }
    let fraction = match cd.get("speed_selection_fraction") {
        None => 0.5,
        Some(v) => match finite_val(Some(v)) {
            Some(f) => f,
            None => return Ok(None),
        },
    };
    let Some(base_life) = data
        .get("edge_life_min")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
    else {
        return Ok(None);
    };
    let taylor_n = data
        .get("taylor_n")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing taylor_n".to_string()))?;
    let middle = (v0 + v1) / 2.0;
    let planned = v0 + fraction * (v1 - v0);
    Ok(Some(base_life * (middle / planned).powf(1.0 / taylor_n)))
}

// py: lathe_cam/cutting_data.py::tool_life @ 14b674a469b6
pub fn tool_life(result: &mut JsonMap<String, Value>) -> ScResult<()> {
    let mut by_tool: IndexMap<String, (f64, f64)> = IndexMap::new();
    let mut hardness_hb: Option<Value> = None;

    if let Some(ops) = result.get("operations").and_then(|v| v.as_array()) {
        for op_val in ops {
            let Some(op) = op_val.as_object() else {
                continue;
            };
            if hardness_hb.is_none() {
                if let Some(h) = op
                    .get("cutting_data")
                    .and_then(|v| v.as_object())
                    .and_then(|cd| cd.get("hardness"))
                    .and_then(|v| v.as_object())
                {
                    hardness_hb = h.get("hardness_hb").cloned();
                }
            }
            let Some(key) = op.get("tool_key").and_then(|v| v.as_str()) else {
                continue;
            };
            let Some(seconds) = finite_val(op.get("cycle_time_s")).filter(|&s| s > 0.0) else {
                continue;
            };
            let cd = op.get("cutting_data").and_then(|v| v.as_object());
            let Some(life) = edge_life_min(cd)? else {
                continue;
            };
            let (minutes, shortest) = by_tool.get(key).copied().unwrap_or((0.0, f64::INFINITY));
            by_tool.insert(
                key.to_string(),
                (minutes + seconds / 60.0, shortest.min(life)),
            );
        }
    }

    if let Some(Value::Array(tools)) = result.get_mut("tools") {
        for tool_val in tools {
            if let Some(tool) = tool_val.as_object_mut() {
                let key_opt = tool
                    .get("tool_key")
                    .and_then(|v| v.as_str())
                    .map(|s| s.to_string());
                if let Some(key) = key_opt {
                    if let Some(&(minutes, life)) = by_tool.get(&key) {
                        let mut tl = JsonMap::new();
                        tl.insert("edge_life_min".to_string(), Value::from(py_round(life, 3)));
                        tl.insert(
                            "cutting_min_per_part".to_string(),
                            Value::from(py_round(minutes, 4)),
                        );
                        tl.insert(
                            "parts_per_edge".to_string(),
                            Value::from(py_round(life / minutes, 3)),
                        );
                        tl.insert(
                            "hardness_hb".to_string(),
                            hardness_hb.clone().unwrap_or(Value::Null),
                        );
                        tl.insert(
                            "basis".to_string(),
                            Value::String("catalogue_edge_life_at_middle_vc_taylor".to_string()),
                        );
                        tool.insert("tool_life".to_string(), Value::Object(tl));
                    }
                }
            }
        }
    }
    Ok(())
}

// py: lathe_cam/cutting_data.py::removal_rate_check @ 9d508b7022a6
pub fn removal_rate_check(
    material: &Value,
    removed_mm3: f64,
    cutting_s: f64,
    available_q_cm3_min: f64,
    min_rpm_fraction: f64,
) -> ScResult<JsonMap<String, Value>> {
    let (group, _) = material_key(material)?;
    let resolved = resolve_material(material)?;
    let root = load_cutting_data()?;
    let bounds = root
        .get("materials")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get(&group))
        .and_then(|v| v.as_object())
        .and_then(|g| g.get("removal_rate_cm3_min"))
        .and_then(|v| v.as_array())
        .ok_or_else(|| ScError::KeyError("missing removal_rate_cm3_min".to_string()))?;
    let b0 = bounds.first().and_then(|v| v.as_f64()).unwrap_or(0.0);
    let b1 = bounds.get(1).and_then(|v| v.as_f64()).unwrap_or(0.0);

    let rate = if cutting_s > 0.0 {
        Some(0.06 * removed_mm3 / cutting_s)
    } else {
        None
    };
    let lower = b0.min(available_q_cm3_min * 0.005) * min_rpm_fraction;
    let upper = b1.min(available_q_cm3_min * 1.5);
    let ok = removed_mm3 <= 1e-3
        || rate
            .map(|r| r.is_finite() && lower <= r && r <= upper)
            .unwrap_or(false);

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert(
        "iso_group".to_string(),
        resolved.iso_group.map(Value::String).unwrap_or(Value::Null),
    );
    if group != "P" {
        out.insert("material_class".to_string(), Value::String(resolved.name));
        out.insert("abrasive".to_string(), Value::Bool(resolved.abrasive));
    }
    out.insert("removed_mm3".to_string(), Value::from(removed_mm3));
    out.insert("cutting_s".to_string(), Value::from(cutting_s));
    out.insert(
        "removal_rate_cm3_min".to_string(),
        rate.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "plausible_range_cm3_min".to_string(),
        Value::Array(vec![Value::from(lower), Value::from(upper)]),
    );
    out.insert(
        "basis".to_string(),
        Value::String(
            "chip_volume / independently_replayed_feed_time; scrap_and_rapids_excluded".to_string(),
        ),
    );
    Ok(out)
}
