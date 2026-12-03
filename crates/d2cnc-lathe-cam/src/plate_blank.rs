//! Round blank cut from plate for short turned discs (capability plate_blank_v1, step-classifier#148).

use std::f64::consts::PI;

use sc_py::{py_round, py_sorted_by_key, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cutting_data::{lookup_cutting_data, specific_cutting_force, spindle_power_limit_kw};
use crate::sawn_blank::{
    _number, _speed_table, face_stock, gas_speed, BAR_PART_OFF, FUEL_GASES, GAS_CUTTER,
    JAW_CLEARANCE_MM, SAWN_SLICE, TOL,
};

pub const CAPABILITY: &str = "plate_blank_v1";
pub const PLATE_BLANK: &str = "plate_blank";
pub const LASER: &str = "laser";
pub const METHODS: &[&str] = &[LASER, GAS_CUTTER];
pub const ROUTES: &[&str] = &[BAR_PART_OFF, SAWN_SLICE, PLATE_BLANK];
pub const COMMON_KEYS: &[&str] = &[
    "cut_accuracy_mm",
    "heat_affected_mm",
    "kerf_mm",
    "speed_table",
    "rate_inr_per_hour",
    "materials",
];
pub const LASER_METHOD_KEYS: &[&str] = &["pierce_s"];
pub const GAS_CUTTER_METHOD_KEYS: &[&str] = &["preheat_s"];
pub const ZERO_ALLOWED: &[&str] = &[
    "cut_accuracy_mm",
    "heat_affected_mm",
    "kerf_mm",
    "pierce_s",
    "preheat_s",
];
// The checks of a cutter, in their order (`cuts`, `choose_blank`).
pub const REASONS: &[&str] = &[
    "cutter_values_missing",
    "cutter_fuel_gas_unknown",
    "cutter_material_not_cut",
    "plate_outside_cutter_range",
    "plate_beyond_speed_table",
    "blank_exceeds_machine",
];

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_f64(v: Option<&Value>, key: &str) -> ScResult<f64> {
    opt_f64(v).ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn parse_speed_table_val(v: Option<&Value>) -> Vec<(f64, f64)> {
    v.and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|row| {
            let a = row.as_array()?;
            Some((opt_f64(a.first())?, opt_f64(a.get(1))?))
        })
        .collect()
}

fn reason_rank(reason: &str) -> usize {
    REASONS.iter().position(|&r| r == reason).unwrap_or(0)
}

fn route_rank(route: &str) -> usize {
    ROUTES
        .iter()
        .position(|&r| r == route)
        .unwrap_or(ROUTES.len())
}

// py: lathe_cam/plate_blank.py::_plates @ c792ab468120
pub fn _plates(value: &Value) -> ScResult<Vec<JsonMap<String, Value>>> {
    let Some(arr) = value.as_array() else {
        return Err(ScError::ValueError(
            "stock.plates must be a list of plates.".to_string(),
        ));
    };
    let mut out: Vec<JsonMap<String, Value>> = Vec::with_capacity(arr.len());
    for (index, item_val) in arr.iter().enumerate() {
        let path = format!("stock.plates[{index}]");
        let Some(item) = item_val.as_object() else {
            return Err(ScError::ValueError(format!(
                "{path} must have thickness_mm and rate_inr_per_kg."
            )));
        };
        let thickness = _number(
            item.get("thickness_mm"),
            &format!("{path}.thickness_mm"),
            false,
        )?;
        let rate = _number(
            item.get("rate_inr_per_kg"),
            &format!("{path}.rate_inr_per_kg"),
            false,
        )?;
        let (Some(thickness), Some(rate)) = (thickness, rate) else {
            return Err(ScError::ValueError(format!(
                "{path} must have thickness_mm and rate_inr_per_kg."
            )));
        };
        let mut row = JsonMap::new();
        row.insert("thickness_mm".to_string(), Value::from(thickness));
        row.insert("rate_inr_per_kg".to_string(), Value::from(rate));
        out.push(row);
    }
    let out = py_sorted_by_key(
        out,
        |plate| PyFloat(opt_f64(plate.get("thickness_mm")).unwrap_or(0.0)),
        false,
    );
    if out.windows(2).any(|w| {
        let a = opt_f64(w[0].get("thickness_mm")).unwrap_or(0.0);
        let b = opt_f64(w[1].get("thickness_mm")).unwrap_or(0.0);
        (a - b).abs() < TOL
    }) {
        return Err(ScError::ValueError(
            "stock.plates has two plates of one thickness.".to_string(),
        ));
    }
    Ok(out)
}

// py: lathe_cam/plate_blank.py::cutters @ 8e484338f458
pub fn cutters(request: &JsonMap<String, Value>) -> ScResult<Vec<JsonMap<String, Value>>> {
    let machines = request.get("machines").and_then(Value::as_object);
    let Some(items_val) = machines
        .and_then(|m| m.get("profile_cutters"))
        .filter(|v| !v.is_null())
    else {
        return Ok(Vec::new());
    };
    let Some(items) = items_val.as_array() else {
        return Err(ScError::ValueError(
            "machines.profile_cutters must be a list.".to_string(),
        ));
    };

    let mut out = Vec::with_capacity(items.len());
    for (index, item_val) in items.iter().enumerate() {
        let path = format!("machines.profile_cutters[{index}]");
        let Some(item) = item_val.as_object() else {
            return Err(ScError::ValueError(format!(
                "{path} must be an object with an id."
            )));
        };
        let Some(id_str) = item
            .get("id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            return Err(ScError::ValueError(format!(
                "{path} must be an object with an id."
            )));
        };
        let Some(method) = item
            .get("method")
            .and_then(Value::as_str)
            .filter(|m| METHODS.contains(m))
        else {
            return Err(ScError::ValueError(format!(
                "{path}.method must be laser or gas_cutter."
            )));
        };

        let mut cutter = JsonMap::new();
        cutter.insert("id".to_string(), Value::String(id_str.to_string()));
        cutter.insert("method".to_string(), Value::String(method.to_string()));
        for key in [
            "cut_accuracy_mm",
            "heat_affected_mm",
            "kerf_mm",
            "rate_inr_per_hour",
            "pierce_s",
            "preheat_s",
            "min_thickness_mm",
            "max_thickness_mm",
        ] {
            let num = _number(
                item.get(key),
                &format!("{path}.{key}"),
                ZERO_ALLOWED.contains(&key),
            )?;
            cutter.insert(key.to_string(), num.map(Value::from).unwrap_or(Value::Null));
        }
        if let (Some(lo), Some(hi)) = (
            opt_f64(cutter.get("min_thickness_mm")),
            opt_f64(cutter.get("max_thickness_mm")),
        ) {
            if lo > hi {
                return Err(ScError::ValueError(format!(
                    "{path}.min_thickness_mm is more than max_thickness_mm."
                )));
            }
        }

        let materials_val = match item.get("materials") {
            None | Some(Value::Null) => Value::Null,
            Some(Value::Array(arr)) => {
                let mut norm = Vec::with_capacity(arr.len());
                for m in arr {
                    let Some(s) = m.as_str().filter(|s| !s.is_empty()) else {
                        return Err(ScError::ValueError(format!(
                            "{path}.materials must be a list of material family keys."
                        )));
                    };
                    norm.push(Value::String(s.trim().to_lowercase()));
                }
                Value::Array(norm)
            }
            Some(_) => {
                return Err(ScError::ValueError(format!(
                    "{path}.materials must be a list of material family keys."
                )));
            }
        };
        cutter.insert("materials".to_string(), materials_val);

        let st = _speed_table(item.get("speed_table"), &format!("{path}.speed_table"))?;
        cutter.insert(
            "speed_table".to_string(),
            match st {
                None => Value::Null,
                Some(rows) => Value::Array(
                    rows.into_iter()
                        .map(|(t, s)| Value::Array(vec![Value::from(t), Value::from(s)]))
                        .collect(),
                ),
            },
        );

        let fuel_val = match item.get("fuel_gas") {
            None | Some(Value::Null) => Value::Null,
            Some(Value::String(s)) if !s.is_empty() => Value::String(s.clone()),
            Some(_) => {
                return Err(ScError::ValueError(format!(
                    "{path}.fuel_gas must be a fuel gas key."
                )));
            }
        };
        cutter.insert("fuel_gas".to_string(), fuel_val);

        let method_keys = if method == LASER {
            LASER_METHOD_KEYS
        } else {
            GAS_CUTTER_METHOD_KEYS
        };
        let mut missing: Vec<Value> = Vec::new();
        for &key in COMMON_KEYS.iter().chain(method_keys.iter()) {
            if cutter.get(key).is_none_or(Value::is_null) {
                missing.push(Value::String(key.to_string()));
            }
        }
        cutter.insert("missing".to_string(), Value::Array(missing));
        out.push(cutter);
    }
    Ok(out)
}

// py: lathe_cam/plate_blank.py::inputs @ baebf66d099a
pub fn inputs(request: &JsonMap<String, Value>) -> ScResult<Option<JsonMap<String, Value>>> {
    let stock = request.get("stock").and_then(Value::as_object);
    let Some(plates_val) = stock.and_then(|s| s.get("plates")).filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let plates = _plates(plates_val)?;
    let density = _number(
        stock.and_then(|s| s.get("density_g_cm3")),
        "stock.density_g_cm3",
        false,
    )?;
    let bar_rate = _number(
        stock.and_then(|s| s.get("bar_rate_inr_per_kg")),
        "stock.bar_rate_inr_per_kg",
        false,
    )?;
    let options = request.get("options").and_then(Value::as_object);
    let lathe_rate = _number(
        options.and_then(|o| o.get("machine_rate_inr_per_hour")),
        "options.machine_rate_inr_per_hour",
        false,
    )?;
    let mut missing: Vec<Value> = Vec::new();
    for (path, val) in [
        ("stock.density_g_cm3", density),
        ("stock.bar_rate_inr_per_kg", bar_rate),
        ("options.machine_rate_inr_per_hour", lathe_rate),
    ] {
        if val.is_none() {
            missing.push(Value::String(path.to_string()));
        }
    }
    let mut out = JsonMap::new();
    out.insert(
        "plates".to_string(),
        Value::Array(plates.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "density_g_cm3".to_string(),
        density.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "bar_rate_inr_per_kg".to_string(),
        bar_rate.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "lathe_rate_inr_per_hour".to_string(),
        lathe_rate.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "cutters".to_string(),
        Value::Array(cutters(request)?.into_iter().map(Value::Object).collect()),
    );
    out.insert("missing".to_string(), Value::Array(missing));
    Ok(Some(out))
}

// py: lathe_cam/plate_blank.py::_segments @ eac7bc86f890
pub fn _segments(features: &[JsonMap<String, Value>], side: &str) -> Vec<((f64, f64), (f64, f64))> {
    let mut out = Vec::new();
    for feature in features {
        if feature.get("side").and_then(Value::as_str) != Some(side) {
            continue;
        }
        let pts: Vec<(f64, f64)> = feature
            .get("points_zr")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|p| {
                let a = p.as_array()?;
                Some((opt_f64(a.first())?, opt_f64(a.get(1))?))
            })
            .collect();
        for w in pts.windows(2) {
            out.push((w[0], w[1]));
        }
    }
    out
}

// py: lathe_cam/plate_blank.py::part_size @ 10cea2e6e5e9
pub fn part_size(features: &[JsonMap<String, Value>]) -> (f64, f64) {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut r_max = f64::NEG_INFINITY;
    for f in features {
        if let Some(pts) = f.get("points_zr").and_then(Value::as_array) {
            for p in pts {
                if let Some(a) = p.as_array() {
                    if let (Some(z), Some(r)) = (opt_f64(a.first()), opt_f64(a.get(1))) {
                        z_min = z_min.min(z);
                        z_max = z_max.max(z);
                        r_max = r_max.max(r);
                    }
                }
            }
        }
    }
    (z_max - z_min, 2.0 * r_max)
}

// py: lathe_cam/plate_blank.py::disc_shape @ 1621f76ebad6
pub fn disc_shape(features: &[JsonMap<String, Value>]) -> bool {
    let (length, diameter) = part_size(features);
    length < diameter - TOL
}

// py: lathe_cam/plate_blank.py::part_volume @ b85013f84a48
pub fn part_volume(features: &[JsonMap<String, Value>]) -> f64 {
    let swept = |side: &str| -> f64 {
        let mut total = 0.0_f64;
        for ((z0, r0), (z1, r1)) in _segments(features, side) {
            total += PI / 3.0 * (r0 * r0 + r0 * r1 + r1 * r1) * (z1 - z0).abs();
        }
        total
    };
    0.0_f64.max(swept("od") - swept("id"))
}

// py: lathe_cam/plate_blank.py::min_thickness @ 6b4813c4a394
pub fn min_thickness(length: f64, face_mm: f64, grip_mm: f64, corner_mm: f64) -> f64 {
    let side_2 = face_mm.max(2.0 * grip_mm + corner_mm + JAW_CLEARANCE_MM - length);
    length + face_mm + side_2
}

// py: lathe_cam/plate_blank.py::blank_plan @ e041eba6f361
pub fn blank_plan(part_z: (f64, f64), thickness: f64, face_mm: f64) -> JsonMap<String, Value> {
    let length = part_z.1 - part_z.0;
    let mut out = JsonMap::new();
    out.insert("part_length_mm".to_string(), Value::from(length));
    out.insert("face_allowance_side_1_mm".to_string(), Value::from(face_mm));
    out.insert(
        "face_allowance_side_2_mm".to_string(),
        Value::from(thickness - length - face_mm),
    );
    out.insert("slice_length_mm".to_string(), Value::from(thickness));
    out.insert("bar_length_mm".to_string(), Value::from(thickness));
    out
}

// py: lathe_cam/plate_blank.py::blank_diameter @ b116e3900661
pub fn blank_diameter(
    part_diameter: f64,
    radial_mm: f64,
    cutter: &JsonMap<String, Value>,
) -> ScResult<f64> {
    Ok(part_diameter + 2.0 * face_stock(cutter, radial_mm)?)
}

// py: lathe_cam/plate_blank.py::cut_seconds @ bc77d6fbd7cf
pub fn cut_seconds(
    cutter: &JsonMap<String, Value>,
    thickness: f64,
    diameter: f64,
) -> ScResult<Option<f64>> {
    let table = parse_speed_table_val(cutter.get("speed_table"));
    let Some(speed) = gas_speed(&table, thickness) else {
        return Ok(None);
    };
    let start = if cutter.get("method").and_then(Value::as_str) == Some(LASER) {
        val_f64(cutter.get("pierce_s"), "pierce_s")?
    } else {
        val_f64(cutter.get("preheat_s"), "preheat_s")?
    };
    Ok(Some(60.0 * PI * diameter / speed + start))
}

// py: lathe_cam/plate_blank.py::cuts @ a4b93886c8c8
pub fn cuts(
    cutter: &JsonMap<String, Value>,
    thickness: f64,
    family: Option<&str>,
) -> Option<&'static str> {
    if cutter
        .get("missing")
        .and_then(Value::as_array)
        .is_some_and(|m| !m.is_empty())
    {
        return Some("cutter_values_missing");
    }
    if cutter.get("method").and_then(Value::as_str) == Some(GAS_CUTTER) {
        if let Some(fg) = cutter.get("fuel_gas").and_then(Value::as_str) {
            if !FUEL_GASES.contains(&fg) {
                return Some("cutter_fuel_gas_unknown");
            }
        }
    }
    let fam = family.unwrap_or("").trim().to_lowercase();
    if !fam.is_empty() {
        let has_fam = cutter
            .get("materials")
            .and_then(Value::as_array)
            .is_some_and(|mats| mats.iter().any(|m| m.as_str() == Some(fam.as_str())));
        if !has_fam {
            return Some("cutter_material_not_cut");
        }
    }
    let low = opt_f64(cutter.get("min_thickness_mm"));
    let high = opt_f64(cutter.get("max_thickness_mm"));
    if low.is_some_and(|lo| thickness < lo - TOL) || high.is_some_and(|hi| thickness > hi + TOL) {
        return Some("plate_outside_cutter_range");
    }
    let table = parse_speed_table_val(cutter.get("speed_table"));
    if table.last().is_none_or(|&(t, _)| thickness > t + TOL) {
        return Some("plate_beyond_speed_table");
    }
    None
}

// py: lathe_cam/plate_blank.py::plate_area @ 1868bfe66e92
pub fn plate_area(cutter: &JsonMap<String, Value>, diameter: f64) -> ScResult<f64> {
    let side = diameter + val_f64(cutter.get("kerf_mm"), "kerf_mm")?;
    Ok(side * side)
}

// py: lathe_cam/plate_blank.py::choose_blank @ 4996303ff5ee
#[allow(clippy::too_many_arguments)]
pub fn choose_blank(
    data: &JsonMap<String, Value>,
    length: f64,
    part_diameter: f64,
    face_mm: f64,
    radial_mm: f64,
    grip_mm: f64,
    corner_mm: f64,
    family: Option<&str>,
    max_diameter: Option<f64>,
) -> ScResult<Result<JsonMap<String, Value>, &'static str>> {
    let plates_all: Vec<&JsonMap<String, Value>> = data
        .get("plates")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    if plates_all.is_empty() {
        return Ok(Err("plate_missing"));
    }
    let need = min_thickness(length, face_mm, grip_mm, corner_mm);
    let plates: Vec<&JsonMap<String, Value>> = plates_all
        .into_iter()
        .filter(|plate| opt_f64(plate.get("thickness_mm")).is_some_and(|t| t + TOL >= need))
        .collect();
    if plates.is_empty() {
        return Ok(Err("plate_too_thin"));
    }
    let cutters_all: Vec<&JsonMap<String, Value>> = data
        .get("cutters")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    if cutters_all.is_empty() {
        return Ok(Err("cutter_missing"));
    }

    let density = opt_f64(data.get("density_g_cm3"));
    let mut options: Vec<JsonMap<String, Value>> = Vec::new();
    let mut reasons: Vec<&'static str> = Vec::new();
    for (plate_idx, plate) in plates.iter().enumerate() {
        let thickness = val_f64(plate.get("thickness_mm"), "thickness_mm")?;
        let plate_rate = val_f64(plate.get("rate_inr_per_kg"), "rate_inr_per_kg")?;
        for cutter in &cutters_all {
            let mut reason = cuts(cutter, thickness, family);
            let mut diameter = 0.0_f64;
            if reason.is_none() {
                diameter = blank_diameter(part_diameter, radial_mm, cutter)?;
                if max_diameter.is_some_and(|md| diameter > md + TOL) {
                    reason = Some("blank_exceeds_machine");
                }
            }
            if let Some(r) = reason {
                if plate_idx == 0 {
                    reasons.push(r);
                }
                continue;
            }
            let seconds = cut_seconds(cutter, thickness, diameter)?
                .ok_or_else(|| ScError::ValueError("cut_seconds returned None".to_string()))?;
            let area = plate_area(cutter, diameter)?;
            let mass = density.map(|d| area * thickness * d / 1e6);
            let material = mass.map(|m| m * plate_rate);
            let cutter_rate = val_f64(cutter.get("rate_inr_per_hour"), "rate_inr_per_hour")?;
            let cut = seconds / 3600.0 * cutter_rate;
            let mut opt = JsonMap::new();
            opt.insert("plate".to_string(), Value::Object((*plate).clone()));
            opt.insert("cutter".to_string(), Value::Object((*cutter).clone()));
            opt.insert("thickness_mm".to_string(), Value::from(thickness));
            opt.insert("diameter_mm".to_string(), Value::from(diameter));
            opt.insert("seconds".to_string(), Value::from(seconds));
            opt.insert("plate_area_mm2".to_string(), Value::from(area));
            opt.insert(
                "mass_kg".to_string(),
                mass.map(Value::from).unwrap_or(Value::Null),
            );
            opt.insert(
                "material_inr".to_string(),
                material.map(Value::from).unwrap_or(Value::Null),
            );
            opt.insert("cut_inr".to_string(), Value::from(cut));
            opt.insert("min_thickness_mm".to_string(), Value::from(need));
            options.push(opt);
        }
    }
    if options.is_empty() {
        let best_reason = reasons
            .into_iter()
            .max_by_key(|r| reason_rank(r))
            .unwrap_or("cutter_missing");
        return Ok(Err(best_reason));
    }

    let opt_key = |o: &JsonMap<String, Value>| {
        let mat = opt_f64(o.get("material_inr")).unwrap_or(0.0);
        let cut = opt_f64(o.get("cut_inr")).unwrap_or(0.0);
        let thick = opt_f64(o.get("thickness_mm")).unwrap_or(0.0);
        let cid = o
            .get("cutter")
            .and_then(Value::as_object)
            .and_then(|c| c.get("id"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        (PyFloat(mat + cut), PyFloat(thick), cid)
    };
    let mut best_idx = 0usize;
    let mut best_k = opt_key(&options[0]);
    for (i, opt) in options.iter().enumerate().skip(1) {
        let k = opt_key(opt);
        if k < best_k {
            best_k = k;
            best_idx = i;
        }
    }
    Ok(Ok(options.swap_remove(best_idx)))
}

// py: lathe_cam/plate_blank.py::removal_rate @ a5cfc5edfd99
pub fn removal_rate(material: &Value, machine: Option<&JsonMap<String, Value>>) -> Option<f64> {
    let row = lookup_cutting_data(material, "od_rough", "carbide").ok()?;
    let feeds = row.get("feed_mm_rev")?.as_array()?;
    let feed = feeds.iter().filter_map(|v| opt_f64(Some(v))).sum::<f64>() / 2.0;
    let vc0 = opt_f64(row.get("vc_m_min")?.as_array()?.first())?;
    let max_ap = opt_f64(row.get("max_ap_mm"))?;
    let mut rate = vc0 * 1000.0 / 60.0 * feed * max_ap;
    if let Some(power) = spindle_power_limit_kw(machine).filter(|&p| p != 0.0) {
        if let Ok(kc) = specific_cutting_force(material, feed) {
            rate = rate.min(power * 1e6 / kc);
        }
    }
    Some(rate)
}

// py: lathe_cam/plate_blank.py::part_off_seconds @ be75b0d9a678
pub fn part_off_seconds(
    material: &Value,
    radius: f64,
    inner: f64,
    max_rpm: Option<f64>,
) -> Option<f64> {
    let row = lookup_cutting_data(material, "part_off", "carbide").ok()?;
    let vc_arr = row.get("vc_m_min")?.as_array()?;
    let feed_arr = row.get("feed_mm_rev")?.as_array()?;
    let vc = vc_arr.iter().filter_map(|v| opt_f64(Some(v))).sum::<f64>() / 2.0 * 1000.0;
    let feed = feed_arr
        .iter()
        .filter_map(|v| opt_f64(Some(v)))
        .sum::<f64>()
        / 2.0;
    let rpm = max_rpm.filter(|&r| r != 0.0);
    let clamp = rpm.map_or(0.0, |r| vc / (2.0 * PI * r));
    let boundary = clamp.max(inner);
    let outer = if radius > boundary {
        PI * (radius * radius - boundary * boundary) / (vc * feed)
    } else {
        0.0
    };
    let inside = match rpm {
        Some(r) if clamp > inner => (clamp.min(radius) - inner) / (feed * r),
        _ => 0.0,
    };
    Some(60.0 * (outer + inside))
}

// py: lathe_cam/plate_blank.py::route_estimate @ 89d8bc7561c8
#[allow(clippy::too_many_arguments)]
pub fn route_estimate(
    route: &str,
    data: &JsonMap<String, Value>,
    mass_kg: f64,
    rate_inr_per_kg: Option<f64>,
    cut_s: f64,
    cut_rate: Option<f64>,
    removed_mm3: f64,
    removal: Option<f64>,
    part_off_s: Option<f64>,
    second_setup_s: f64,
) -> JsonMap<String, Value> {
    let rem_s = match removal.filter(|&r| r != 0.0) {
        Some(r) => removed_mm3 / r,
        None => 0.0,
    };
    let lathe_s = rem_s + part_off_s.unwrap_or(0.0) + second_setup_s;
    let lathe_rate = opt_f64(data.get("lathe_rate_inr_per_hour"));
    let material = rate_inr_per_kg.map(|r| mass_kg * r);
    let cut = match cut_rate {
        Some(cr) => Some(cut_s / 3600.0 * cr),
        None if cut_s == 0.0 => Some(0.0),
        None => None,
    };
    let lathe = lathe_rate.map(|lr| lathe_s / 3600.0 * lr);

    let mat_r = _r(material);
    let cut_r = _r(cut);
    let lathe_r = _r(lathe);

    let mut row = JsonMap::new();
    row.insert("route".to_string(), Value::String(route.to_string()));
    row.insert("available".to_string(), Value::Bool(true));
    row.insert("mass_kg".to_string(), Value::from(py_round(mass_kg, 4)));
    row.insert(
        "material_inr".to_string(),
        mat_r.map(Value::from).unwrap_or(Value::Null),
    );
    row.insert("cut_s".to_string(), Value::from(py_round(cut_s, 3)));
    row.insert(
        "cut_inr".to_string(),
        cut_r.map(Value::from).unwrap_or(Value::Null),
    );
    row.insert(
        "lathe_estimate_s".to_string(),
        Value::from(py_round(lathe_s, 3)),
    );
    row.insert(
        "lathe_inr".to_string(),
        lathe_r.map(Value::from).unwrap_or(Value::Null),
    );
    let mut assumed_zero: Vec<Value> = Vec::new();
    for (key, val) in [
        ("material_inr", mat_r),
        ("cut_inr", cut_r),
        ("lathe_inr", lathe_r),
    ] {
        if val.is_none() {
            assumed_zero.push(Value::String(key.to_string()));
        }
    }
    row.insert("assumed_zero".to_string(), Value::Array(assumed_zero));
    let total = mat_r.unwrap_or(0.0) + cut_r.unwrap_or(0.0) + lathe_r.unwrap_or(0.0);
    row.insert("cost_inr".to_string(), Value::from(py_round(total, 2)));
    row
}

// py: lathe_cam/plate_blank.py::_r @ 0dc83658fdcd
pub fn _r(value: Option<f64>) -> Option<f64> {
    value.map(|v| py_round(v, 2))
}

// py: lathe_cam/plate_blank.py::unavailable @ 1f87740e5f68
pub fn unavailable(
    route: &str,
    reason: &str,
    values: JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("route".to_string(), Value::String(route.to_string()));
    out.insert("available".to_string(), Value::Bool(false));
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    for (k, v) in values {
        out.insert(k, v);
    }
    out
}

// py: lathe_cam/plate_blank.py::cheapest @ 270dc618a271
pub fn cheapest(rows: &[JsonMap<String, Value>]) -> Option<String> {
    let usable: Vec<&JsonMap<String, Value>> = rows
        .iter()
        .filter(|row| row.get("available").and_then(Value::as_bool) == Some(true))
        .collect();
    if usable.is_empty() {
        return None;
    }
    let key = |row: &JsonMap<String, Value>| {
        let cost = opt_f64(row.get("cost_inr")).unwrap_or(f64::INFINITY);
        let route = row.get("route").and_then(Value::as_str).unwrap_or("");
        (PyFloat(cost), route_rank(route))
    };
    let mut best = usable[0];
    let mut best_k = key(best);
    for &row in &usable[1..] {
        let k = key(row);
        if k < best_k {
            best_k = k;
            best = row;
        }
    }
    best.get("route")
        .and_then(Value::as_str)
        .map(str::to_string)
}

// py: lathe_cam/plate_blank.py::bar_volume @ 9698fd527808
pub fn bar_volume(diameter: f64, length: f64) -> f64 {
    PI / 4.0 * diameter * diameter * length
}

// py: lathe_cam/plate_blank.py::bar_mass @ 1e32d26d2eee
pub fn bar_mass(diameter: f64, length: f64, density: f64) -> f64 {
    bar_volume(diameter, length) * density / 1e6
}
