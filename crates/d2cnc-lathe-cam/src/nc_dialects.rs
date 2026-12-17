//! Explicit offline semantics, never a controller compatibility declaration.
//! Ported 1:1 from `lathe_cam/nc_dialects.py`.

use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::finite_f64;
use crate::teaching_replay::{g71_passes, DIALECT};

#[derive(Debug, Clone, PartialEq)]
pub struct TeachingDialect {
    pub name: String,
    pub coordinate_system: String,
    pub diameter_x: bool,
    pub default_absolute: bool,
    pub g32_m4_phase_sign: i64,
    pub supported_g: Vec<i64>,
    pub supported_m: Vec<i64>,
}

pub fn dialects() -> IndexMap<String, TeachingDialect> {
    let default_g = vec![
        0, 1, 2, 3, 4, 17, 18, 21, 32, 40, 54, 55, 56, 57, 58, 59, 70, 71, 80, 90, 97, 98, 99,
    ];
    let default_m = vec![0, 1, 3, 4, 5, 8, 9, 30, 133, 134, 135, 154, 155];
    let mut m = IndexMap::new();
    m.insert(
        "stepsorter_turning_v2".to_string(),
        TeachingDialect {
            name: "stepsorter_turning_v2".to_string(),
            coordinate_system: "rz".to_string(),
            diameter_x: true,
            default_absolute: true,
            g32_m4_phase_sign: 1,
            supported_g: default_g.clone(),
            supported_m: default_m.clone(),
        },
    );
    m.insert(
        "stepsorter_milling_v1".to_string(),
        TeachingDialect {
            name: "stepsorter_milling_v1".to_string(),
            coordinate_system: "xyz".to_string(),
            diameter_x: false,
            default_absolute: true,
            g32_m4_phase_sign: 1,
            supported_g: default_g,
            supported_m: default_m,
        },
    );
    m.insert(
        "syntec_22ta_lathe".to_string(),
        TeachingDialect {
            name: "syntec_22ta_lathe".to_string(),
            coordinate_system: "rz".to_string(),
            diameter_x: true,
            default_absolute: true,
            g32_m4_phase_sign: 1,
            supported_g: vec![
                0, 1, 2, 3, 4, 18, 21, 28, 32, 40, 50, 52, 54, 55, 74, 76, 80, 84, 96, 97, 99,
            ],
            supported_m: vec![0, 1, 3, 4, 5, 8, 9, 21, 22, 30],
        },
    );
    m
}

// G76 aa words that the engine posts: 60 (ISO metric) and 30 (ISO 2904 trapezoidal, step-classifier#138).
pub const G76_PROFILE_ANGLES: [i64; 2] = [60, 30];

// py: lathe_cam/nc_dialects.py::expand_g76 @ 1d585347d3ed
pub fn expand_g76(
    first: &IndexMap<String, f64>,
    second: &IndexMap<String, f64>,
    start: &IndexMap<String, f64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let first_ok = first.len() == 3
        && first.contains_key("P")
        && first.contains_key("Q")
        && first.contains_key("R");
    let second_ok = second.len() == 6
        && second.contains_key("X")
        && second.contains_key("Z")
        && second.contains_key("R")
        && second.contains_key("P")
        && second.contains_key("Q")
        && second.contains_key("F");
    if !first_ok || !second_ok {
        return Err(ScError::ValueError(
            "G76 requires explicit two-block P/Q/R and X/Z/R/P/Q/F".to_string(),
        ));
    }
    if !first
        .values()
        .chain(second.values())
        .chain(start.values())
        .all(|&v| finite_f64(v))
    {
        return Err(ScError::ValueError("nonfinite G76 parameter".to_string()));
    }
    let packed_f = first["P"];
    if packed_f != (packed_f as i64) as f64 || !(10000.0..=999999.0).contains(&packed_f) {
        return Err(ScError::ValueError(
            "G76 P must pack mmrraa (mm=01\u{2013}99)".to_string(),
        ));
    }
    let packed = packed_f as i64;
    let mm = packed / 10000;
    let rr = (packed / 100) % 100;
    let aa = packed % 100;
    if !G76_PROFILE_ANGLES.contains(&aa) || second["R"] != 0.0 {
        return Err(ScError::ValueError(
            "G76 supports 60 and 30 degree flank infeed and zero taper only".to_string(),
        ));
    }
    if [first["Q"], second["P"], second["Q"]]
        .iter()
        .any(|&v| v != (v as i64) as f64 || v <= 0.0)
    {
        return Err(ScError::ValueError(
            "G76 P height and Q cuts must be positive integer micrometres".to_string(),
        ));
    }
    let height = second["P"] / 1000.0;
    let q = second["Q"] / 1000.0;
    let minimum = first["Q"] / 1000.0;
    let allowance = first["R"];
    let lead = second["F"];
    if !(0.0 <= allowance && allowance < height) || !(0.0 < minimum && minimum <= q) || lead <= 0.0
    {
        return Err(ScError::ValueError(
            "invalid G76 depth/finish/lead".to_string(),
        ));
    }
    let start_x = start
        .get("X")
        .copied()
        .ok_or_else(|| ScError::KeyError("X".to_string()))?;
    let start_z = start
        .get("Z")
        .copied()
        .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
    if start_x <= 0.0 || second["X"] <= 0.0 || second["Z"] == start_z {
        return Err(ScError::ValueError(
            "G76 requires positive X and Z travel".to_string(),
        ));
    }
    let way = if second["Z"] < start_z { -1.0 } else { 1.0 };
    let external = start_x > second["X"];
    let radial_sign = if external { -1.0 } else { 1.0 };
    let surface_x = second["X"] - radial_sign * 2.0 * height;
    if surface_x <= 0.0 || radial_sign * (surface_x - start_x) <= 0.0 {
        return Err(ScError::ValueError(
            "G76 entry must clear the thread surface".to_string(),
        ));
    }
    let runout = (rr as f64) * lead / 10.0;
    if runout >= (start_z - second["Z"]).abs() {
        return Err(ScError::ValueError(
            "G76 chamfer consumes axial travel".to_string(),
        ));
    }
    let rough_limit = height - allowance;
    let mut depths: Vec<f64> = Vec::new();
    let mut d = 0.0_f64;
    let mut n = 0usize;
    while d < rough_limit - 1e-12 {
        n += 1;
        d = rough_limit.min(d + minimum.max(q * ((n as f64).sqrt() - ((n - 1) as f64).sqrt())));
        depths.push(d);
        if n > 10000 {
            return Err(ScError::ValueError(
                "G76 pass count exceeds offline limit".to_string(),
            ));
        }
    }
    let rough_count = depths.len();
    for j in 1..=mm {
        depths.push(
            (rough_limit * rough_limit
                + (height * height - rough_limit * rough_limit) * (j as f64) / (mm as f64))
                .sqrt(),
        );
    }
    let mut passes: Vec<JsonMap<String, Value>> = Vec::with_capacity(depths.len());
    for (i, depth) in depths.into_iter().enumerate() {
        let shift = (height - depth) * ((aa as f64) / 2.0).to_radians().tan();
        let x = surface_x + radial_sign * 2.0 * depth;
        let exit_x = x - radial_sign * 2.0 * runout;
        if exit_x <= 0.0 {
            return Err(ScError::ValueError(
                "G76 chamfer crosses spindle axis".to_string(),
            ));
        }
        let mut st = JsonMap::new();
        st.insert("X".to_string(), Value::from(x));
        st.insert("Z".to_string(), Value::from(start_z - way * shift));
        let mut ce = JsonMap::new();
        ce.insert("X".to_string(), Value::from(x));
        ce.insert("Z".to_string(), Value::from(second["Z"] - way * runout));
        let mut en = JsonMap::new();
        en.insert("X".to_string(), Value::from(exit_x));
        en.insert("Z".to_string(), Value::from(second["Z"]));

        let mut pass = JsonMap::new();
        pass.insert("pass_index".to_string(), Value::from(i as i64));
        pass.insert("depth_mm".to_string(), Value::from(depth));
        pass.insert("z_offset_mm".to_string(), Value::from(shift));
        pass.insert("start".to_string(), Value::Object(st));
        pass.insert("cut_end".to_string(), Value::Object(ce));
        pass.insert("end".to_string(), Value::Object(en));
        pass.insert(
            "spring".to_string(),
            Value::Bool(i >= rough_count && allowance == 0.0),
        );
        passes.push(pass);
    }
    Ok(passes)
}

// py: lathe_cam/nc_dialects.py::expand_g71 @ 2b7d924ca4d1
pub fn expand_g71(
    profile: &[JsonMap<String, Value>],
    start: (f64, f64),
    stock_radius_mm: f64,
    doc_mm: f64,
    retract_mm: f64,
    u_mm: f64,
    w_mm: f64,
) -> ScResult<Vec<(String, (f64, f64))>> {
    if retract_mm <= 0.0 || start.1 < stock_radius_mm {
        return Err(ScError::ValueError(
            "G71 entry/retract not clear of stock".to_string(),
        ));
    }
    let mut cfg = JsonMap::new();
    cfg.insert("dialect".to_string(), Value::String(DIALECT.to_string()));
    cfg.insert("doc_mm".to_string(), Value::from(doc_mm));
    cfg.insert("u_allow_mm".to_string(), Value::from(u_mm));
    cfg.insert("w_allow_mm".to_string(), Value::from(w_mm));
    cfg.insert(
        "profile".to_string(),
        Value::Array(profile.iter().cloned().map(Value::Object).collect()),
    );
    let passes = g71_passes(&cfg, start, stock_radius_mm)?;
    let clear = stock_radius_mm.max(start.1) + retract_mm;
    let mut events: Vec<(String, (f64, f64))> = Vec::new();
    let mut last_z = start.0;
    for p in &passes {
        let zs = p["z_start_mm"].as_f64().unwrap_or(0.0);
        let ze = p["z_end_mm"].as_f64().unwrap_or(0.0);
        let xs = p["x_mm"].as_f64().unwrap_or(0.0);
        let xe = p["x_end_mm"].as_f64().unwrap_or(0.0);
        events.push(("rapid".to_string(), (last_z, clear)));
        events.push(("rapid".to_string(), (zs, clear)));
        events.push(("linear".to_string(), (zs, xs / 2.0)));
        events.push(("linear".to_string(), (ze, xe / 2.0)));
        last_z = ze;
    }
    if !passes.is_empty() {
        events.push(("rapid".to_string(), (last_z, clear)));
        events.push(("rapid".to_string(), (start.0, clear)));
        events.push(("rapid".to_string(), start));
    }
    Ok(events)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn syntec_22ta_lathe_dialect_includes_op2_peck_tap_and_tailstock_codes() {
        let all = dialects();
        let syntec = all
            .get("syntec_22ta_lathe")
            .expect("syntec_22ta_lathe dialect registered");
        for g in [0, 1, 2, 3, 4, 18, 21, 28, 32, 40, 50, 54, 55, 74, 76, 80, 84, 96, 97, 99] {
            assert!(
                syntec.supported_g.contains(&g),
                "syntec_22ta_lathe missing G{g:02}"
            );
        }
        for m in [0, 3, 4, 5, 8, 9, 21, 22, 30] {
            assert!(
                syntec.supported_m.contains(&m),
                "syntec_22ta_lathe missing M{m:02}"
            );
        }
        // Disallowed teaching/live-tooling codes remain blocked
        assert!(!syntec.supported_g.contains(&71));
        assert!(!syntec.supported_m.contains(&133));
    }
}
