//! Geometry proposals and UI value provenance; never physical confirmation.
//!
//! Saved proposals are source-bound teaching artifacts, separate from operator
//! reviews. Loading one still requires a new native replay before output is enabled.
//! Ported 1:1 from `lathe_cam/teaching_setup.py`.

use std::env;
use std::fs;
use std::path::PathBuf;

use sc_py::{py_floor, py_format, JsonMap, ScError, ScResult, Value};

use crate::preparation::{contract_for, digest, select_tools};

pub const WIDGETS: [(&str, &str); 4] = [
    ("minimum_grip_mm", "grip"),
    ("face_allowance_mm", "face"),
    ("blade_to_jaw_clearance_mm", "clear"),
    ("orientation", "orient"),
];

pub const UNCONFIRMED_DEFAULTS: [&str; 2] = ["builtin_default", "legacy_default_unconfirmed"];

fn defaults_entries() -> [(&'static str, Value); 4] {
    [
        ("minimum_grip_mm", Value::from(22.0)),
        ("face_allowance_mm", Value::from(1.0)),
        ("blade_to_jaw_clearance_mm", Value::from(3.0)),
        ("orientation", Value::from("auto")),
    ]
}

fn widget_key(field: &str) -> &'static str {
    WIDGETS
        .iter()
        .find(|&&(k, _)| k == field)
        .map(|&(_, w)| w)
        .unwrap_or("")
}

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn to_f64(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{s}'"))),
        _ => Err(ScError::TypeError(
            "float() argument must be a string or a real number".to_string(),
        )),
    }
}

fn py_val_eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(na), Value::Number(nb)) => na.as_f64() == nb.as_f64(),
        (Value::Object(ma), Value::Object(mb)) => {
            ma.len() == mb.len()
                && ma
                    .iter()
                    .all(|(k, va)| mb.get(k).is_some_and(|vb| py_val_eq(va, vb)))
        }
        (Value::Array(aa), Value::Array(ab)) => {
            aa.len() == ab.len() && aa.iter().zip(ab.iter()).all(|(x, y)| py_val_eq(x, y))
        }
        _ => a == b,
    }
}

// py: lathe_cam/teaching_setup.py::initialize_fields @ 083db94c4559
pub fn initialize_fields(
    state: &mut JsonMap<String, Value>,
    suffix: &str,
) -> JsonMap<String, Value> {
    let key = format!("lathe_setup_provenance_{suffix}");
    if !state.contains_key(&key) || !state[&key].is_object() {
        state.insert(key.clone(), Value::Object(JsonMap::new()));
    }
    let mut sources = state[&key].as_object().cloned().unwrap_or_default();
    for (field, default) in defaults_entries() {
        let widget = format!("lathe_{}_{suffix}", widget_key(field));
        if !state.contains_key(&widget) {
            state.insert(widget, default);
            sources.insert(field.to_string(), Value::from("builtin_default"));
        } else if !sources.contains_key(field) {
            let label = if py_val_eq(&state[&widget], &default) {
                "legacy_default_unconfirmed"
            } else {
                "user_value_unconfirmed"
            };
            sources.insert(field.to_string(), Value::from(label));
        }
    }
    state.insert(key, Value::Object(sources.clone()));
    sources
}

// py: lathe_cam/teaching_setup.py::restriction @ c55c87b8d6c0
pub fn restriction(setup: &JsonMap<String, Value>) -> ScResult<Option<f64>> {
    let empty = JsonMap::new();
    let confirmed = setup
        .get("confirmed_restrictions")
        .and_then(Value::as_object)
        .and_then(|c| c.get("minimum_grip_mm"))
        .filter(|v| !v.is_null());
    if let Some(v) = confirmed {
        return Ok(Some(to_f64(v)?));
    }
    if setup
        .get("field_provenance")
        .and_then(Value::as_object)
        .and_then(|fp| fp.get("minimum_grip_mm"))
        .and_then(Value::as_str)
        == Some("operator_confirmed_restriction")
    {
        let v = setup
            .get("minimum_grip_mm")
            .ok_or_else(|| ScError::KeyError("minimum_grip_mm".to_string()))?;
        return Ok(Some(to_f64(v)?));
    }
    let contract = setup
        .get("preparation")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    if contract.get("basis").and_then(Value::as_str) == Some("operator")
        && contract
            .get("workholding_confirmed")
            .is_some_and(value_is_truthy)
    {
        let v = contract
            .get("minimum_grip_mm")
            .ok_or_else(|| ScError::KeyError("minimum_grip_mm".to_string()))?;
        return Ok(Some(to_f64(v)?));
    }
    Ok(None)
}

// py: lathe_cam/teaching_setup.py::propose @ 52fb9fe8620b
pub fn propose(
    stage: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    setup_input: &JsonMap<String, Value>,
    material: &str,
) -> ScResult<JsonMap<String, Value>> {
    if stage.get("status").and_then(Value::as_str) != Some("geometry_verified") {
        return Err(ScError::ValueError(
            "Verified intermediate geometry is required".to_string(),
        ));
    }
    let mut setup = setup_input.clone();
    let orientation = setup
        .get("orientation")
        .and_then(Value::as_str)
        .unwrap_or("auto");
    if !matches!(orientation, "auto" | "front_at_profile_z_max") {
        return Err(ScError::ValueError(
            "Preserved orientation requires another first-setup strategy".to_string(),
        ));
    }
    let clear = match setup.get("blade_to_jaw_clearance_mm") {
        Some(v) => to_f64(v)?,
        None => 3.0,
    };
    if !clear.is_finite() || clear <= 0.0 {
        return Err(ScError::ValueError(
            "Positive declared cutter-to-jaw clearance is required".to_string(),
        ));
    }
    let t = stage
        .get("target")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("target".to_string()))?;
    let s = stage
        .get("stock")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("stock".to_string()))?;
    let tools = select_tools(machine, material, t, None)?;
    let t_ext = t
        .get("axial_extent_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?;
    let s_ext = s
        .get("axial_extent_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?;
    let (lo, hi) = (to_f64(&t_ext[0])?, to_f64(&t_ext[1])?);
    let (slo, shi) = (to_f64(&s_ext[0])?, to_f64(&s_ext[1])?);
    let length = hi - lo;
    let span = shi - slo;
    let radius = to_f64(
        t.get("outer_radius_mm")
            .ok_or_else(|| ScError::KeyError("outer_radius_mm".to_string()))?,
    )?;
    let bore_r = to_f64(
        t.get("bore_radius_mm")
            .ok_or_else(|| ScError::KeyError("bore_radius_mm".to_string()))?,
    )?;
    let stock_dia = to_f64(
        s.get("diameter_mm")
            .ok_or_else(|| ScError::KeyError("diameter_mm".to_string()))?,
    )?;
    let face = match setup.get("face_allowance_mm") {
        Some(v) => to_f64(v)?,
        None => 1.0,
    };
    let s_face = match s.get("face_allowance_each_end_mm") {
        Some(v) => to_f64(v)?,
        None => (span - length) / 2.0,
    };
    if (s_face - face).abs() > 1e-6 {
        return Err(ScError::ValueError(
            "Explicit stock length does not provide the requested symmetric face allowances"
                .to_string(),
        ));
    }
    let nose = to_f64(
        tools
            .get("od")
            .and_then(Value::as_object)
            .and_then(|o| o.get("nose_radius_mm"))
            .ok_or_else(|| ScError::KeyError("nose_radius_mm".to_string()))?,
    )?;
    let reserve = clear.max(2.0 * nose);
    let max_grip = length.min((hi - slo - 2.0 * clear - 2.0 * nose - 2e-4) / 2.0);
    let suggested =
        (py_floor(length.min((hi - slo - 2.0 * clear - 2.0 * nose - 2e-4 - reserve) / 2.0) * 10.0)?
            as f64)
            / 10.0;
    let confirmed = restriction(&setup)?;
    let grip = confirmed.unwrap_or(suggested);
    if !grip.is_finite() || grip <= 0.0 || grip >= max_grip {
        let grip_g = py_format("g", grip).unwrap_or_else(|_| format!("{grip}"));
        let max_s = py_format(".3f", max_grip).unwrap_or_else(|_| format!("{max_grip:.3}"));
        return Err(ScError::ValueError(format!(
            "Preserved restriction {grip_g} mm cannot fit this strategy; geometric shared limit is {max_s} mm. Different workholding/strategy is required."
        )));
    }
    if confirmed.is_none() {
        setup.insert("minimum_grip_mm".to_string(), Value::from(grip));
        if !setup.contains_key("field_provenance") || !setup["field_provenance"].is_object() {
            setup.insert(
                "field_provenance".to_string(),
                Value::Object(JsonMap::new()),
            );
        }
        setup["field_provenance"].as_object_mut().unwrap().insert(
            "minimum_grip_mm".to_string(),
            Value::from("geometry_teaching_proposal"),
        );
    }

    // Explicit nominal teaching envelopes. No claim these measure installed tools.
    let shank = machine
        .get("turret")
        .and_then(Value::as_object)
        .and_then(|tr| tr.get("external_shank_mm"))
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("external_shank_mm".to_string()))?
        .iter()
        .map(to_f64)
        .collect::<ScResult<Vec<f64>>>()?
        .into_iter()
        .fold(f64::NEG_INFINITY, f64::max);
    let tip = tools
        .get("drill")
        .and_then(Value::as_object)
        .and_then(|d| d.get("drill_dia_mm"))
        .and_then(Value::as_f64)
        .unwrap_or(0.0)
        * 0.1;
    let reach = span + tip + 2.0 * clear;
    let allowance = to_f64(
        stage
            .get("allowance_mm")
            .ok_or_else(|| ScError::KeyError("allowance_mm".to_string()))?,
    )?;
    let margin = allowance.max(0.1);
    let sockets = machine.get("sockets").and_then(Value::as_object);

    let mut envelopes = JsonMap::new();
    for (role, a_val) in &tools {
        let a = a_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("tool must be object".to_string()))?;
        let aid = a
            .get("assembly_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?;
        let polygons: Value = if role == "drill" {
            let sock_name = a.get("socket").and_then(Value::as_str).unwrap_or("");
            let socket = sockets
                .and_then(|sm| sm.get(sock_name))
                .and_then(Value::as_object);
            let body_dia = socket
                .and_then(|sk| sk.get("bore_mm"))
                .filter(|v| value_is_truthy(v))
                .or_else(|| a.get("actual_shank_mm").filter(|v| value_is_truthy(v)))
                .or_else(|| a.get("drill_dia_mm"))
                .ok_or_else(|| ScError::KeyError("drill_dia_mm".to_string()))?;
            let body_radius = to_f64(body_dia)? / 2.0;
            Value::Array(vec![Value::Array(vec![
                Value::Array(vec![Value::from(reach), Value::from(0.0)]),
                Value::Array(vec![Value::from(reach + shank), Value::from(0.0)]),
                Value::Array(vec![Value::from(reach + shank), Value::from(body_radius)]),
                Value::Array(vec![Value::from(reach), Value::from(body_radius)]),
            ])])
        } else if role == "bore" {
            let n = to_f64(
                a.get("nose_radius_mm")
                    .ok_or_else(|| ScError::KeyError("nose_radius_mm".to_string()))?,
            )?;
            let bar = to_f64(
                a.get("bar_od_mm")
                    .ok_or_else(|| ScError::KeyError("bar_od_mm".to_string()))?,
            )?;
            Value::Array(vec![Value::Array(vec![
                Value::Array(vec![Value::from(n + margin), Value::from(-n - bar)]),
                Value::Array(vec![Value::from(reach), Value::from(-n - bar)]),
                Value::Array(vec![Value::from(reach), Value::from(-n)]),
                Value::Array(vec![Value::from(n + margin), Value::from(-n)]),
            ])])
        } else {
            let n = to_f64(
                a.get("nose_radius_mm")
                    .ok_or_else(|| ScError::KeyError("nose_radius_mm".to_string()))?,
            )?;
            Value::Array(vec![Value::Array(vec![
                Value::Array(vec![Value::from(n + margin), Value::from(n + margin)]),
                Value::Array(vec![Value::from(reach), Value::from(n + margin)]),
                Value::Array(vec![Value::from(reach), Value::from(n + shank)]),
                Value::Array(vec![Value::from(n + margin), Value::from(n + shank)]),
            ])])
        };
        let mut env_item = JsonMap::new();
        env_item.insert("complete_envelope".to_string(), Value::Bool(true));
        env_item.insert("reach_mm".to_string(), Value::from(reach));
        env_item.insert("noncutting_polygons_zr_mm".to_string(), polygons);
        env_item.insert("drill_tip_length_mm".to_string(), Value::from(tip));
        env_item.insert(
            "basis".to_string(),
            Value::from("declared nominal teaching envelope; installed shape/projection unknown"),
        );
        envelopes.insert(aid.to_string(), Value::Object(env_item));
    }

    let pad = reach + shank + 2.0 * clear + 2.0;
    let inner = radius - allowance.min((radius - bore_r) / 4.0);
    let stage_axis = stage
        .get("axis")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
    let mut axis_out = JsonMap::new();
    axis_out.insert(
        "origin".to_string(),
        stage_axis
            .get("origin")
            .cloned()
            .ok_or_else(|| ScError::KeyError("origin".to_string()))?,
    );
    axis_out.insert(
        "direction".to_string(),
        stage_axis
            .get("direction")
            .cloned()
            .ok_or_else(|| ScError::KeyError("direction".to_string()))?,
    );

    let mut input_bindings = JsonMap::new();
    for (field, default) in defaults_entries() {
        let val = setup.get(field).cloned().unwrap_or(default);
        input_bindings.insert(field.to_string(), val);
    }

    let mut grip0 = JsonMap::new();
    grip0.insert(
        "z_mm".to_string(),
        Value::Array(vec![Value::from(slo), Value::from(slo + grip)]),
    );
    grip0.insert("inner_radius_mm".to_string(), Value::from(inner));
    grip0.insert(
        "outer_radius_mm".to_string(),
        Value::from(stock_dia / 2.0 + shank),
    );
    grip0.insert(
        "access_z_mm".to_string(),
        Value::Array(vec![Value::from(slo - pad), Value::from(shi + pad)]),
    );

    let mut grip1 = JsonMap::new();
    grip1.insert(
        "z_mm".to_string(),
        Value::Array(vec![Value::from(hi - grip), Value::from(hi)]),
    );
    grip1.insert("inner_radius_mm".to_string(), Value::from(inner));
    grip1.insert("outer_radius_mm".to_string(), Value::from(radius + shank));
    grip1.insert(
        "access_z_mm".to_string(),
        Value::Array(vec![Value::from(slo - pad), Value::from(shi + pad)]),
    );

    let mut proposal = JsonMap::new();
    proposal.insert("basis".to_string(), Value::from("synthetic"));
    proposal.insert(
        "source_sha256".to_string(),
        stage
            .get("source_sha256")
            .cloned()
            .ok_or_else(|| ScError::KeyError("source_sha256".to_string()))?,
    );
    proposal.insert(
        "target_sha256".to_string(),
        stage
            .get("target_sha256")
            .cloned()
            .ok_or_else(|| ScError::KeyError("target_sha256".to_string()))?,
    );
    proposal.insert(
        "stock_sha256".to_string(),
        Value::from(digest(&Value::Object(s.clone()))),
    );
    proposal.insert(
        "inventory_sha256".to_string(),
        Value::from(digest(&Value::Object(tools.clone()))),
    );
    proposal.insert("axis".to_string(), Value::Object(axis_out));
    proposal.insert("minimum_grip_mm".to_string(), Value::from(grip));
    proposal.insert("clearance_mm".to_string(), Value::from(clear));
    proposal.insert("tool_envelopes".to_string(), Value::Object(envelopes));
    proposal.insert("input_bindings".to_string(), Value::Object(input_bindings));
    proposal.insert(
        "grips".to_string(),
        Value::Array(vec![Value::Object(grip0), Value::Object(grip1)]),
    );
    proposal.insert(
        "proposal_basis".to_string(),
        Value::from(
            "Geometry-derived teaching setup; no verified physical minimum or operator confirmation",
        ),
    );
    proposal.insert(
        "assumptions".to_string(),
        Value::Array(vec![
            Value::from(
                "Pre-cut round blank; manual regrip. Separate bar/partoff settings are retained but not executed.",
            ),
            Value::from(
                "Nominal tool rectangles and a drill tip length of 0.1 diameter are declared teaching assumptions.",
            ),
            Value::from(
                "Open rear/through-spindle access and axisymmetric jaw envelopes are unconfirmed.",
            ),
            Value::from(
                "Grip force, friction, distortion, stiffness, real chuck geometry and tool projection are unknown.",
            ),
        ]),
    );

    let c = contract_for(stage, &proposal, machine, material)?;
    let stop0 = slo + grip + clear + nose + 1e-4;
    let stop1 = hi - grip - clear - nose - 1e-4;

    let mut setup_calc_1 = JsonMap::new();
    setup_calc_1.insert("setup".to_string(), Value::from(1_i64));
    setup_calc_1.insert(
        "grip_z_mm".to_string(),
        Value::Array(vec![Value::from(slo), Value::from(slo + grip)]),
    );
    setup_calc_1.insert("grip_mm".to_string(), Value::from(grip));
    setup_calc_1.insert(
        "raw_stickout_mm".to_string(),
        Value::from(shi - (slo + grip)),
    );
    setup_calc_1.insert(
        "prepared_stickout_mm".to_string(),
        Value::from(hi - (slo + grip)),
    );
    setup_calc_1.insert(
        "full_od_access_z_mm".to_string(),
        Value::Array(vec![Value::from(stop0), Value::from(hi)]),
    );
    setup_calc_1.insert(
        "cutter_to_jaw_clearance_mm".to_string(),
        Value::from(clear + 1e-4),
    );

    let mut setup_calc_2 = JsonMap::new();
    setup_calc_2.insert("setup".to_string(), Value::from(2_i64));
    setup_calc_2.insert(
        "grip_z_mm".to_string(),
        Value::Array(vec![Value::from(hi - grip), Value::from(hi)]),
    );
    setup_calc_2.insert("grip_mm".to_string(), Value::from(grip));
    setup_calc_2.insert("raw_stickout_mm".to_string(), Value::from(hi - grip - slo));
    setup_calc_2.insert(
        "prepared_stickout_mm".to_string(),
        Value::from(hi - grip - lo),
    );
    setup_calc_2.insert(
        "full_od_access_z_mm".to_string(),
        Value::Array(vec![Value::from(lo), Value::from(stop1)]),
    );
    setup_calc_2.insert(
        "cutter_to_jaw_clearance_mm".to_string(),
        Value::from(clear + 1e-4),
    );

    let mut calculation = JsonMap::new();
    calculation.insert(
        "old_grip_mm".to_string(),
        setup_input
            .get("minimum_grip_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    calculation.insert("proposed_grip_mm".to_string(), Value::from(grip));
    calculation.insert(
        "confirmed_restriction_mm".to_string(),
        confirmed.map(Value::from).unwrap_or(Value::Null),
    );
    calculation.insert(
        "shared_geometric_grip_limit_mm".to_string(),
        Value::from(max_grip),
    );
    calculation.insert("reserved_od_overlap_mm".to_string(), Value::from(reserve));
    calculation.insert(
        "actual_od_overlap_mm".to_string(),
        Value::from(stop1 - stop0),
    );
    calculation.insert("stock_diameter_mm".to_string(), Value::from(stock_dia));
    calculation.insert("stock_length_mm".to_string(), Value::from(span));
    calculation.insert("preparation_length_mm".to_string(), Value::from(length));
    calculation.insert(
        "face_allowance_each_end_mm".to_string(),
        Value::from((span - length) / 2.0),
    );
    calculation.insert("clearance_mm".to_string(), Value::from(clear));
    calculation.insert(
        "drill_depth_required_mm".to_string(),
        if tip != 0.0 {
            Value::from(span + tip + clear)
        } else {
            Value::Null
        },
    );
    calculation.insert(
        "drill_inventory_max_depth_mm".to_string(),
        tools
            .get("drill")
            .and_then(Value::as_object)
            .and_then(|d| d.get("max_depth_mm"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    calculation.insert(
        "orientation".to_string(),
        Value::from("High-Z first, then manual regrip with low-Z out; not axis confirmation"),
    );
    calculation.insert(
        "setups".to_string(),
        Value::Array(vec![
            Value::Object(setup_calc_1),
            Value::Object(setup_calc_2),
        ]),
    );

    setup.insert("preparation".to_string(), Value::Object(proposal));

    let mut contract_check = JsonMap::new();
    contract_check.insert("ok".to_string(), Value::Bool(true));
    contract_check.insert(
        "setup_sha256".to_string(),
        c.get("setup_sha256").cloned().unwrap_or(Value::Null),
    );

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::from("teaching-setup-proposal/v1"),
    );
    out.insert(
        "source_sha256".to_string(),
        stage.get("source_sha256").cloned().unwrap_or(Value::Null),
    );
    out.insert("operator_confirmed".to_string(), Value::Bool(false));
    out.insert("setup_input".to_string(), Value::Object(setup));
    out.insert("calculation".to_string(), Value::Object(calculation));
    out.insert("contract_check".to_string(), Value::Object(contract_check));
    Ok(out)
}

// py: lathe_cam/teaching_setup.py::proposal_directory @ 2ff4ae53a785
pub fn proposal_directory() -> PathBuf {
    PathBuf::from(
        env::var("STEP_TEACHING_PROPOSALS_DIR")
            .unwrap_or_else(|_| "data/teaching_setup_proposals".to_string()),
    )
}

// py: lathe_cam/teaching_setup.py::save_verified @ 5aa572b485d6
pub fn save_verified(
    proposal: &JsonMap<String, Value>,
    execution: &JsonMap<String, Value>,
) -> ScResult<PathBuf> {
    let op_conf = proposal
        .get("operator_confirmed")
        .ok_or_else(|| ScError::KeyError("operator_confirmed".to_string()))?;
    let prep = proposal
        .get("setup_input")
        .and_then(Value::as_object)
        .and_then(|s| s.get("preparation"))
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("preparation".to_string()))?;
    let prep_basis = prep.get("basis").and_then(Value::as_str);
    let exec_sha = execution
        .get("contract")
        .and_then(Value::as_object)
        .and_then(|c| c.get("setup_sha256"))
        .and_then(Value::as_str);
    let expected_sha = digest(&Value::Object(prep.clone()));
    if value_is_truthy(op_conf)
        || prep_basis != Some("synthetic")
        || !execution
            .get("simulation_eligible")
            .is_some_and(value_is_truthy)
        || execution
            .get("operator_confirmed")
            .is_some_and(value_is_truthy)
        || exec_sha != Some(expected_sha.as_str())
    {
        return Err(ScError::ValueError(
            "Only replay-verified, explicitly unconfirmed teaching proposals may be saved here"
                .to_string(),
        ));
    }
    let directory = proposal_directory();
    fs::create_dir_all(&directory).map_err(|e| ScError::OsError(e.to_string()))?;
    let src_sha = proposal
        .get("source_sha256")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("source_sha256".to_string()))?;
    let path = directory.join(format!("{src_sha}.json"));
    let text = serde_json::to_string_pretty(&Value::Object(proposal.clone()))?;
    fs::write(&path, text.as_bytes()).map_err(|e| ScError::OsError(e.to_string()))?;
    Ok(path)
}

// py: lathe_cam/teaching_setup.py::populate_saved @ 2dbb641002e9
pub fn populate_saved(state: &mut JsonMap<String, Value>, suffix: &str, sha: &str) -> bool {
    let mut sources = initialize_fields(state, suffix);
    if sha.len() != 64 || sha.chars().any(|c| !matches!(c, '0'..='9' | 'a'..='f')) {
        return false;
    }
    let path = proposal_directory().join(format!("{sha}.json"));
    let loaded_key = format!("lathe_teaching_loaded_{suffix}");
    if !path.exists() || state.get(&loaded_key).is_some_and(value_is_truthy) {
        return false;
    }
    let res: Result<bool, ()> = (|| {
        let raw = fs::read_to_string(&path).map_err(|_| ())?;
        let p_val: Value = serde_json::from_str(&raw).map_err(|_| ())?;
        let p = p_val.as_object().ok_or(())?;
        if p.get("source_sha256").and_then(Value::as_str) != Some(sha)
            || p.get("operator_confirmed") != Some(&Value::Bool(false))
        {
            return Ok(false);
        }
        let setup = p.get("setup_input").and_then(Value::as_object).ok_or(())?;
        let prep = setup
            .get("preparation")
            .and_then(Value::as_object)
            .ok_or(())?;
        if prep.get("basis").and_then(Value::as_str) != Some("synthetic")
            || restriction(setup).map_err(|_| ())?.is_some()
        {
            return Ok(false);
        }
        let conf_rest_key = format!("lathe_confirmed_restrictions_{suffix}");
        let prep_contract_key = format!("lathe_preparation_contract_{suffix}");
        if state.get(&conf_rest_key).is_some_and(value_is_truthy)
            || state
                .get(&prep_contract_key)
                .and_then(Value::as_str)
                .is_some_and(|s| !s.trim().is_empty())
        {
            return Ok(false);
        }
        let use_stock_key = format!("lathe_use_stock_{suffix}");
        if state.get(&use_stock_key).is_some_and(value_is_truthy) {
            return Ok(false); // Preserve an explicit stock choice; it needs its own proposal.
        }
        let grip_key = format!("lathe_grip_{suffix}");
        let min_grip_src = sources
            .get("minimum_grip_mm")
            .and_then(Value::as_str)
            .unwrap_or("");
        let setup_min_grip = setup.get("minimum_grip_mm").ok_or(())?;
        let state_grip = state.get(&grip_key).ok_or(())?;
        if !UNCONFIRMED_DEFAULTS.contains(&min_grip_src)
            && !(min_grip_src == "geometry_teaching_proposal"
                && py_val_eq(state_grip, setup_min_grip))
        {
            return Ok(false);
        }
        for f in [
            "face_allowance_mm",
            "blade_to_jaw_clearance_mm",
            "orientation",
        ] {
            let wkey = format!("lathe_{}_{suffix}", widget_key(f));
            let sv = state.get(&wkey).ok_or(())?;
            let pv = setup.get(f).ok_or(())?;
            if !py_val_eq(sv, pv) {
                return Ok(false); // Preserve other edits; old bindings must not apply.
            }
        }
        state.insert(grip_key, setup_min_grip.clone());
        sources.insert(
            "minimum_grip_mm".to_string(),
            Value::from("geometry_teaching_proposal"),
        );
        state.insert(
            format!("lathe_setup_provenance_{suffix}"),
            Value::Object(sources),
        );
        let pretty = serde_json::to_string_pretty(&Value::Object(prep.clone())).map_err(|_| ())?;
        state.insert(prep_contract_key, Value::from(pretty));
        state.insert(loaded_key, p_val);
        Ok(true)
    })();
    res.unwrap_or(false)
}
