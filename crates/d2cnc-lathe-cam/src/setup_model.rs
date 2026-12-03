//! Unified bar/chuck setup coordinates for lathe CAM (one frame).
//!
//! All Z values share the part spindle frame used by the turning profile.
//! Blank length and UI explanations are derived from these coordinates — never from
//! ad-hoc sums that double-count grip, kerf, or clearance.
//! Ported 1:1 from `lathe_cam/setup_model.py`.

use sc_py::{py_format, py_round, JsonMap, Value};

use crate::bar_stock::{required_bar_diameter, select_bar_diameter, RADIAL_ALLOWANCE_MM};
use crate::models::TurningProfile;

pub const FACE_STOCK_ALLOWANCE_MM: f64 = 1.0;
pub const DEFAULT_PARTOFF_KERF_MM: f64 = 3.0;
pub const DEFAULT_CHUCK_GRIP_MM: f64 = 12.0;
pub const PARTOFF_JAW_CLEARANCE_MM: f64 = 3.0;
// A proposed bar follows the engine rule: finished OD + 2 x radial allowance, then the
// smallest listed bar (lathe_cam.bar_stock). Diameter allowance kept for callers.
pub const STOCK_DIA_ALLOWANCE_MM: f64 = 2.0 * RADIAL_ALLOWANCE_MM;

pub const ORIENTATION_FRONT_Z_MAX: &str = "front_at_profile_z_max";
pub const ORIENTATION_FRONT_Z_MIN: &str = "front_at_profile_z_min";
pub const ORIENTATION_AUTO: &str = "auto";
pub const VALID_ORIENTATIONS: [&str; 3] = [
    ORIENTATION_AUTO,
    ORIENTATION_FRONT_Z_MAX,
    ORIENTATION_FRONT_Z_MIN,
];

fn fmt_f3(v: f64) -> String {
    py_format(".3f", v).unwrap_or_else(|_| format!("{v:.3}"))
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

// py: lathe_cam/setup_model.py::build_setup_model @ a7be5878db6c
#[allow(clippy::too_many_arguments)]
pub fn build_setup_model(
    profile: &TurningProfile,
    assume_bar_work: bool,
    face_allowance_mm: f64,
    kerf_width_mm: f64,
    preferred_grip_mm: f64,
    blade_to_jaw_clearance_mm: f64,
    stock_dia_allowance_mm: f64,
    orientation: &str,
    stock_diameter_mm: Option<f64>,
    stock_length_mm: Option<f64>,
    available_diameters_mm: Option<&[f64]>,
) -> JsonMap<String, Value> {
    let (finished_front, finished_rear, axial_sign) = if orientation == ORIENTATION_FRONT_Z_MIN {
        (profile.z_min_mm, profile.z_max_mm, -1.0_f64)
    } else {
        (profile.z_max_mm, profile.z_min_mm, 1.0_f64)
    };
    let finished_length = profile.overall_length_mm;

    let raw_front = finished_front + axial_sign * face_allowance_mm;
    let parting_free = finished_rear;
    let parting_chuck = finished_rear - axial_sign * kerf_width_mm;

    let (mut jaw_face, engaged_grip, mut raw_rear, mut actual_clearance) = if assume_bar_work {
        let jf = parting_chuck - axial_sign * blade_to_jaw_clearance_mm;
        let eg = preferred_grip_mm;
        let rr = jf - axial_sign * eg;
        let ac = (parting_chuck - jf).abs();
        (jf, eg, rr, ac)
    } else {
        (parting_chuck, 0.0, parting_chuck, 0.0)
    };

    let mut blank_length = (raw_front - raw_rear).abs();
    let mut stickout = (raw_front - jaw_face).abs();

    let required_diameter = required_bar_diameter(profile.max_od_mm, stock_dia_allowance_mm / 2.0);
    let listed_diameter = select_bar_diameter(required_diameter, available_diameters_mm);
    let proposed_diameter = listed_diameter.unwrap_or(required_diameter);
    let (diameter, diameter_source) = match stock_diameter_mm {
        Some(d) => (d, "explicit"),
        None => (proposed_diameter, "proposed"),
    };

    let mut length_source = "proposed";
    if let Some(len) = stock_length_mm {
        blank_length = len;
        length_source = "explicit";
        // Keep front fixed; shift rear to honour explicit blank length.
        raw_rear = raw_front - axial_sign * blank_length;
        if assume_bar_work {
            jaw_face = raw_rear + axial_sign * engaged_grip;
            // Parting edge is fixed by the finished STEP rear face and blade width.
            actual_clearance = axial_sign * (parting_chuck - jaw_face);
            stickout = (raw_front - jaw_face).abs();
        }
    }

    let z_blank_min = raw_front.min(raw_rear);
    let z_blank_max = raw_front.max(raw_rear);

    let grip_ok = !assume_bar_work || (engaged_grip + 1e-9 >= preferred_grip_mm);
    let clearance_ok = !assume_bar_work || (actual_clearance + 1e-9 >= blade_to_jaw_clearance_mm);
    let diameter_ok = diameter + 1e-9 >= profile.max_od_mm;
    let mut length_ok = blank_length + 1e-9
        >= finished_length
            + if face_allowance_mm != 0.0 {
                face_allowance_mm
            } else {
                0.0
            };
    if assume_bar_work {
        length_ok = blank_length + 1e-9
            >= finished_length
                + face_allowance_mm
                + kerf_width_mm
                + blade_to_jaw_clearance_mm
                + preferred_grip_mm;
    }

    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    if diameter_source == "proposed" && listed_diameter.is_none() {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("stock_size_unavailable".to_string()),
        );
        b.insert("severity".to_string(), Value::String("error".to_string()));
        b.insert(
            "message".to_string(),
            Value::String(format!(
                "The part needs a bar of at least {} mm diameter including the radial allowance. No listed bar is large enough.",
                fmt_f3(required_diameter)
            )),
        );
        blockers.push(b);
    }
    if !diameter_ok {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("stock_diameter_undersized".to_string()),
        );
        b.insert("severity".to_string(), Value::String("error".to_string()));
        b.insert(
            "message".to_string(),
            Value::String(format!(
                "Stock diameter {} mm is below finished OD {} mm.",
                fmt_f3(diameter),
                fmt_f3(profile.max_od_mm)
            )),
        );
        blockers.push(b);
    }
    if length_source == "explicit" && !length_ok {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("stock_length_insufficient".to_string()),
        );
        b.insert("severity".to_string(), Value::String("error".to_string()));
        b.insert(
            "message".to_string(),
            Value::String(format!(
                "Stock length {} mm cannot satisfy finished length, face allowance, kerf, clearance, and grip.",
                fmt_f3(blank_length)
            )),
        );
        blockers.push(b);
    }
    if !grip_ok {
        let mut vals = JsonMap::new();
        vals.insert("grip_length_mm".to_string(), Value::from(engaged_grip));
        vals.insert(
            "required_grip_mm".to_string(),
            Value::from(preferred_grip_mm),
        );
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("insufficient_chuck_grip".to_string()),
        );
        b.insert("values".to_string(), Value::Object(vals));
        b.insert("severity".to_string(), Value::String("error".to_string()));
        b.insert(
            "message".to_string(),
            Value::String(format!(
                "Engaged grip {} mm is below required {} mm.",
                fmt_f3(engaged_grip),
                fmt_f3(preferred_grip_mm)
            )),
        );
        blockers.push(b);
    }
    if !clearance_ok {
        let mut vals = JsonMap::new();
        vals.insert(
            "available_clearance_mm".to_string(),
            Value::from(actual_clearance),
        );
        vals.insert(
            "required_clearance_mm".to_string(),
            Value::from(blade_to_jaw_clearance_mm),
        );
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("insufficient_blade_to_jaw_clearance".to_string()),
        );
        b.insert("values".to_string(), Value::Object(vals));
        b.insert("severity".to_string(), Value::String("error".to_string()));
        b.insert(
            "message".to_string(),
            Value::String(format!(
                "Blade-to-jaw clearance {} mm is below required {} mm.",
                fmt_f3(actual_clearance),
                fmt_f3(blade_to_jaw_clearance_mm)
            )),
        );
        blockers.push(b);
    }

    let rejection_reasons = if orientation == ORIENTATION_FRONT_Z_MIN {
        let mut r = JsonMap::new();
        r.insert(
            "code".to_string(),
            Value::String("axis_reversed_setup_unverified".to_string()),
        );
        r.insert(
            "message".to_string(),
            Value::String(
                "front_at_profile_z_min requires a verified axis-reversed toolpath reframe."
                    .to_string(),
            ),
        );
        vec![Value::Object(r)]
    } else {
        Vec::new()
    };

    let explanation = _explain(
        finished_length,
        face_allowance_mm,
        kerf_width_mm,
        if assume_bar_work {
            actual_clearance
        } else {
            0.0
        },
        engaged_grip,
        blank_length,
        assume_bar_work,
    );

    let supported = blockers.is_empty() && orientation != ORIENTATION_FRONT_Z_MIN;
    let out_orientation = if orientation != ORIENTATION_AUTO {
        orientation
    } else {
        ORIENTATION_FRONT_Z_MAX
    };

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("lathe-setup/v1".to_string()),
    );
    out.insert(
        "coordinate_frame".to_string(),
        Value::String("profile_spindle_z".to_string()),
    );
    out.insert("assume_bar_work".to_string(), Value::Bool(assume_bar_work));
    out.insert(
        "orientation".to_string(),
        Value::String(out_orientation.to_string()),
    );
    out.insert(
        "finished_front_z_mm".to_string(),
        Value::from(py_round(finished_front, 4)),
    );
    out.insert(
        "finished_rear_z_mm".to_string(),
        Value::from(py_round(finished_rear, 4)),
    );
    out.insert(
        "finished_length_mm".to_string(),
        Value::from(py_round(finished_length, 4)),
    );
    out.insert(
        "raw_front_z_mm".to_string(),
        Value::from(py_round(raw_front, 4)),
    );
    out.insert("raw_rear_z_mm".to_string(), Value::from(raw_rear));
    out.insert(
        "parting_free_edge_z_mm".to_string(),
        Value::from(parting_free),
    );
    out.insert(
        "parting_chuck_edge_z_mm".to_string(),
        Value::from(parting_chuck),
    );
    out.insert("jaw_face_z_mm".to_string(), Value::from(jaw_face));
    out.insert(
        "engaged_grip_mm".to_string(),
        Value::from(py_round(engaged_grip, 4)),
    );
    out.insert(
        "required_grip_mm".to_string(),
        Value::from(if assume_bar_work {
            py_round(preferred_grip_mm, 4)
        } else {
            0.0
        }),
    );
    out.insert(
        "blade_to_jaw_clearance_mm".to_string(),
        Value::from(py_round(actual_clearance, 4)),
    );
    out.insert(
        "required_blade_to_jaw_clearance_mm".to_string(),
        Value::from(py_round(blade_to_jaw_clearance_mm, 4)),
    );
    out.insert(
        "face_allowance_mm".to_string(),
        Value::from(py_round(face_allowance_mm, 4)),
    );
    out.insert("kerf_width_mm".to_string(), Value::from(kerf_width_mm));
    out.insert("blank_length_mm".to_string(), Value::from(blank_length));
    out.insert(
        "stickout_mm".to_string(),
        Value::from(py_round(stickout, 4)),
    );
    out.insert(
        "stock_diameter_mm".to_string(),
        Value::from(py_round(diameter, 3)),
    );
    out.insert(
        "proposed_stock_diameter_mm".to_string(),
        Value::from(py_round(proposed_diameter, 3)),
    );
    out.insert(
        "required_stock_diameter_mm".to_string(),
        Value::from(py_round(required_diameter, 3)),
    );
    out.insert(
        "stock_dia_allowance_mm".to_string(),
        Value::from(py_round(stock_dia_allowance_mm, 3)),
    );
    out.insert(
        "diameter_source".to_string(),
        Value::String(diameter_source.to_string()),
    );
    out.insert(
        "length_source".to_string(),
        Value::String(length_source.to_string()),
    );
    out.insert("z_blank_min_mm".to_string(), Value::from(z_blank_min));
    out.insert("z_blank_max_mm".to_string(), Value::from(z_blank_max));
    out.insert("grip_requirement_met".to_string(), Value::Bool(grip_ok));
    out.insert(
        "clearance_requirement_met".to_string(),
        Value::Bool(clearance_ok),
    );
    out.insert(
        "diameter_requirement_met".to_string(),
        Value::Bool(diameter_ok),
    );
    out.insert("length_requirement_met".to_string(), Value::Bool(length_ok));
    out.insert(
        "blockers".to_string(),
        Value::Array(blockers.into_iter().map(Value::Object).collect()),
    );
    out.insert("supported".to_string(), Value::Bool(supported));
    out.insert(
        "rejection_reasons".to_string(),
        Value::Array(rejection_reasons),
    );
    out.insert("explanation".to_string(), Value::Object(explanation));
    out
}

// py: lathe_cam/setup_model.py::resolve_setup_inputs @ ed2f2d1e760f
pub fn resolve_setup_inputs(
    profile: &TurningProfile,
    stock_definition: Option<&JsonMap<String, Value>>,
    setup_definition: Option<&JsonMap<String, Value>>,
    preferred_grip_mm: f64,
    kerf_width_mm: f64,
) -> JsonMap<String, Value> {
    let stock_def = stock_definition.cloned().unwrap_or_default();
    let setup_def = setup_definition.cloned().unwrap_or_default();

    let stock_schema = stock_def
        .get("schema_version")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("lathe-stock/v1")
        .to_string();
    let setup_schema = setup_def
        .get("schema_version")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("lathe-setup-input/v1")
        .to_string();
    let mut orientation = setup_def
        .get("orientation")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or(ORIENTATION_AUTO)
        .to_string();
    if !VALID_ORIENTATIONS.contains(&orientation.as_str()) {
        orientation = ORIENTATION_AUTO.to_string();
    }

    let (assume_bar, mut assume_bar_source) = match setup_def.get("assume_bar_work") {
        None | Some(Value::Null) => (true, "assumption".to_string()),
        Some(v) => (value_is_truthy(v), "explicit".to_string()),
    };

    let (face, mut face_source) = match setup_def
        .get("face_allowance_mm")
        .filter(|v| !v.is_null())
        .and_then(Value::as_f64)
    {
        Some(v) => (v, "explicit".to_string()),
        None => (FACE_STOCK_ALLOWANCE_MM, "assumption".to_string()),
    };

    let (grip, mut grip_source) = match setup_def
        .get("minimum_grip_mm")
        .filter(|v| !v.is_null())
        .and_then(Value::as_f64)
    {
        Some(v) => (v, "explicit".to_string()),
        None => (preferred_grip_mm, "assumption".to_string()),
    };

    let (clearance, mut clearance_source) = match setup_def
        .get("blade_to_jaw_clearance_mm")
        .filter(|v| !v.is_null())
        .and_then(Value::as_f64)
    {
        Some(v) => (v, "explicit".to_string()),
        None => (PARTOFF_JAW_CLEARANCE_MM, "assumption".to_string()),
    };

    let empty = JsonMap::new();
    let field_provenance = setup_def
        .get("field_provenance")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    if let Some(s) = field_provenance
        .get("assume_bar_work")
        .and_then(Value::as_str)
    {
        assume_bar_source = s.to_string();
    }
    if let Some(s) = field_provenance
        .get("face_allowance_mm")
        .and_then(Value::as_str)
    {
        face_source = s.to_string();
    }
    if let Some(s) = field_provenance
        .get("minimum_grip_mm")
        .and_then(Value::as_str)
    {
        grip_source = s.to_string();
    }
    if let Some(s) = field_provenance
        .get("blade_to_jaw_clearance_mm")
        .and_then(Value::as_str)
    {
        clearance_source = s.to_string();
    }

    let diameter = stock_def
        .get("diameter_mm")
        .filter(|v| !v.is_null())
        .and_then(Value::as_f64);
    let length = stock_def
        .get("length_mm")
        .filter(|v| !v.is_null())
        .and_then(Value::as_f64);
    let stock_type = stock_def
        .get("type")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("round_bar")
        .to_string();
    let available_diameters: Option<Vec<f64>> = stock_def
        .get("available_diameters_mm")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_f64).collect());

    let orientations: Vec<&str> = if orientation == ORIENTATION_AUTO {
        vec![ORIENTATION_FRONT_Z_MAX, ORIENTATION_FRONT_Z_MIN]
    } else {
        vec![orientation.as_str()]
    };

    let mut candidates: Vec<JsonMap<String, Value>> = Vec::new();
    for orient in orientations {
        let setup = build_setup_model(
            profile,
            assume_bar,
            face,
            kerf_width_mm,
            grip,
            clearance,
            STOCK_DIA_ALLOWANCE_MM,
            orient,
            diameter,
            length,
            available_diameters.as_deref(),
        );
        let mut reasons: Vec<Value> = Vec::new();
        if let Some(arr) = setup.get("blockers").and_then(Value::as_array) {
            reasons.extend(arr.iter().cloned());
        }
        if let Some(arr) = setup.get("rejection_reasons").and_then(Value::as_array) {
            reasons.extend(arr.iter().cloned());
        }
        let supported = setup.get("supported").is_some_and(value_is_truthy) && reasons.is_empty();
        let mut cand = JsonMap::new();
        cand.insert("orientation".to_string(), Value::String(orient.to_string()));
        cand.insert("supported".to_string(), Value::Bool(supported));
        cand.insert("rejection_reasons".to_string(), Value::Array(reasons));
        cand.insert("setup".to_string(), Value::Object(setup));
        candidates.push(cand);
    }

    let selected = candidates
        .iter()
        .find(|c| c.get("supported").and_then(Value::as_bool).unwrap_or(false))
        .or_else(|| {
            let preferred = if orientation != ORIENTATION_AUTO {
                orientation.as_str()
            } else {
                ORIENTATION_FRONT_Z_MAX
            };
            candidates
                .iter()
                .find(|c| c.get("orientation").and_then(Value::as_str) == Some(preferred))
        })
        .unwrap_or(&candidates[0])
        .clone();

    let mut assumptions: Vec<Value> = Vec::new();
    for (field, val, source) in [
        ("face_allowance_mm", Value::from(face), face_source.as_str()),
        ("minimum_grip_mm", Value::from(grip), grip_source.as_str()),
        (
            "blade_to_jaw_clearance_mm",
            Value::from(clearance),
            clearance_source.as_str(),
        ),
    ] {
        if !matches!(source, "explicit" | "operator_confirmed_restriction") {
            let mut a = JsonMap::new();
            a.insert("field".to_string(), Value::String(field.to_string()));
            a.insert("value".to_string(), val);
            a.insert("label".to_string(), Value::String(source.to_string()));
            assumptions.push(Value::Object(a));
        }
    }
    if assume_bar_source == "assumption" {
        let mut a = JsonMap::new();
        a.insert(
            "field".to_string(),
            Value::String("assume_bar_work".to_string()),
        );
        a.insert("value".to_string(), Value::Bool(assume_bar));
        a.insert("label".to_string(), Value::String("assumption".to_string()));
        assumptions.push(Value::Object(a));
    }
    let selected_setup = selected
        .get("setup")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    if diameter.is_none() {
        let mut a = JsonMap::new();
        a.insert(
            "field".to_string(),
            Value::String("stock_diameter_mm".to_string()),
        );
        a.insert(
            "value".to_string(),
            selected_setup
                .get("stock_diameter_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        a.insert("label".to_string(), Value::String("assumption".to_string()));
        assumptions.push(Value::Object(a));
    }
    if length.is_none() {
        let mut a = JsonMap::new();
        a.insert(
            "field".to_string(),
            Value::String("stock_length_mm".to_string()),
        );
        a.insert(
            "value".to_string(),
            selected_setup
                .get("blank_length_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        a.insert("label".to_string(), Value::String("assumption".to_string()));
        assumptions.push(Value::Object(a));
    }

    let mut stock_snap = JsonMap::new();
    stock_snap.insert("schema_version".to_string(), Value::String(stock_schema));
    stock_snap.insert("type".to_string(), Value::String(stock_type));
    stock_snap.insert(
        "diameter_mm".to_string(),
        diameter.map(Value::from).unwrap_or(Value::Null),
    );
    stock_snap.insert(
        "length_mm".to_string(),
        length.map(Value::from).unwrap_or(Value::Null),
    );

    let mut setup_snap = JsonMap::new();
    setup_snap.insert("schema_version".to_string(), Value::String(setup_schema));
    setup_snap.insert(
        "orientation".to_string(),
        Value::String(orientation.clone()),
    );
    setup_snap.insert("assume_bar_work".to_string(), Value::Bool(assume_bar));
    setup_snap.insert("face_allowance_mm".to_string(), Value::from(face));
    setup_snap.insert("minimum_grip_mm".to_string(), Value::from(grip));
    setup_snap.insert(
        "blade_to_jaw_clearance_mm".to_string(),
        Value::from(clearance),
    );

    let mut sources_snap = JsonMap::new();
    sources_snap.insert("face_allowance_mm".to_string(), Value::String(face_source));
    sources_snap.insert("minimum_grip_mm".to_string(), Value::String(grip_source));
    sources_snap.insert(
        "blade_to_jaw_clearance_mm".to_string(),
        Value::String(clearance_source),
    );
    sources_snap.insert(
        "assume_bar_work".to_string(),
        Value::String(assume_bar_source),
    );
    sources_snap.insert(
        "stock_diameter_mm".to_string(),
        Value::String(if diameter.is_some() {
            "explicit".to_string()
        } else {
            "assumption".to_string()
        }),
    );
    sources_snap.insert(
        "stock_length_mm".to_string(),
        Value::String(if length.is_some() {
            "explicit".to_string()
        } else {
            "assumption".to_string()
        }),
    );

    if !field_provenance.is_empty() {
        setup_snap.insert(
            "field_provenance".to_string(),
            Value::Object(field_provenance.clone()),
        );
        let orient_prov = field_provenance
            .get("orientation")
            .cloned()
            .unwrap_or_else(|| Value::String("explicit".to_string()));
        sources_snap.insert("orientation".to_string(), orient_prov);
    }

    let mut input_snapshot = JsonMap::new();
    input_snapshot.insert("stock_definition".to_string(), Value::Object(stock_snap));
    input_snapshot.insert("setup_definition".to_string(), Value::Object(setup_snap));
    input_snapshot.insert("sources".to_string(), Value::Object(sources_snap));
    input_snapshot.insert(
        "labelled_assumptions".to_string(),
        Value::Array(assumptions),
    );

    let mut orient_support = JsonMap::new();
    orient_support.insert("requested".to_string(), Value::String(orientation));
    orient_support.insert(
        "selected".to_string(),
        selected.get("orientation").cloned().unwrap_or(Value::Null),
    );
    orient_support.insert("automatic_search_complete".to_string(), Value::Bool(false));
    orient_support.insert(
        "alternate_axial_reframe".to_string(),
        Value::String("deferred".to_string()),
    );
    orient_support.insert(
        "limitation".to_string(),
        Value::String(
            "Auto evaluates only the profile-Z-max front for executable paths; the alternate axial reframe is deferred."
                .to_string(),
        ),
    );

    let blockers = selected
        .get("rejection_reasons")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();

    let mut out = JsonMap::new();
    out.insert("selected".to_string(), Value::Object(selected));
    out.insert(
        "setup_candidates".to_string(),
        Value::Array(candidates.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "orientation_support".to_string(),
        Value::Object(orient_support),
    );
    out.insert("input_snapshot".to_string(), Value::Object(input_snapshot));
    out.insert("setup".to_string(), Value::Object(selected_setup));
    out.insert("blockers".to_string(), Value::Array(blockers));
    out
}

// py: lathe_cam/setup_model.py::setup_to_stock_dict @ e40f66f5009b
pub fn setup_to_stock_dict(
    setup: &JsonMap<String, Value>,
    auto_derived: bool,
) -> JsonMap<String, Value> {
    let blank_len = setup
        .get("blank_length_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let fin_len = setup
        .get("finished_length_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let raw_rear = setup
        .get("raw_rear_z_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let raw_front = setup
        .get("raw_front_z_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let z_blank_min = setup
        .get("z_blank_min_mm")
        .cloned()
        .unwrap_or_else(|| Value::from(raw_rear.min(raw_front)));
    let z_blank_max = setup
        .get("z_blank_max_mm")
        .cloned()
        .unwrap_or_else(|| Value::from(raw_rear.max(raw_front)));
    let basis = setup
        .get("explanation")
        .and_then(Value::as_object)
        .and_then(|e| e.get("basis"))
        .cloned()
        .unwrap_or(Value::Null);

    let mut provenance = JsonMap::new();
    provenance.insert("auto_derived".to_string(), Value::Bool(auto_derived));
    provenance.insert(
        "source".to_string(),
        Value::String("setup_model_coordinates".to_string()),
    );
    provenance.insert(
        "schema_version".to_string(),
        setup.get("schema_version").cloned().unwrap_or(Value::Null),
    );
    provenance.insert(
        "diameter_source".to_string(),
        setup.get("diameter_source").cloned().unwrap_or(Value::Null),
    );
    provenance.insert(
        "length_source".to_string(),
        setup.get("length_source").cloned().unwrap_or(Value::Null),
    );
    provenance.insert(
        "orientation".to_string(),
        setup.get("orientation").cloned().unwrap_or(Value::Null),
    );

    let mut out = JsonMap::new();
    out.insert(
        "stock_type".to_string(),
        Value::String("round_bar".to_string()),
    );
    out.insert(
        "diameter_mm".to_string(),
        setup
            .get("stock_diameter_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "length_mm".to_string(),
        setup.get("blank_length_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "allowance_od_mm".to_string(),
        setup
            .get("stock_dia_allowance_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "allowance_face_mm".to_string(),
        setup
            .get("face_allowance_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "allowance_partoff_kerf_mm".to_string(),
        setup.get("kerf_width_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "allowance_jaw_clearance_mm".to_string(),
        setup
            .get("blade_to_jaw_clearance_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "allowance_length_mm".to_string(),
        Value::from(py_round(blank_len - fin_len, 3)),
    );
    out.insert(
        "finished_length_mm".to_string(),
        setup
            .get("finished_length_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "chuck_grip_mm".to_string(),
        setup.get("engaged_grip_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "assumed_bar_work".to_string(),
        setup.get("assume_bar_work").cloned().unwrap_or(Value::Null),
    );
    out.insert("z_blank_min_mm".to_string(), z_blank_min);
    out.insert("z_blank_max_mm".to_string(), z_blank_max);
    out.insert("setup".to_string(), Value::Object(setup.clone()));
    out.insert("basis".to_string(), basis);
    out.insert("provenance".to_string(), Value::Object(provenance));
    out
}

// py: lathe_cam/setup_model.py::_explain @ 4818b7beb2f7
pub fn _explain(
    finished_length: f64,
    face: f64,
    kerf: f64,
    clearance: f64,
    grip: f64,
    blank: f64,
    assume_bar_work: bool,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    if !assume_bar_work {
        out.insert(
            "basis".to_string(),
            Value::String("finished L + face + part-off kerf (fixture workholding)".to_string()),
        );
        out.insert(
            "formula".to_string(),
            Value::String(format!(
                "{} + {} + {} = {}",
                fmt_f3(finished_length),
                fmt_f3(face),
                fmt_f3(kerf),
                fmt_f3(blank)
            )),
        );
        out.insert(
            "note".to_string(),
            Value::String("Jaw clearance/grip not applied for non-bar work.".to_string()),
        );
        return out;
    }
    out.insert(
        "basis".to_string(),
        Value::String(
            "setup coordinates: raw_front \u{2212} raw_rear (finished L + face + kerf + blade-to-jaw clearance + engaged grip)"
                .to_string(),
        ),
    );
    out.insert(
        "formula".to_string(),
        Value::String(format!(
            "{} + {} + {} + {} + {} = {}",
            fmt_f3(finished_length),
            fmt_f3(face),
            fmt_f3(kerf),
            fmt_f3(clearance),
            fmt_f3(grip),
            fmt_f3(blank)
        )),
    );
    out.insert(
        "note".to_string(),
        Value::String(
            "Blank length is derived from jaw/parting/grip coordinates \u{2014} not by appending clearance onto an older additive total."
                .to_string(),
        ),
    );
    out
}
