//! Tool families of the market catalogue and their planning parameters
//! (step-classifier#158, d2o#1156). Ported 1:1 from `tool_catalogue/families.py`.

use sc_py::{IndexMap, JsonMap, Value};
use std::sync::OnceLock;

pub const LATHE: &str = "lathe";
pub const VMC: &str = "vmc";

// py: tool_catalogue/families.py::_p @ c7ceb3c48a19
pub fn _p(unit: Option<&str>, iso: Option<&str>, description: &str) -> Value {
    let mut m = JsonMap::new();
    m.insert(
        "unit".to_string(),
        unit.map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    m.insert(
        "iso13399".to_string(),
        iso.map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    m.insert(
        "description".to_string(),
        Value::String(description.to_string()),
    );
    Value::Object(m)
}

fn common_params() -> JsonMap<String, Value> {
    let mut c = JsonMap::new();
    c.insert(
        "insert_seat".to_string(),
        _p(
            None,
            None,
            "Seat code that links an insert row and its holder row, for example CNMG1204",
        ),
    );
    c.insert("hand".to_string(), _p(None, Some("HAND"), "R, L or N"));
    c.insert(
        "coolant_through".to_string(),
        _p(None, None, "True when the tool has a coolant channel"),
    );
    c.insert(
        "shank_diameter_mm".to_string(),
        _p(Some("mm"), Some("DMM"), "Shank diameter"),
    );
    c.insert(
        "shank_height_mm".to_string(),
        _p(Some("mm"), Some("H"), "Shank height"),
    );
    c.insert(
        "shank_width_mm".to_string(),
        _p(Some("mm"), Some("B"), "Shank width"),
    );
    c.insert(
        "overall_length_mm".to_string(),
        _p(Some("mm"), Some("OAL"), "Overall length"),
    );
    c
}

fn family_spec(
    item_kind: &str,
    machines: &[&str],
    standard: Option<&str>,
    specific_params: Vec<(&str, Value)>,
) -> Value {
    let mut params = common_params();
    for (k, v) in specific_params {
        params.insert(k.to_string(), v);
    }
    let mut spec = JsonMap::new();
    spec.insert(
        "item_kind".to_string(),
        Value::String(item_kind.to_string()),
    );
    spec.insert(
        "machines".to_string(),
        Value::Array(
            machines
                .iter()
                .map(|m| Value::String((*m).to_string()))
                .collect(),
        ),
    );
    spec.insert(
        "standard".to_string(),
        standard
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    spec.insert("params".to_string(), Value::Object(params));
    Value::Object(spec)
}

fn build_families() -> IndexMap<String, Value> {
    let mut f: IndexMap<String, Value> = IndexMap::new();

    // ---- Lathe: indexable turning ----
    f.insert(
        "turning_insert".to_string(),
        family_spec(
            "insert",
            &[LATHE],
            Some("ISO 1832"),
            vec![
                ("insert_code", _p(None, None, "ISO 1832 code")),
                ("shape", _p(None, Some("SC"), "C, D, R, S, T, V or W")),
                (
                    "included_angle_deg",
                    _p(Some("deg"), Some("EPSR"), "Corner angle"),
                ),
                (
                    "clearance_deg",
                    _p(Some("deg"), Some("AN"), "Clearance angle"),
                ),
                (
                    "tolerance_class",
                    _p(None, Some("TC"), "ISO 1832 tolerance class"),
                ),
                (
                    "insert_type",
                    _p(None, None, "ISO 1832 type letter (hole and chipbreaker)"),
                ),
                (
                    "inscribed_circle_mm",
                    _p(Some("mm"), Some("IC"), "Inscribed circle"),
                ),
                (
                    "cutting_edge_length_mm",
                    _p(Some("mm"), Some("L"), "Cutting edge length"),
                ),
                ("thickness_mm", _p(Some("mm"), Some("S"), "Thickness")),
                (
                    "corner_radius_mm",
                    _p(Some("mm"), Some("RE"), "Corner (nose) radius"),
                ),
                (
                    "chipbreaker",
                    _p(None, None, "Finishing, medium or roughing"),
                ),
                ("cutting_edges", _p(None, None, "Usable cutting edges")),
            ],
        ),
    );

    f.insert(
        "external_turning_holder".to_string(),
        family_spec(
            "holder",
            &[LATHE],
            Some("ISO 5608"),
            vec![
                ("holder_code", _p(None, None, "ISO 5608 code")),
                ("clamping", _p(None, None, "M, S, P or D")),
                ("style", _p(None, None, "ISO 5608 style letter")),
                (
                    "approach_angle_deg",
                    _p(Some("deg"), Some("KAPR"), "Tool cutting edge angle"),
                ),
                (
                    "max_plunge_angle_deg",
                    _p(Some("deg"), Some("PSIR"), "Largest plunge (ramping) angle"),
                ),
                (
                    "functional_length_mm",
                    _p(Some("mm"), Some("LF"), "Functional length"),
                ),
            ],
        ),
    );

    f.insert(
        "boring_bar".to_string(),
        family_spec(
            "holder",
            &[LATHE],
            Some("ISO 6261"),
            vec![
                ("bar_code", _p(None, None, "ISO 6261 code")),
                (
                    "shank_type",
                    _p(
                        None,
                        None,
                        "S steel, A steel with coolant, E carbide, damped",
                    ),
                ),
                ("min_bore_mm", _p(Some("mm"), Some("DMIN"), "Smallest bore")),
                (
                    "tip_offset_mm",
                    _p(Some("mm"), Some("WF"), "Tip offset f from the bar axis"),
                ),
                (
                    "max_overhang_mm",
                    _p(
                        Some("mm"),
                        Some("OHX"),
                        "Largest overhang (steel 3 D, carbide 5-6 D, damped 10 D)",
                    ),
                ),
                (
                    "approach_angle_deg",
                    _p(Some("deg"), Some("KAPR"), "Tool cutting edge angle"),
                ),
                ("style", _p(None, None, "ISO 6261 style letter")),
            ],
        ),
    );

    f.insert(
        "grooving_insert".to_string(),
        family_spec(
            "insert",
            &[LATHE],
            None,
            vec![
                ("insert_code", _p(None, None, "Maker code")),
                ("width_mm", _p(Some("mm"), Some("CW"), "Cutting width")),
                (
                    "corner_radius_mm",
                    _p(Some("mm"), Some("RE"), "Corner radius"),
                ),
                ("profile", _p(None, None, "square or full_radius")),
                ("cutting_edges", _p(None, None, "Usable cutting edges")),
            ],
        ),
    );

    f.insert(
        "grooving_holder".to_string(),
        family_spec(
            "holder",
            &[LATHE],
            None,
            vec![
                ("holder_code", _p(None, None, "Maker code")),
                (
                    "operation",
                    _p(
                        None,
                        None,
                        "groove_external, groove_internal, groove_face or part_off",
                    ),
                ),
                (
                    "width_min_mm",
                    _p(Some("mm"), Some("CWN"), "Smallest insert width"),
                ),
                (
                    "width_max_mm",
                    _p(Some("mm"), Some("CWX"), "Largest insert width"),
                ),
                (
                    "max_depth_mm",
                    _p(Some("mm"), Some("CDX"), "Largest cutting depth"),
                ),
                (
                    "max_part_off_diameter_mm",
                    _p(Some("mm"), Some("DMAX"), "Largest part-off diameter"),
                ),
                (
                    "blade_thickness_mm",
                    _p(
                        Some("mm"),
                        Some("BW"),
                        "Part-off blade thickness behind the insert",
                    ),
                ),
                (
                    "first_cut_min_mm",
                    _p(
                        Some("mm"),
                        Some("DAXN"),
                        "Face grooving: smallest first-cut diameter",
                    ),
                ),
                (
                    "first_cut_max_mm",
                    _p(
                        Some("mm"),
                        Some("DAXX"),
                        "Face grooving: largest first-cut diameter",
                    ),
                ),
                ("curve_hand", _p(None, None, "Face grooving curve: A or B")),
                (
                    "f1_mm",
                    _p(
                        Some("mm"),
                        Some("WF"),
                        "Face grooving, 90 degree shank: shank back face to the blade tip, along Z",
                    ),
                ),
                (
                    "tip_to_shank_mm",
                    _p(
                        Some("mm"),
                        None,
                        "Face grooving, 90 degree shank: blade tip to the shank front face, along Z",
                    ),
                ),
                (
                    "min_bore_mm",
                    _p(Some("mm"), Some("DMIN"), "Internal: smallest bore"),
                ),
                (
                    "max_overhang_mm",
                    _p(Some("mm"), Some("OHX"), "Internal: largest overhang"),
                ),
            ],
        ),
    );

    f.insert(
        "threading_insert".to_string(),
        family_spec(
            "insert",
            &[LATHE],
            Some("ISO 6987 / DIN 103"),
            vec![
                (
                    "insert_code",
                    _p(
                        None,
                        None,
                        "Maker code, for example 16ER AG60 or 16ER 4.0 TR",
                    ),
                ),
                (
                    "profile",
                    _p(None, None, "metric60, un60, bsp55, npt60, tr30 or acme29"),
                ),
                (
                    "profile_angle_deg",
                    _p(Some("deg"), Some("PNA"), "Profile angle"),
                ),
                (
                    "full_profile",
                    _p(
                        None,
                        None,
                        "True: one pitch with the crest; false: partial profile, a pitch range",
                    ),
                ),
                (
                    "pitch_mm",
                    _p(Some("mm"), Some("TP"), "Pitch of a full-profile insert"),
                ),
                (
                    "pitch_min_mm",
                    _p(Some("mm"), Some("TPN"), "Partial profile: smallest pitch"),
                ),
                (
                    "pitch_max_mm",
                    _p(Some("mm"), Some("TPX"), "Partial profile: largest pitch"),
                ),
                ("side", _p(None, None, "external or internal")),
                (
                    "insert_size",
                    _p(None, Some("IC"), "11, 16, 22 or 27 (edge length code)"),
                ),
                (
                    "tip_width_mm",
                    _p(Some("mm"), None, "Tr and ACME: flat tip width"),
                ),
            ],
        ),
    );

    f.insert(
        "form_tool".to_string(),
        family_spec(
            "tool",
            &[LATHE],
            Some("ISO 5421 blank, DIN 3975 ZA profile"),
            vec![
                (
                    "tool_code",
                    _p(
                        None,
                        None,
                        "Engine code, for example 25ER M2.0 ZA (shank, side, hand, module, form)",
                    ),
                ),
                (
                    "profile",
                    _p(None, None, "za40 (ZA worm, 40 degrees included)"),
                ),
                (
                    "profile_angle_deg",
                    _p(Some("deg"), Some("PNA"), "Included profile angle"),
                ),
                ("module_mm", _p(Some("mm"), None, "Worm module")),
                (
                    "pitch_mm",
                    _p(Some("mm"), Some("TP"), "Axial pitch (pi x module)"),
                ),
                (
                    "tip_width_mm",
                    _p(Some("mm"), None, "Flat tip width: the worm root width"),
                ),
                (
                    "depth_mm",
                    _p(Some("mm"), None, "Profile depth (2.2 x module)"),
                ),
                ("side", _p(None, None, "external")),
                ("hand", _p(None, Some("HAND"), "R or L")),
                ("shank_height_mm", _p(Some("mm"), Some("H"), "Shank height")),
                ("shank_width_mm", _p(Some("mm"), Some("B"), "Shank width")),
                (
                    "overall_length_mm",
                    _p(Some("mm"), Some("OAL"), "Overall length"),
                ),
                ("blank_standard", _p(None, None, "The tool bit blank")),
            ],
        ),
    );

    f.insert(
        "threading_holder".to_string(),
        family_spec(
            "holder",
            &[LATHE],
            None,
            vec![
                (
                    "holder_code",
                    _p(None, None, "Maker code, for example SER 2525 M16"),
                ),
                ("side", _p(None, None, "external or internal")),
                (
                    "insert_size",
                    _p(None, None, "Insert size code that the seat takes"),
                ),
                (
                    "min_bore_mm",
                    _p(Some("mm"), Some("DMIN"), "Internal: smallest bore"),
                ),
                (
                    "max_overhang_mm",
                    _p(Some("mm"), Some("OHX"), "Internal: largest overhang"),
                ),
            ],
        ),
    );

    f.insert(
        "knurling_tool".to_string(),
        family_spec(
            "holder",
            &[LATHE],
            Some("DIN 82 / DIN 403"),
            vec![
                (
                    "pattern",
                    _p(None, None, "RAA straight, RBL/RBR diagonal, RGE/RGV cross"),
                ),
                ("pitch_mm", _p(Some("mm"), None, "Knurl pitch")),
                ("method", _p(None, None, "form or cut")),
                ("wheel_diameter_mm", _p(Some("mm"), None, "Wheel diameter")),
                ("wheel_width_mm", _p(Some("mm"), None, "Wheel width")),
            ],
        ),
    );

    f.insert(
        "u_drill".to_string(),
        family_spec(
            "holder",
            &[LATHE, VMC],
            None,
            vec![
                ("diameter_mm", _p(Some("mm"), Some("DC"), "Drill diameter")),
                ("depth_ratio", _p(None, None, "2, 3, 4 or 5 (x D)")),
                ("max_depth_mm", _p(Some("mm"), Some("LU"), "Usable length")),
            ],
        ),
    );

    f.insert(
        "u_drill_insert".to_string(),
        family_spec(
            "insert",
            &[LATHE, VMC],
            None,
            vec![
                (
                    "insert_code",
                    _p(None, None, "Maker code, for example WCMX040208"),
                ),
                (
                    "corner_radius_mm",
                    _p(Some("mm"), Some("RE"), "Corner radius"),
                ),
            ],
        ),
    );

    // ---- Holemaking (lathe on the axis, and VMC) ----
    f.insert(
        "centre_drill".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            Some("DIN 333"),
            vec![
                ("form", _p(None, None, "A, B or R")),
                (
                    "pilot_diameter_mm",
                    _p(Some("mm"), Some("DC"), "Pilot diameter"),
                ),
                (
                    "body_diameter_mm",
                    _p(Some("mm"), Some("DMM"), "Body diameter"),
                ),
                (
                    "countersink_angle_deg",
                    _p(Some("deg"), Some("SIG"), "Countersink angle"),
                ),
                (
                    "countersink_diameter_mm",
                    _p(
                        Some("mm"),
                        None,
                        "Form B: diameter where the 60 degree seat meets the 120 degree protecting chamfer (DIN 332-1 d2 = 2.12 x d1)",
                    ),
                ),
                (
                    "chamfer_angle_deg",
                    _p(Some("deg"), None, "Form B: protecting chamfer angle (120)"),
                ),
            ],
        ),
    );

    f.insert(
        "twist_drill".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            None,
            vec![
                ("diameter_mm", _p(Some("mm"), Some("DC"), "Drill diameter")),
                (
                    "length_class",
                    _p(None, None, "stub, jobber, long, extra_long, 3xD, 5xD"),
                ),
                (
                    "flute_length_mm",
                    _p(Some("mm"), Some("LU"), "Flute length"),
                ),
                (
                    "point_angle_deg",
                    _p(Some("deg"), Some("SIG"), "Point angle"),
                ),
                ("shank", _p(None, None, "straight or MT1-MT4")),
                (
                    "max_depth_mm",
                    _p(Some("mm"), Some("LU"), "Usable drilling depth"),
                ),
            ],
        ),
    );

    f.insert(
        "spot_drill".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            None,
            vec![
                ("diameter_mm", _p(Some("mm"), Some("DC"), "Diameter")),
                (
                    "point_angle_deg",
                    _p(Some("deg"), Some("SIG"), "90, 120 or 142"),
                ),
                (
                    "length_of_cut_mm",
                    _p(Some("mm"), Some("APMX"), "Length of cut"),
                ),
            ],
        ),
    );

    f.insert(
        "flat_bottom_drill".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            None,
            vec![
                ("diameter_mm", _p(Some("mm"), Some("DC"), "Drill diameter")),
                (
                    "length_of_cut_mm",
                    _p(
                        Some("mm"),
                        Some("LCF"),
                        "Flute length (the reach of a finishing pass in a pre-drilled hole)",
                    ),
                ),
                (
                    "point_angle_deg",
                    _p(Some("deg"), Some("SIG"), "180: a flat point"),
                ),
                (
                    "max_depth_mm",
                    _p(Some("mm"), Some("LU"), "Rated drilling depth from solid"),
                ),
            ],
        ),
    );

    f.insert(
        "morse_taper_reamer".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            Some("DIN 1895"),
            vec![
                (
                    "morse_taper",
                    _p(None, None, "The Morse taper that it reams: MT1 to MT6"),
                ),
                (
                    "small_diameter_mm",
                    _p(Some("mm"), Some("DC"), "Diameter at the tip (d1)"),
                ),
                (
                    "large_diameter_mm",
                    _p(
                        Some("mm"),
                        Some("DCX"),
                        "Diameter at the shank end of the flutes (d3)",
                    ),
                ),
                (
                    "length_of_cut_mm",
                    _p(Some("mm"), Some("LCF"), "Cutting length (l2)"),
                ),
                ("shank", _p(None, None, "Morse taper shank")),
            ],
        ),
    );

    f.insert(
        "step_drill".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            None,
            vec![
                (
                    "d1_mm",
                    _p(Some("mm"), Some("DC"), "Pilot (tap drill) diameter"),
                ),
                ("d2_mm", _p(Some("mm"), Some("DC2"), "Step diameter")),
                ("step_length_mm", _p(Some("mm"), Some("LS"), "Step length")),
                ("step_angle_deg", _p(Some("deg"), None, "Step angle")),
                (
                    "flute_length_mm",
                    _p(Some("mm"), Some("LU"), "Flute length"),
                ),
            ],
        ),
    );

    f.insert(
        "reamer".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            Some("DIN 212 / DIN 208"),
            vec![
                ("diameter_mm", _p(Some("mm"), Some("DC"), "Reamer diameter")),
                (
                    "tolerance",
                    _p(None, None, "Hole tolerance, for example H7"),
                ),
                (
                    "flute_length_mm",
                    _p(Some("mm"), Some("LU"), "Flute length"),
                ),
                (
                    "lead_angle_deg",
                    _p(Some("deg"), None, "Lead included angle"),
                ),
                ("shank", _p(None, None, "straight or MT1-MT4")),
            ],
        ),
    );

    f.insert(
        "tap".to_string(),
        family_spec(
            "solid",
            &[LATHE, VMC],
            Some("DIN 371 / DIN 376 / DIN 374 / ISO 228"),
            vec![
                ("thread", _p(None, None, "M8, M10x1.25, G1/4")),
                (
                    "thread_diameter_mm",
                    _p(Some("mm"), Some("TD"), "Nominal thread diameter"),
                ),
                ("pitch_mm", _p(Some("mm"), Some("TP"), "Pitch")),
                ("tolerance", _p(None, None, "6H, ISO2")),
                (
                    "tap_type",
                    _p(None, None, "spiral_point, spiral_flute or forming"),
                ),
                ("hole_type", _p(None, None, "through or blind")),
                ("tap_drill_mm", _p(Some("mm"), None, "Tap drill diameter")),
                ("square_mm", _p(Some("mm"), None, "Shank square")),
                (
                    "thread_length_mm",
                    _p(Some("mm"), Some("LU"), "Thread length"),
                ),
            ],
        ),
    );

    // ---- Lathe tool holding ----
    f.insert(
        "boring_bar_sleeve".to_string(),
        family_spec(
            "holding",
            &[LATHE],
            None,
            vec![
                (
                    "outer_diameter_mm",
                    _p(Some("mm"), None, "Turret bore diameter"),
                ),
                (
                    "bore_mm",
                    _p(Some("mm"), None, "Bar diameter that it holds"),
                ),
                ("length_mm", _p(Some("mm"), None, "Sleeve length")),
            ],
        ),
    );

    f.insert(
        "morse_sleeve".to_string(),
        family_spec(
            "holding",
            &[LATHE],
            Some("DIN 2185"),
            vec![
                ("outer", _p(None, None, "Outer fit: OD40, MT4, ...")),
                ("inner", _p(None, None, "Inner Morse taper")),
            ],
        ),
    );

    f.insert(
        "drill_chuck".to_string(),
        family_spec(
            "holding",
            &[LATHE, VMC],
            Some("DIN 6349"),
            vec![
                ("range_min_mm", _p(Some("mm"), None, "Smallest shank")),
                ("range_max_mm", _p(Some("mm"), None, "Largest shank")),
                ("taper", _p(None, None, "JT6, B16, ...")),
                ("keyless", _p(None, None, "True for a keyless chuck")),
                (
                    "body_diameter_mm",
                    _p(
                        Some("mm"),
                        Some("BD"),
                        "Largest body diameter (typical; confirm with the maker)",
                    ),
                ),
                (
                    "body_length_mm",
                    _p(
                        Some("mm"),
                        Some("LB"),
                        "Body length from the taper seat to the jaw face (typical; confirm)",
                    ),
                ),
            ],
        ),
    );

    f.insert(
        "drill_arbor".to_string(),
        family_spec(
            "holding",
            &[LATHE],
            Some("DIN 238"),
            vec![
                ("taper_from", _p(None, None, "Morse taper")),
                ("taper_to", _p(None, None, "Chuck taper")),
            ],
        ),
    );

    f.insert(
        "er_collet_chuck".to_string(),
        family_spec(
            "holding",
            &[LATHE],
            Some("DIN 6499"),
            vec![
                ("er_size", _p(None, None, "ER16, ER25, ER32, ER40")),
                ("fit", _p(None, None, "Turret fit, for example OD40 or MT4")),
            ],
        ),
    );

    f.insert(
        "er_collet".to_string(),
        family_spec(
            "holding",
            &[LATHE, VMC],
            Some("DIN 6499"),
            vec![
                ("er_size", _p(None, None, "ER16, ER25, ER32, ER40")),
                ("nominal_mm", _p(Some("mm"), None, "Nominal bore")),
                ("range_min_mm", _p(Some("mm"), None, "Smallest shank")),
                ("range_max_mm", _p(Some("mm"), None, "Largest shank")),
                ("runout_mm", _p(Some("mm"), None, "Runout class")),
            ],
        ),
    );

    f.insert(
        "live_centre".to_string(),
        family_spec(
            "holding",
            &[LATHE],
            Some("DIN 806"),
            vec![
                ("taper", _p(None, None, "MT3, MT4, MT5")),
                ("point_angle_deg", _p(Some("deg"), None, "Point angle")),
            ],
        ),
    );

    // ---- VMC milling ----
    for (name, standard) in [
        ("end_mill", "DIN 6527"),
        ("ball_end_mill", "DIN 6527"),
        ("corner_radius_end_mill", "DIN 6527"),
        ("roughing_end_mill", "DIN 844"),
    ] {
        f.insert(
            name.to_string(),
            family_spec(
                "solid",
                &[VMC],
                Some(standard),
                vec![
                    (
                        "diameter_mm",
                        _p(Some("mm"), Some("DC"), "Cutting diameter"),
                    ),
                    ("flutes", _p(None, Some("ZEFP"), "Flutes")),
                    (
                        "length_of_cut_mm",
                        _p(Some("mm"), Some("APMX"), "Length of cut"),
                    ),
                    (
                        "reach_mm",
                        _p(Some("mm"), Some("LU"), "Usable length (reach)"),
                    ),
                    (
                        "neck_diameter_mm",
                        _p(Some("mm"), Some("DN"), "Neck diameter"),
                    ),
                    (
                        "corner_radius_mm",
                        _p(Some("mm"), Some("RE"), "Corner radius"),
                    ),
                    (
                        "helix_angle_deg",
                        _p(Some("deg"), Some("FHA"), "Helix angle"),
                    ),
                    (
                        "centre_cutting",
                        _p(
                            None,
                            None,
                            "True when the end cuts at the centre (ramp, plunge)",
                        ),
                    ),
                    ("max_hardness_hrc", _p(None, None, "Hardest material (HRC)")),
                    (
                        "ramp_angle_deg",
                        _p(Some("deg"), Some("RMPX"), "Largest ramp angle"),
                    ),
                ],
            ),
        );
    }

    f.insert(
        "chamfer_mill".to_string(),
        family_spec(
            "solid",
            &[VMC],
            None,
            vec![
                (
                    "diameter_mm",
                    _p(Some("mm"), Some("DC"), "Largest diameter"),
                ),
                (
                    "angle_deg",
                    _p(Some("deg"), Some("KAPR"), "Chamfer angle (included)"),
                ),
                (
                    "tip_diameter_mm",
                    _p(Some("mm"), Some("DN"), "Tip diameter"),
                ),
                (
                    "max_chamfer_mm",
                    _p(Some("mm"), Some("APMX"), "Largest chamfer leg"),
                ),
            ],
        ),
    );

    f.insert(
        "t_slot_cutter".to_string(),
        family_spec(
            "solid",
            &[VMC],
            Some("DIN 851"),
            vec![
                (
                    "diameter_mm",
                    _p(Some("mm"), Some("DC"), "Cutting diameter"),
                ),
                ("width_mm", _p(Some("mm"), Some("APMX"), "Cutting width")),
                (
                    "neck_diameter_mm",
                    _p(Some("mm"), Some("DN"), "Neck diameter"),
                ),
                ("reach_mm", _p(Some("mm"), Some("LU"), "Reach")),
                (
                    "slot_width_mm",
                    _p(
                        Some("mm"),
                        None,
                        "T-slot (DIN 650) neck width that it serves",
                    ),
                ),
            ],
        ),
    );

    f.insert(
        "dovetail_cutter".to_string(),
        family_spec(
            "solid",
            &[VMC],
            Some("DIN 1833"),
            vec![
                (
                    "diameter_mm",
                    _p(Some("mm"), Some("DC"), "Largest diameter"),
                ),
                ("angle_deg", _p(Some("deg"), Some("KAPR"), "Dovetail angle")),
                ("height_mm", _p(Some("mm"), Some("APMX"), "Cutting height")),
            ],
        ),
    );

    f.insert(
        "thread_mill".to_string(),
        family_spec(
            "solid",
            &[VMC],
            None,
            vec![
                ("profile", _p(None, None, "metric60, un60, bsp55")),
                (
                    "pitch_mm",
                    _p(Some("mm"), Some("TP"), "Pitch (full profile)"),
                ),
                (
                    "pitch_min_mm",
                    _p(Some("mm"), Some("TPN"), "Single tooth: smallest pitch"),
                ),
                (
                    "pitch_max_mm",
                    _p(Some("mm"), Some("TPX"), "Single tooth: largest pitch"),
                ),
                (
                    "single_tooth",
                    _p(None, None, "True: one tooth, any pitch in its range"),
                ),
                (
                    "diameter_mm",
                    _p(Some("mm"), Some("DC"), "Cutting diameter"),
                ),
                (
                    "cutting_length_mm",
                    _p(Some("mm"), Some("APMX"), "Thread length per pass"),
                ),
                ("min_hole_mm", _p(Some("mm"), Some("DMIN"), "Smallest hole")),
            ],
        ),
    );

    for name in ["shoulder_mill", "face_mill", "high_feed_mill"] {
        f.insert(
            name.to_string(),
            family_spec(
                "holder",
                &[VMC],
                None,
                vec![
                    (
                        "diameter_mm",
                        _p(Some("mm"), Some("DC"), "Cutting diameter"),
                    ),
                    ("pockets", _p(None, Some("ZEFP"), "Insert pockets")),
                    (
                        "approach_angle_deg",
                        _p(Some("deg"), Some("KAPR"), "Tool cutting edge angle"),
                    ),
                    (
                        "max_depth_mm",
                        _p(Some("mm"), Some("APMX"), "Largest depth of cut"),
                    ),
                    (
                        "arbor_bore_mm",
                        _p(Some("mm"), Some("DCB"), "Arbor bore (shell type)"),
                    ),
                ],
            ),
        );
    }

    f.insert(
        "milling_insert".to_string(),
        family_spec(
            "insert",
            &[VMC],
            Some("ISO 1832"),
            vec![
                ("insert_code", _p(None, None, "ISO code")),
                (
                    "corner_radius_mm",
                    _p(Some("mm"), Some("RE"), "Corner radius"),
                ),
                ("cutting_edges", _p(None, None, "Usable cutting edges")),
            ],
        ),
    );

    f.insert(
        "boring_head".to_string(),
        family_spec(
            "holder",
            &[VMC],
            None,
            vec![
                (
                    "range_min_mm",
                    _p(Some("mm"), Some("DMIN"), "Smallest bore"),
                ),
                ("range_max_mm", _p(Some("mm"), Some("DMAX"), "Largest bore")),
                ("step_mm", _p(Some("mm"), None, "Adjustment step")),
            ],
        ),
    );

    f.insert(
        "bt40_holder".to_string(),
        family_spec(
            "holding",
            &[VMC],
            Some("MAS 403 BT40 / DIN 69871"),
            vec![
                (
                    "type",
                    _p(
                        None,
                        None,
                        "er_chuck, side_lock, shell_mill_arbor, morse, drill_chuck, tapping, boring_head",
                    ),
                ),
                (
                    "size",
                    _p(None, None, "ER32, 16 (side lock), 27 (arbor), MT2, ..."),
                ),
                (
                    "gauge_length_mm",
                    _p(Some("mm"), Some("LF"), "Gauge length"),
                ),
                ("max_rpm", _p(None, None, "Largest spindle speed")),
                (
                    "balance",
                    _p(None, None, "Balance grade, for example G2.5 at 25000 rpm"),
                ),
                (
                    "pull_stud_angle_deg",
                    _p(Some("deg"), None, "Pull stud angle"),
                ),
                (
                    "range_min_mm",
                    _p(Some("mm"), None, "Smallest shank or tap"),
                ),
                (
                    "range_max_mm",
                    _p(Some("mm"), None, "Largest shank or tap"),
                ),
            ],
        ),
    );

    f
}

pub fn families() -> &'static IndexMap<String, Value> {
    static FAMILIES: OnceLock<IndexMap<String, Value>> = OnceLock::new();
    FAMILIES.get_or_init(build_families)
}
