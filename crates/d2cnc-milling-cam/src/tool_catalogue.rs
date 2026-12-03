//! 1:1 Rust port of `backend/app/services/tool_catalogue.py` (737 lines, 3 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! A catalogue row (`ToolCatalogueItem`) is a dict of its columns: id, family, category_key, params, specs,
//! order_code, tool_material, coating.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::sync::OnceLock;

/// CATEGORY_BY_KEY, PARAM_ALIASES, FAMILY_CATEGORIES, KNURL_PATTERNS and MARKS_KEY of the Python module
/// (`tool_catalog.CATEGORY_BY_KEY` and the module tables), as JSON.
const TABLES_JSON: &str = r##"{"CATEGORY_BY_KEY":{"laser_lens":{"label":"Laser lens","specs":[{"key":"lens_type","type":"select","options":["Focusing","Collimating"]},{"key":"focal_length_mm","type":"number"},{"key":"diameter_mm","type":"number"},{"key":"machine_model","type":"text"}]},"laser_ceramic_ring":{"label":"Ceramic ring (nozzle holder)","specs":[{"key":"machine_model","type":"text"},{"key":"diameter_mm","type":"number"}]},"press_brake_punch":{"label":"Press-brake punch","specs":[{"key":"angle_deg","type":"number"},{"key":"height_mm","type":"number"},{"key":"length_mm","type":"number"},{"key":"tip_radius_mm","type":"number"},{"key":"style","type":"select","options":["Straight","Gooseneck","Acute","Sash","Other"]},{"key":"clamping","type":"select","options":["European (Promecam)","American","Wila / Trumpf","Other"]}]},"press_brake_die":{"label":"Press-brake die","specs":[{"key":"v_opening_mm","type":"number"},{"key":"angle_deg","type":"number"},{"key":"length_mm","type":"number"},{"key":"die_type","type":"select","options":["Single V","Multi V","Hemming","Other"]},{"key":"clamping","type":"select","options":["European (Promecam)","American","Wila / Trumpf","Other"]}]},"drill_bit":{"label":"Drill bit","specs":[{"key":"diameter_mm","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]},{"key":"length_class","type":"select","options":["Stub","Jobber","Long series","Extra long"]},{"key":"max_depth_mm","type":"number"},{"key":"point_angle_deg","type":"number"},{"key":"coating","type":"select","options":["Uncoated","TiN","TiCN","TiAlN","AlTiN","DLC"]},{"key":"shank","type":"select","options":["Straight","Taper (MT)","Reduced"]},{"key":"length_of_cut_mm","type":"number"},{"key":"overall_length_mm","type":"number"},{"key":"shank_diameter_mm","type":"number"}]},"end_mill":{"label":"End mill","specs":[{"key":"diameter_mm","type":"number"},{"key":"flutes","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]},{"key":"end_type","type":"select","options":["Flat","Ball","Corner radius","Chamfer","Roughing"]},{"key":"corner_radius_mm","type":"number"},{"key":"length_of_cut_mm","type":"number"},{"key":"shank_diameter_mm","type":"number"},{"key":"overall_length_mm","type":"number"},{"key":"coating","type":"select","options":["Uncoated","TiN","TiCN","TiAlN","AlTiN","DLC"]}]},"face_mill":{"label":"Face mill / shell mill","specs":[{"key":"diameter_mm","type":"number"},{"key":"insert_pockets","type":"number"},{"key":"insert_iso_code","type":"text"},{"key":"max_depth_mm","type":"number"}]},"milling_insert":{"label":"Milling insert","specs":[{"key":"iso_code","type":"text"},{"key":"grade","type":"text"},{"key":"application","type":"select","options":["P (steel)","M (stainless)","K (cast iron)","N (non-ferrous)","S (superalloys)","H (hardened)"]},{"key":"cutting_edges","type":"number"}]},"turning_insert":{"label":"Turning insert","specs":[{"key":"iso_code","type":"text"},{"key":"grade","type":"text"},{"key":"chipbreaker","type":"text"},{"key":"nose_radius_mm","type":"number"},{"key":"hand","type":"select","options":["R","L","N","Right","Left","Neutral"]},{"key":"tip_direction","type":"number"},{"key":"width_mm","type":"number"},{"key":"max_depth_mm","type":"number"},{"key":"pitch_range","type":"text"},{"key":"profile_angle","type":"number"},{"key":"application","type":"select","options":["P (steel)","M (stainless)","K (cast iron)","N (non-ferrous)","S (superalloys)","H (hardened)"]},{"key":"cutting_edges","type":"number"}]},"tap":{"label":"Tap","specs":[{"key":"thread","type":"text"},{"key":"pitch_mm","type":"number"},{"key":"lead_length_mm","type":"number"},{"key":"max_rpm","type":"number"},{"key":"tap_drill_mm","type":"number"},{"key":"hand","type":"select","options":["R","L"]},{"key":"tolerance","type":"text"},{"key":"tap_type","type":"select","options":["Hand","Spiral point","Spiral flute","Forming","Machine"]},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"reamer":{"label":"Reamer","specs":[{"key":"diameter_mm","type":"number"},{"key":"length_of_cut_mm","type":"number"},{"key":"point_angle_deg","type":"number"},{"key":"tip_diameter_mm","type":"number"},{"key":"flutes","type":"number"},{"key":"shank_diameter_mm","type":"number"},{"key":"overall_length_mm","type":"number"},{"key":"tolerance","type":"text"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"countersink":{"label":"Countersink / chamfer tool","specs":[{"key":"diameter_mm","type":"number"},{"key":"angle_deg","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"centre_drill":{"label":"Centre drill (DIN 333)","specs":[{"key":"pilot_diameter_mm","type":"number"},{"key":"body_diameter_mm","type":"number"},{"key":"form","type":"select","options":["A","B","R"]},{"key":"countersink_angle_deg","type":"number"},{"key":"overall_length_mm","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"spot_drill":{"label":"Spot / NC centre drill","specs":[{"key":"diameter_mm","type":"number"},{"key":"point_angle_deg","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]},{"key":"coating","type":"select","options":["Uncoated","TiN","TiCN","TiAlN","AlTiN","DLC"]},{"key":"length_of_cut_mm","type":"number"},{"key":"max_depth_mm","type":"number"},{"key":"overall_length_mm","type":"number"},{"key":"shank_diameter_mm","type":"number"}]},"step_drill":{"label":"Step drill","specs":[{"key":"diameter_mm","type":"number"},{"key":"step_diameter_mm","type":"number"},{"key":"step_length_mm","type":"number"},{"key":"step_angle_deg","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"thread_mill":{"label":"Thread mill","specs":[{"key":"diameter_mm","type":"number"},{"key":"pitch_mm","type":"number"},{"key":"profile_angle","type":"number"},{"key":"thread_mill_type","type":"select","options":["Single tooth","Full profile"]},{"key":"length_of_cut_mm","type":"number"},{"key":"min_hole_mm","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"chamfer_mill":{"label":"Chamfer mill / spot-chamfer","specs":[{"key":"diameter_mm","type":"number"},{"key":"angle_deg","type":"number"},{"key":"tip_diameter_mm","type":"number"},{"key":"max_chamfer_mm","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"corner_rounding_mill":{"label":"Corner-rounding mill","specs":[{"key":"radius_mm","type":"number"},{"key":"diameter_mm","type":"number"},{"key":"tip_diameter_mm","type":"number"},{"key":"length_of_cut_mm","type":"number"},{"key":"flutes","type":"number"},{"key":"shank_diameter_mm","type":"number"},{"key":"overall_length_mm","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"t_slot_cutter":{"label":"T-slot cutter","specs":[{"key":"diameter_mm","type":"number"},{"key":"width_mm","type":"number"},{"key":"neck_diameter_mm","type":"number"},{"key":"reach_mm","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"dovetail_cutter":{"label":"Dovetail cutter","specs":[{"key":"diameter_mm","type":"number"},{"key":"angle_deg","type":"number"},{"key":"height_mm","type":"number"},{"key":"tool_material","type":"select","options":["HSS","HSS-Co","Carbide","Solid carbide","Cermet"]}]},"boring_head":{"label":"Boring head (VMC)","specs":[{"key":"min_bore_mm","type":"number"},{"key":"max_bore_mm","type":"number"},{"key":"step_mm","type":"number"},{"key":"shank","type":"text"},{"key":"insert_iso_code","type":"text"}]},"grooving_insert":{"label":"Grooving / parting insert","specs":[{"key":"iso_code","type":"text"},{"key":"grade","type":"text"},{"key":"width_mm","type":"number"},{"key":"corner_radius_mm","type":"number"},{"key":"profile","type":"select","options":["Flat","Full radius","Chamfered"]},{"key":"application","type":"select","options":["P (steel)","M (stainless)","K (cast iron)","N (non-ferrous)","S (superalloys)","H (hardened)"]},{"key":"cutting_edges","type":"number"}]},"threading_insert":{"label":"Threading insert","specs":[{"key":"iso_code","type":"text"},{"key":"grade","type":"text"},{"key":"side","type":"select","options":["External","Internal"]},{"key":"profile_angle","type":"number"},{"key":"profile_form","type":"select","options":["Full profile","Partial profile"]},{"key":"pitch_range","type":"text"},{"key":"pitch_mm","type":"number"},{"key":"hand","type":"select","options":["R","L","N","Right","Left","Neutral"]},{"key":"application","type":"select","options":["P (steel)","M (stainless)","K (cast iron)","N (non-ferrous)","S (superalloys)","H (hardened)"]},{"key":"cutting_edges","type":"number"}]},"turning_holder":{"label":"Turning tool holder","specs":[{"key":"iso_code","type":"text"},{"key":"shank_mm","type":"number"},{"key":"hand","type":"select","options":["R","L","N","Right","Left","Neutral"]},{"key":"shank_diameter_mm","type":"number"},{"key":"tip_direction","type":"number"},{"key":"nose_radius_mm","type":"number"},{"key":"width_mm","type":"number"},{"key":"max_depth_mm","type":"number"},{"key":"pitch_range","type":"text"},{"key":"profile_angle","type":"number"},{"key":"insert_iso_code","type":"text"},{"key":"insert_screw_torque_nm","type":"number"},{"key":"insert_screw_key","type":"text"}]},"grooving_holder":{"label":"Grooving / parting holder","specs":[{"key":"iso_code","type":"text"},{"key":"groove_type","type":"select","options":["External","Internal","Face","Parting blade"]},{"key":"shank_mm","type":"number"},{"key":"hand","type":"select","options":["R","L","N","Right","Left","Neutral"]},{"key":"width_mm","type":"number"},{"key":"max_depth_mm","type":"number"},{"key":"max_parting_diameter_mm","type":"number"},{"key":"min_bore_mm","type":"number"},{"key":"insert_iso_code","type":"text"},{"key":"insert_screw_torque_nm","type":"number"},{"key":"insert_screw_key","type":"text"}]},"threading_holder":{"label":"Threading holder","specs":[{"key":"iso_code","type":"text"},{"key":"side","type":"select","options":["External","Internal"]},{"key":"shank_mm","type":"number"},{"key":"hand","type":"select","options":["R","L","N","Right","Left","Neutral"]},{"key":"min_bore_mm","type":"number"},{"key":"insert_iso_code","type":"text"},{"key":"insert_screw_torque_nm","type":"number"},{"key":"insert_screw_key","type":"text"}]},"knurling_tool":{"label":"Knurling tool","specs":[{"key":"pattern","type":"select","options":["Straight","Diamond","Diagonal"]},{"key":"pitch_mm","type":"number"},{"key":"method","type":"select","options":["Form","Cut"]},{"key":"shank_mm","type":"number"}]},"boring_bar":{"label":"Boring bar","specs":[{"key":"iso_code","type":"text"},{"key":"min_bore_mm","type":"number"},{"key":"shank_mm","type":"number"},{"key":"shank_diameter_mm","type":"number"},{"key":"hand","type":"select","options":["R","L","N","Right","Left","Neutral"]},{"key":"tip_direction","type":"number"},{"key":"nose_radius_mm","type":"number"},{"key":"insert_iso_code","type":"text"},{"key":"insert_screw_torque_nm","type":"number"},{"key":"insert_screw_key","type":"text"}]},"lathe_drill":{"label":"Lathe drill / U-drill","specs":[{"key":"iso_code","type":"text"},{"key":"diameter_mm","type":"number"},{"key":"max_depth_mm","type":"number"},{"key":"shank_diameter_mm","type":"number"},{"key":"insert_iso_code","type":"text"}]},"lathe_socket":{"label":"Lathe reducing socket / accessory","specs":[{"key":"iso_code","type":"text"},{"key":"bore_mm","type":"number"},{"key":"shank_diameter_mm","type":"number"},{"key":"taper","type":"text"}]},"tool_holder":{"label":"Tool holder (VMC)","specs":[{"key":"taper","type":"select","options":["BT30","BT40","BT50","SK40","HSK63","CAT40","Other"]},{"key":"holder_type","type":"select","options":["ER collet chuck","Side lock","Shell mill arbor","Drill chuck","Tapping","Shrink fit","Hydraulic","Morse taper","Boring head shank"]},{"key":"gauge_length_mm","type":"number"}]},"collet":{"label":"Collet","specs":[{"key":"system","type":"select","options":["ER11","ER16","ER20","ER25","ER32","ER40","5C","Other"]},{"key":"size_mm","type":"number"}]},"milling_arbor":{"label":"Milling arbor","specs":[{"key":"bore_mm","type":"number"},{"key":"length_mm","type":"number"}]},"pull_stud":{"label":"Pull stud","specs":[{"key":"taper","type":"select","options":["BT30","BT40","BT50","SK40","CAT40"]},{"key":"standard","type":"text"}]},"indexable_end_mill":{"label":"Indexable end mill","specs":[{"key":"diameter_mm","type":"number"},{"key":"insert_pockets","type":"number"},{"key":"insert_iso_code","type":"text"},{"key":"length_of_cut_mm","type":"number"}]},"u_drill_insert":{"label":"U-drill insert","specs":[{"key":"iso_code","type":"text"},{"key":"grade","type":"text"},{"key":"position","type":"select","options":["Centre","Outside"]}]},"setup_block":{"label":"Setup block (1-2-3 block)","specs":[{"key":"length_mm","type":"number"},{"key":"width_mm","type":"number"},{"key":"height_mm","type":"number"}]},"parallels":{"label":"Parallels (pair)","specs":[{"key":"height_mm","type":"number"},{"key":"length_mm","type":"number"},{"key":"thickness_mm","type":"number"},{"key":"pair_tolerance_mm","type":"number"}]},"vise_stop":{"label":"Vise work stop","specs":[{"key":"side","type":"select","options":["Left","Right"]},{"key":"contact_height_mm","type":"number"},{"key":"contact_width_mm","type":"number"},{"key":"repeat_mm","type":"number"}]},"edge_finder":{"label":"Edge finder","specs":[{"key":"tip_diameter_mm","type":"number"},{"key":"shank_diameter_mm","type":"number"},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"z_setter":{"label":"Z setter","specs":[{"key":"height_mm","type":"number"},{"key":"resolution_mm","type":"number"},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"caliper":{"label":"Caliper","specs":[{"key":"reading","type":"select","options":["Vernier","Dial","Digital"]},{"key":"range_mm","type":"number"},{"key":"resolution_mm","type":"number"},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"micrometer":{"label":"Micrometer","specs":[{"key":"micrometer_type","type":"select","options":["Outside","Inside","Depth","Thread"]},{"key":"range","type":"text"},{"key":"resolution_mm","type":"number"},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"dial_indicator":{"label":"Dial / test indicator","specs":[{"key":"indicator_type","type":"select","options":["Plunger dial","Lever (test)","Digital"]},{"key":"range_mm","type":"number"},{"key":"resolution_mm","type":"number"},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"height_gauge":{"label":"Height gauge","specs":[{"key":"range_mm","type":"number"},{"key":"reading","type":"select","options":["Vernier","Dial","Digital"]},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"angle_gauge":{"label":"Protractor / angle gauge","specs":[{"key":"angle_type","type":"select","options":["Bevel protractor","Digital angle gauge","Angle block set"]},{"key":"resolution_deg","type":"number"},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"gauge_set":{"label":"Gauges (thread, radius, feeler, pin, go/no-go)","specs":[{"key":"gauge_type","type":"select","options":["Thread","Radius","Feeler","Pin","Go / no-go plug","Ring","Slip / block"]},{"key":"range","type":"text"},{"key":"serial_number","type":"text"},{"key":"calibration_due","type":"date"}]},"measuring_tape":{"label":"Steel rule / measuring tape / square","specs":[{"key":"rule_type","type":"select","options":["Steel rule","Measuring tape","Try square","Combination square"]},{"key":"length_mm","type":"number"}]},"machine_vise":{"label":"Machine vise","specs":[{"key":"jaw_width_mm","type":"number"},{"key":"max_opening_mm","type":"number"},{"key":"vise_type","type":"select","options":["Mechanical","Hydraulic","Self-centring","Pneumatic"]},{"key":"body_length_mm","type":"number"},{"key":"body_width_mm","type":"number"},{"key":"jaw_height_mm","type":"number"},{"key":"height_mm","type":"number"},{"key":"slot_width_mm","type":"number"},{"key":"clamp_force_kn","type":"number"},{"key":"handle_torque_nm","type":"number"},{"key":"hydraulic_setting","type":"text"},{"key":"jaw_type","type":"select","options":["Smooth","Serrated"]}]},"clamp":{"label":"Clamp / clamping kit","specs":[{"key":"clamp_type","type":"select","options":["Toggle","C clamp","F clamp","Step clamp kit","Welding clamp","Magnetic","Edge clamp","Fixed stop"]},{"key":"capacity_mm","type":"number"},{"key":"slot_width_mm","type":"number"},{"key":"stud_thread","type":"text"},{"key":"strap_count","type":"number"},{"key":"strap_length_mm","type":"number"},{"key":"strap_width_mm","type":"number"},{"key":"strap_sizes","type":"text"},{"key":"strap_thickness_mm","type":"number"},{"key":"nut_height_mm","type":"number"},{"key":"washer_diameter_mm","type":"number"},{"key":"stud_projection_mm","type":"number"},{"key":"body_length_mm","type":"number"},{"key":"body_width_mm","type":"number"},{"key":"height_mm","type":"number"},{"key":"force_kn","type":"number"},{"key":"strap_force_kn","type":"number"},{"key":"stud_torque_nm","type":"number"}]},"angle_plate":{"label":"Angle plate","specs":[{"key":"face_length_mm","type":"number"},{"key":"face_height_mm","type":"number"},{"key":"base_depth_mm","type":"number"},{"key":"wall_mm","type":"number"},{"key":"max_load_kg","type":"number"},{"key":"slot_width_mm","type":"number"}]},"fixture":{"label":"Fixture / jig","specs":[{"key":"fixture_type","type":"select","options":["Welding fixture","Machining fixture","Bending gauge","Assembly jig","Inspection fixture"]},{"key":"for_part","type":"text"},{"key":"machine","type":"text"}]},"welding_torch":{"label":"Welding torch / gun","specs":[{"key":"welding_process","type":"select","options":["MIG / MAG","TIG","Stick","Plasma"]},{"key":"rating_a","type":"number"},{"key":"cooling","type":"select","options":["Air","Water"]}]},"power_tool":{"label":"Power tool","specs":[{"key":"power_tool_type","type":"select","options":["Angle grinder","Die grinder","Drill / driver","Magnetic drill","Deburring tool","Impact wrench","Heat gun","Belt sander","Other"]},{"key":"power_w","type":"number"},{"key":"disc_mm","type":"number"},{"key":"brand_model","type":"text"}]},"hand_tool":{"label":"Hand tool","specs":[{"key":"hand_tool_type","type":"select","options":["Spanner set","Allen key set","Screwdriver set","Torque wrench","Hammer / mallet","File","Deburring blade","Pliers / cutters","Other"]},{"key":"size","type":"text"}]},"other":{"label":"Other","specs":[]}},"PARAM_ALIASES":{"drill_bit":{"flute_length_mm":"length_of_cut_mm"},"step_drill":{"d1_mm":"diameter_mm","d2_mm":"step_diameter_mm"},"boring_head":{"range_min_mm":"min_bore_mm","range_max_mm":"max_bore_mm"},"collet":{"er_size":"system","nominal_mm":"size_mm"},"indexable_end_mill":{"pockets":"insert_pockets","insert_seat":"insert_iso_code"},"face_mill":{"pockets":"insert_pockets","insert_seat":"insert_iso_code"},"knurling_tool":{"shank_height_mm":"shank_mm"}},"FAMILY_CATEGORIES":{"turning_insert":["turning_insert",{}],"external_turning_holder":["turning_holder",{}],"boring_bar":["boring_bar",{}],"grooving_insert":["grooving_insert",{}],"grooving_holder":["grooving_holder",{}],"threading_insert":["threading_insert",{}],"threading_holder":["threading_holder",{}],"knurling_tool":["knurling_tool",{}],"u_drill":["lathe_drill",{}],"u_drill_insert":["u_drill_insert",{}],"boring_bar_sleeve":["lathe_socket",{}],"morse_sleeve":["lathe_socket",{}],"drill_chuck":["lathe_socket",{}],"drill_arbor":["lathe_socket",{}],"er_collet_chuck":["lathe_socket",{}],"er_collet":["collet",{}],"live_centre":["other",{}],"centre_drill":["centre_drill",{}],"twist_drill":["drill_bit",{}],"spot_drill":["spot_drill",{}],"step_drill":["step_drill",{}],"reamer":["reamer",{}],"tap":["tap",{}],"end_mill":["end_mill",{"end_type":"Flat"}],"ball_end_mill":["end_mill",{"end_type":"Ball"}],"corner_radius_end_mill":["end_mill",{"end_type":"Corner radius"}],"roughing_end_mill":["end_mill",{"end_type":"Roughing"}],"chamfer_mill":["chamfer_mill",{}],"corner_rounding_end_mill":["corner_rounding_mill",{}],"t_slot_cutter":["t_slot_cutter",{}],"dovetail_cutter":["dovetail_cutter",{}],"thread_mill":["thread_mill",{}],"shoulder_mill":["indexable_end_mill",{}],"face_mill":["face_mill",{}],"high_feed_mill":["indexable_end_mill",{}],"milling_insert":["milling_insert",{}],"boring_head":["boring_head",{}],"bt40_holder":["tool_holder",{"taper":"BT40"}]},"KNURL_PATTERNS":{"RAA":"Straight","RBL":"Diagonal","RBR":"Diagonal"},"MARKS_KEY":"_catalogue_marks"}
"##;

fn tables() -> &'static Value {
    static TABLES: OnceLock<Value> = OnceLock::new();
    TABLES.get_or_init(|| serde_json::from_str(TABLES_JSON).expect("tool catalogue tables"))
}

/// `CATEGORY_BY_KEY.get(key)`.
pub fn category_by_key(key: &str) -> Option<&'static Value> {
    tables().get("CATEGORY_BY_KEY").and_then(|t| t.get(key))
}

/// `MARKS_KEY`.
pub fn marks_key() -> &'static str {
    tables().get("MARKS_KEY").and_then(Value::as_str).unwrap_or("")
}

// py: backend/app/services/tool_catalogue.py::_spec_value @ c636d9b4212a
/// A catalogue value in the form of a D2O spec field; None when it does not fit.
pub fn _spec_value(spec: &Value, raw: &Value) -> Option<Value> {
    if raw.is_null() || raw.as_str() == Some("") {
        return None;
    }
    let kind = get_str(spec, "type").unwrap_or("");
    if kind == "number" {
        if raw.is_boolean() {
            return None;
        }
        let value = match raw {
            Value::Number(_) | Value::String(_) => py_float(raw).ok()?,
            _ => return None,
        };
        if !value.is_finite() || value < 0.0 {
            return None;
        }
        return Some(if value.fract() == 0.0 { num_i(value as i64) } else { num_f(value) });
    }
    if kind == "select" {
        let text = sc_py::py_lower(py_str(raw).trim());
        return as_list(get(spec, "options")).iter().find(|option| sc_py::py_lower(&py_str(option)) == text).cloned();
    }
    if kind == "text" {
        let joined;
        let raw = if let Value::Array(values) = raw {
            joined = json!(values.iter().map(py_str).collect::<Vec<_>>().join("\u{2013}"));
            &joined
        } else {
            raw
        };
        let text: String = py_str(raw).trim().chars().take(200).collect();
        return if text.is_empty() { None } else { Some(json!(text)) };
    }
    None
}

// py: backend/app/services/tool_catalogue.py::catalogue_specs @ de0a3485aada
/// The D2O specs of a catalogue row: the engine's `specs` (D2O names) when it sends them, over the params with
/// the names of the category's spec fields, the tool material, the coating and, as the ISO code, the order code.
pub fn catalogue_specs(row: &Value) -> Value {
    let category_key = py_str(get(row, "category_key"));
    let category = category_by_key(&category_key).or_else(|| category_by_key("other")).unwrap_or(&NONE);
    // The engine's D2O-named specs over its params; then the D2O names and codes for what is still in engine form.
    let mut params: Dict = as_dict(or(get(row, "params"), &NONE)).cloned().unwrap_or_default();
    if let Some(specs) = as_dict(or(get(row, "specs"), &NONE)) {
        for (key, value) in specs {
            if key != marks_key() {
                params.insert(key.clone(), value.clone());
            }
        }
    }
    if category_key == "tool_holder" && !params.get("type").unwrap_or(&NONE).is_null() {
        let value = params["type"].clone();
        params.entry("holder_type").or_insert(value);
    }
    if let Some(aliases) = tables().get("PARAM_ALIASES").and_then(|t| t.get(&category_key)).and_then(Value::as_object) {
        for (name, key) in aliases {
            if !params.get(name).unwrap_or(&NONE).is_null() {
                let value = params[name].clone();
                params.entry(py_str(key)).or_insert(value);
            }
        }
    }
    if category_key == "knurling_tool" {
        if let Some(pattern) = params.get("pattern").and_then(Value::as_str).map(str::to_string) {
            let code = sc_py::py_upper(pattern.trim());
            let knurl = tables().get("KNURL_PATTERNS").unwrap_or(&NONE);
            let value = match knurl.get(&code) {
                Some(found) => found.clone(),
                None if code.starts_with('R') => json!("Diamond"),
                None => json!(pattern),
            };
            params.insert("pattern".to_string(), value);
        }
    }
    let mut source = Dict::new();
    source.insert("iso_code".into(), get(row, "order_code").clone());
    source.insert("tool_material".into(), get(row, "tool_material").clone());
    source.insert("coating".into(), get(row, "coating").clone());
    for (key, value) in &params {
        source.insert(key.clone(), value.clone());
    }
    let family = py_str(get(row, "family"));
    if let Some(extra) = tables().get("FAMILY_CATEGORIES").and_then(|t| t.get(&family)).and_then(|f| f.get(1)).and_then(Value::as_object) {
        for (key, value) in extra {
            source.insert(key.clone(), value.clone());
        }
    }
    let mut specs = Dict::new();
    for spec in as_list(get(category, "specs")) {
        let key = py_str(get(spec, "key"));
        if let Some(value) = _spec_value(spec, source.get(&key).unwrap_or(&NONE)) {
            specs.insert(key, value);
        }
    }
    Value::Object(specs)
}

// py: backend/app/services/tool_catalogue.py::row_name @ d915ff1cacdd
pub fn row_name(row: &Value) -> String {
    let category_key = py_str(get(row, "category_key"));
    let label_v = or(get(category_by_key(&category_key).unwrap_or(&NONE), "label"), get(row, "family")).clone();
    let code = py_str(or(get(row, "order_code"), get(row, "id")));
    // A code that already says what the tool is ("Carbide end mill 2F D25 long", "NC spot drill 16 x 90") is the name:
    // "End mill Carbide end mill ..." repeats the type on the HMI and the floor app (route C, 2026-11-06).
    let label = py_str(&label_v);
    let noun = if truthy(&label_v) {
        let lowered = sc_py::py_lower(&label);
        let last = lowered.split_whitespace().last().unwrap_or("").to_string();
        last.chars().filter(|c| c.is_ascii_lowercase()).collect::<String>()
    } else {
        String::new()
    };
    if !noun.is_empty() {
        let pattern = regex::Regex::new(&format!(r"\b{noun}\b")).expect("noun pattern");
        if pattern.is_match(&sc_py::py_lower(&code)) {
            return code.chars().take(255).collect();
        }
    }
    format!("{label} {code}").chars().take(255).collect()
}
