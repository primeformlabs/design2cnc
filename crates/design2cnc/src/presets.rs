//! Default shop machine, cutting-data, and tool-crib presets with explicit caller overrides.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use d2cnc_5axis_cam::{
    Mill5Kinematics, Mill5MachineSpec, Mill5StockForm, Mill5ToolCribEntry, Mill5ToolKind,
};
use sc_py::JsonMap;
use serde_json::{json, Map, Value};

/// Caller-supplied overrides for machine, controller, tooling, stock, workholding, and material.
#[derive(Clone, Debug, Default)]
pub struct PresetOverrides<'a> {
    pub material_family: Option<&'a str>,
    pub material_grade: Option<&'a str>,
    pub controller: Option<&'a str>,
    pub machine_profile: Option<&'a Value>,
    pub tools: Option<&'a [Value]>,
    pub stock_override: Option<&'a Value>,
    pub stock_allowance_mm: Option<f64>,
    pub workholding: Option<&'a Value>,
    pub strict_owned_tools: bool,
    pub optional_stop: bool,
    pub lathe_purpose: Option<&'a str>,
}

/// Complete in-memory milling machine, tool snapshot, cutters, cutting data, and release state.
#[derive(Clone, Debug)]
pub struct MillingMachineSetup {
    pub machine: Value,
    pub tool_snapshot: Value,
    pub cutters: Vec<Value>,
    pub cutting: Value,
    pub state: Value,
    pub tool_diameters: BTreeMap<usize, f64>,
    pub material_family: String,
    pub material_grade: String,
    pub controller: String,
    pub stock_override: Option<Value>,
    pub stock_allowance_mm: Option<f64>,
    pub strict_owned_tools: bool,
}

/// Complete in-memory 5-axis machine, tool crib, and setup configuration for `d2cnc-5axis-cam`.
#[derive(Clone, Debug)]
pub struct Mill5MachineSetup {
    pub machine: Mill5MachineSpec,
    pub tools: Vec<Mill5ToolCribEntry>,
    pub material_family: String,
    pub material_grade: String,
    pub controller: String,
    pub stock_form: Mill5StockForm,
    pub stock_allowance_mm: f64,
    pub top_allowance_mm: f64,
    pub grip_stub_mm: f64,
    pub work_offset: String,
    pub strict_owned_tools: bool,
    pub optional_stop: bool,
}

/// Default 5-axis starter tool crib covering facing, 3+2 roughing/finishing, simultaneous
/// ball-nose surfacing, chamfering, spot drilling, and metric twist drilling.
pub fn default_mill5_tools() -> Vec<Mill5ToolCribEntry> {
    struct ToolSpec {
        pocket: u32,
        id: &'static str,
        kind: Mill5ToolKind,
        dia: f64,
        flutes: u32,
        flute_len: f64,
        reach: f64,
        neck_dia: Option<f64>,
        shank_dia: f64,
        holder_dia: f64,
        angle_deg: Option<f64>,
        center_cutting: bool,
        max_depth: Option<f64>,
    }

    let specs = [
        ToolSpec { pocket: 1, id: "fm50", kind: Mill5ToolKind::FaceMill, dia: 50.0, flutes: 5, flute_len: 10.0, reach: 45.0, neck_dia: None, shank_dia: 22.0, holder_dia: 50.0, angle_deg: None, center_cutting: false, max_depth: None },
        ToolSpec { pocket: 2, id: "em16", kind: Mill5ToolKind::FlatEndMill, dia: 16.0, flutes: 3, flute_len: 36.0, reach: 60.0, neck_dia: Some(15.2), shank_dia: 16.0, holder_dia: 42.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 3, id: "em12", kind: Mill5ToolKind::FlatEndMill, dia: 12.0, flutes: 3, flute_len: 30.0, reach: 55.0, neck_dia: Some(11.4), shank_dia: 12.0, holder_dia: 38.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 4, id: "em10", kind: Mill5ToolKind::FlatEndMill, dia: 10.0, flutes: 3, flute_len: 24.0, reach: 48.0, neck_dia: Some(9.4), shank_dia: 10.0, holder_dia: 34.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 5, id: "em8", kind: Mill5ToolKind::FlatEndMill, dia: 8.0, flutes: 3, flute_len: 22.0, reach: 42.0, neck_dia: Some(7.4), shank_dia: 8.0, holder_dia: 32.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 6, id: "em6", kind: Mill5ToolKind::FlatEndMill, dia: 6.0, flutes: 3, flute_len: 18.0, reach: 36.0, neck_dia: Some(5.6), shank_dia: 6.0, holder_dia: 28.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 7, id: "em4", kind: Mill5ToolKind::FlatEndMill, dia: 4.0, flutes: 3, flute_len: 12.0, reach: 26.0, neck_dia: Some(3.7), shank_dia: 4.0, holder_dia: 24.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 8, id: "bm10", kind: Mill5ToolKind::BallEndMill, dia: 10.0, flutes: 2, flute_len: 20.0, reach: 50.0, neck_dia: Some(9.4), shank_dia: 10.0, holder_dia: 34.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 9, id: "bm8", kind: Mill5ToolKind::BallEndMill, dia: 8.0, flutes: 2, flute_len: 16.0, reach: 44.0, neck_dia: Some(7.4), shank_dia: 8.0, holder_dia: 32.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 10, id: "bm6", kind: Mill5ToolKind::BallEndMill, dia: 6.0, flutes: 2, flute_len: 14.0, reach: 38.0, neck_dia: Some(5.6), shank_dia: 6.0, holder_dia: 28.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 11, id: "bm4", kind: Mill5ToolKind::BallEndMill, dia: 4.0, flutes: 2, flute_len: 10.0, reach: 28.0, neck_dia: Some(3.7), shank_dia: 4.0, holder_dia: 24.0, angle_deg: None, center_cutting: true, max_depth: None },
        ToolSpec { pocket: 12, id: "ch10", kind: Mill5ToolKind::ChamferMill, dia: 10.0, flutes: 4, flute_len: 10.0, reach: 32.0, neck_dia: None, shank_dia: 10.0, holder_dia: 32.0, angle_deg: Some(90.0), center_cutting: false, max_depth: None },
        ToolSpec { pocket: 13, id: "sd8", kind: Mill5ToolKind::SpotDrill, dia: 8.0, flutes: 2, flute_len: 16.0, reach: 34.0, neck_dia: None, shank_dia: 8.0, holder_dia: 32.0, angle_deg: Some(90.0), center_cutting: true, max_depth: None },
        ToolSpec { pocket: 14, id: "dr4", kind: Mill5ToolKind::TwistDrill, dia: 4.0, flutes: 2, flute_len: 36.0, reach: 48.0, neck_dia: None, shank_dia: 4.0, holder_dia: 24.0, angle_deg: Some(118.0), center_cutting: true, max_depth: Some(32.0) },
        ToolSpec { pocket: 15, id: "dr5", kind: Mill5ToolKind::TwistDrill, dia: 5.0, flutes: 2, flute_len: 44.0, reach: 56.0, neck_dia: None, shank_dia: 5.0, holder_dia: 28.0, angle_deg: Some(118.0), center_cutting: true, max_depth: Some(40.0) },
        ToolSpec { pocket: 16, id: "dr6", kind: Mill5ToolKind::TwistDrill, dia: 6.0, flutes: 2, flute_len: 50.0, reach: 64.0, neck_dia: None, shank_dia: 6.0, holder_dia: 28.0, angle_deg: Some(118.0), center_cutting: true, max_depth: Some(46.0) },
        ToolSpec { pocket: 17, id: "dr8", kind: Mill5ToolKind::TwistDrill, dia: 8.0, flutes: 2, flute_len: 60.0, reach: 74.0, neck_dia: None, shank_dia: 8.0, holder_dia: 32.0, angle_deg: Some(118.0), center_cutting: true, max_depth: Some(56.0) },
        ToolSpec { pocket: 18, id: "dr10", kind: Mill5ToolKind::TwistDrill, dia: 10.0, flutes: 2, flute_len: 70.0, reach: 84.0, neck_dia: None, shank_dia: 10.0, holder_dia: 34.0, angle_deg: Some(118.0), center_cutting: true, max_depth: Some(64.0) },
        ToolSpec { pocket: 19, id: "dr12", kind: Mill5ToolKind::TwistDrill, dia: 12.0, flutes: 2, flute_len: 80.0, reach: 94.0, neck_dia: None, shank_dia: 12.0, holder_dia: 38.0, angle_deg: Some(118.0), center_cutting: true, max_depth: Some(72.0) },
    ];

    specs
        .iter()
        .map(|s| Mill5ToolCribEntry {
            id: s.id.to_string(),
            kind: s.kind,
            diameter_mm: s.dia,
            flutes: s.flutes,
            flute_len_mm: s.flute_len,
            reach_mm: s.reach,
            shank_dia_mm: Some(s.shank_dia),
            neck_dia_mm: s.neck_dia,
            neck_len_mm: s.neck_dia.map(|_| s.reach),
            holder_dia_mm: Some(s.holder_dia),
            holder_len_mm: Some(42.0),
            gauge_len_mm: Some(s.reach + 48.0),
            corner_rad_mm: None,
            angle_deg: s.angle_deg,
            center_cutting: s.center_cutting,
            max_depth_mm: s.max_depth,
            material: "carbide".to_string(),
            coolant_type: "flood".to_string(),
            pocket: Some(s.pocket),
            h_offset: Some(s.pocket),
            d_offset: Some(s.pocket),
            catalog_id: None,
            owned: true,
        })
        .collect()
}

fn cutting_data_for_material(family: &str) -> Value {
    // Note: `drill.vc_m_min` is plain-HSS base speed (`cutting_data_model::tool_speed` scales
    // `hss_co` by 1.8x and `carbide` by 3.0x). Keeping HSS base prevents plain M2 HSS drills
    // from burning up in SUS304 while still giving carbide drills full carbide surface speed.
    match family.to_ascii_lowercase().as_str() {
        "steel" | "mild_steel" | "mild steel" | "carbon_steel" | "carbon steel" => json!({
            "_group": "ST",
            "end_mill": { "vc_m_min": 110.0, "feed_per_tooth_ratio": 0.006 },
            "drill": { "vc_m_min": 20.0, "feed_per_rev_ratio": 0.015 },
            "indexable": { "vc_m_min": 160.0, "fz_mm": 0.10 },
            "high_feed": { "vc_m_min": 140.0, "fz_mm": 0.25 }
        }),
        "stainless" | "stainless_steel" | "stainless steel" => json!({
            "_group": "SS",
            "end_mill": { "vc_m_min": 75.0, "feed_per_tooth_ratio": 0.0045 },
            "drill": { "vc_m_min": 7.5, "feed_per_rev_ratio": 0.012 },
            "indexable": { "vc_m_min": 115.0, "fz_mm": 0.09 },
            "high_feed": { "vc_m_min": 100.0, "fz_mm": 0.20 }
        }),
        "brass" | "copper" => json!({
            "_group": "BR",
            "end_mill": { "vc_m_min": 220.0, "feed_per_tooth_ratio": 0.008 },
            "drill": { "vc_m_min": 30.0, "feed_per_rev_ratio": 0.018 },
            "indexable": { "vc_m_min": 280.0, "fz_mm": 0.12 },
            "high_feed": { "vc_m_min": 250.0, "fz_mm": 0.30 }
        }),
        _ => json!({
            "_group": "AL",
            "end_mill": { "vc_m_min": 240.0, "feed_per_tooth_ratio": 0.008 },
            "drill": { "vc_m_min": 35.0, "feed_per_rev_ratio": 0.020 },
            "indexable": { "vc_m_min": 350.0, "fz_mm": 0.12 },
            "high_feed": { "vc_m_min": 300.0, "fz_mm": 0.35 }
        }),
    }
}

/// Real physical tool crib proven on the internal Mitsubishi M80 VMC (MOCHA / plate fixtures).
/// Strictly physical shop cutters: TABIKUT APMT1604 Ø63 face mill, coated-carbide Ø12/Ø8/Ø6 end mills,
/// Ø10 120° spot drill, Ø10 90° chamfer mill, and Miranda M2 plain HSS twist drills (Ø6.5/Ø8.0/Ø9.0)
/// explicitly tagged `tool_material: "hss"` so ClearNC enforces safe SUS304 cutting speeds.
pub fn internal_shop_m80_milling_tools() -> Vec<Value> {
    vec![
        json!({
            "pocket": 1, "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1,
            "assembly_id": "face_63",
            "name": "63mm 5F Face Mill (TABIKUT APMT1604 R0.8)",
            "category": "face_mill",
            "diameter_mm": 63.0, "flutes": 5, "flute_length_mm": 10.0, "reach_mm": 45.0,
            "shank_diameter_mm": 22.0, "holder_diameter_mm": 63.0,
            "max_step_over_pct": 60.0, "center_cutting": false,
            "tool_material": "indexable_carbide"
        }),
        json!({
            "pocket": 2, "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2,
            "assembly_id": "rough_12",
            "name": "12mm 4F Coated Carbide Rougher (FL45)",
            "category": "end_mill",
            "diameter_mm": 12.0, "flutes": 4, "flute_length_mm": 45.0, "reach_mm": 45.0,
            "shank_diameter_mm": 12.0, "holder_diameter_mm": 40.0,
            "comp_mode": "wear", "center_cutting": true,
            "tool_material": "coated_carbide"
        }),
        json!({
            "pocket": 3, "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3,
            "assembly_id": "drill_65",
            "name": "6.5mm Miranda M2 Plain HSS Twist Drill (118deg)",
            "category": "drill_bit",
            "diameter_mm": 6.5, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 42.0,
            "shank_diameter_mm": 6.5, "holder_diameter_mm": 36.0,
            "angle_deg": 118.0, "depth_ref": "full_dia",
            "tool_material": "hss"
        }),
        json!({
            "pocket": 4, "tool_number": 4, "length_offset_number": 4, "diameter_offset_number": 4,
            "assembly_id": "slot_8",
            "name": "8mm 3F Coated Carbide End Mill (FL23)",
            "category": "end_mill",
            "diameter_mm": 8.0, "flutes": 3, "flute_length_mm": 23.0, "reach_mm": 26.0,
            "shank_diameter_mm": 8.0, "holder_diameter_mm": 36.0,
            "comp_mode": "wear", "center_cutting": true,
            "tool_material": "coated_carbide"
        }),
        json!({
            "pocket": 5, "tool_number": 5, "length_offset_number": 5, "diameter_offset_number": 5,
            "assembly_id": "em_6",
            "name": "6mm 3F Coated Carbide End Mill (FL22)",
            "category": "end_mill",
            "diameter_mm": 6.0, "flutes": 3, "flute_length_mm": 22.0, "reach_mm": 26.0,
            "shank_diameter_mm": 6.0, "holder_diameter_mm": 32.0,
            "comp_mode": "wear", "center_cutting": true,
            "tool_material": "coated_carbide"
        }),
        json!({
            "pocket": 6, "tool_number": 6, "length_offset_number": 6, "diameter_offset_number": 6,
            "assembly_id": "spot_10",
            "name": "10mm 120deg Coated Carbide Spot Drill",
            "category": "spot_drill",
            "diameter_mm": 10.0, "flutes": 2, "flute_length_mm": 18.0, "reach_mm": 30.0,
            "shank_diameter_mm": 10.0, "holder_diameter_mm": 36.0,
            "angle_deg": 120.0,
            "tool_material": "coated_carbide"
        }),
        json!({
            "pocket": 7, "tool_number": 7, "length_offset_number": 7, "diameter_offset_number": 7,
            "assembly_id": "csk_10",
            "name": "10mm 90deg Coated Carbide Chamfer Mill",
            "category": "chamfer_mill",
            "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 10.0, "reach_mm": 32.0,
            "shank_diameter_mm": 10.0, "holder_diameter_mm": 36.0,
            "angle_deg": 90.0, "tip_rad_mm": 0.0,
            "tool_material": "coated_carbide"
        }),
        json!({
            "pocket": 8, "tool_number": 8, "length_offset_number": 8, "diameter_offset_number": 8,
            "assembly_id": "drill_90",
            "name": "9.0mm Miranda M2 Plain HSS Twist Drill (118deg)",
            "category": "drill_bit",
            "diameter_mm": 9.0, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 45.0,
            "shank_diameter_mm": 9.0, "holder_diameter_mm": 36.0,
            "angle_deg": 118.0, "depth_ref": "full_dia",
            "tool_material": "hss"
        }),
        json!({
            "pocket": 9, "tool_number": 9, "length_offset_number": 9, "diameter_offset_number": 9,
            "assembly_id": "rough_12_long",
            "name": "12mm 4F Long-Reach Coated Carbide End Mill (Reach 65)",
            "category": "end_mill",
            "diameter_mm": 12.0, "flutes": 4, "flute_length_mm": 44.0, "reach_mm": 65.0,
            "neck_diameter_mm": 11.4, "neck_length_mm": 65.0,
            "shank_diameter_mm": 12.0, "holder_diameter_mm": 40.0,
            "comp_mode": "wear", "center_cutting": true,
            "tool_material": "coated_carbide"
        }),
        json!({
            "pocket": 10, "tool_number": 10, "length_offset_number": 10, "diameter_offset_number": 10,
            "assembly_id": "drill_80",
            "name": "8.0mm Miranda M2 Plain HSS Twist Drill (118deg)",
            "category": "drill_bit",
            "diameter_mm": 8.0, "flutes": 2, "flute_length_mm": 40.0, "reach_mm": 45.0,
            "shank_diameter_mm": 8.0, "holder_diameter_mm": 36.0,
            "angle_deg": 118.0, "depth_ref": "full_dia",
            "tool_material": "hss"
        }),
        json!({
            "pocket": 11, "tool_number": 11, "length_offset_number": 11, "diameter_offset_number": 11,
            "assembly_id": "finish_6_long",
            "name": "6mm 4F Long-Flute Coated Carbide End Mill (FL44)",
            "category": "end_mill",
            "diameter_mm": 6.0, "flutes": 4, "flute_length_mm": 44.0, "reach_mm": 44.0,
            "shank_diameter_mm": 6.0, "holder_diameter_mm": 32.0,
            "comp_mode": "wear", "center_cutting": true,
            "tool_material": "coated_carbide"
        }),
    ]
}

fn default_milling_tools() -> Vec<Value> {
    struct ToolDef {
        pocket: usize,
        asm_id: &'static str,
        name: &'static str,
        category: &'static str,
        dia: f64,
        flute: f64,
        reach: f64,
        flutes: i64,
        pitch: Option<f64>,
    }

    let defs = [
        ToolDef { pocket: 1, asm_id: "FM-50", name: "50mm Face Mill", category: "face_mill", dia: 50.0, flute: 12.0, reach: 45.0, flutes: 5, pitch: None },
        ToolDef { pocket: 2, asm_id: "EM-16", name: "16mm Flat End Mill", category: "end_mill", dia: 16.0, flute: 40.0, reach: 65.0, flutes: 3, pitch: None },
        ToolDef { pocket: 3, asm_id: "EM-12", name: "12mm Flat End Mill", category: "end_mill", dia: 12.0, flute: 32.0, reach: 55.0, flutes: 3, pitch: None },
        ToolDef { pocket: 4, asm_id: "EM-10", name: "10mm Flat End Mill", category: "end_mill", dia: 10.0, flute: 28.0, reach: 50.0, flutes: 3, pitch: None },
        ToolDef { pocket: 5, asm_id: "EM-8", name: "8mm Flat End Mill", category: "end_mill", dia: 8.0, flute: 24.0, reach: 45.0, flutes: 3, pitch: None },
        ToolDef { pocket: 6, asm_id: "EM-6", name: "6mm Flat End Mill", category: "end_mill", dia: 6.0, flute: 20.0, reach: 40.0, flutes: 3, pitch: None },
        ToolDef { pocket: 7, asm_id: "EM-4", name: "4mm Flat End Mill", category: "end_mill", dia: 4.0, flute: 14.0, reach: 30.0, flutes: 3, pitch: None },
        ToolDef { pocket: 8, asm_id: "EM-3", name: "3mm Flat End Mill", category: "end_mill", dia: 3.0, flute: 12.0, reach: 25.0, flutes: 3, pitch: None },
        ToolDef { pocket: 9, asm_id: "EM-2", name: "2mm Flat End Mill", category: "end_mill", dia: 2.0, flute: 8.0, reach: 20.0, flutes: 2, pitch: None },
        ToolDef { pocket: 10, asm_id: "BM-6", name: "6mm Ball End Mill", category: "ball_end_mill", dia: 6.0, flute: 20.0, reach: 40.0, flutes: 2, pitch: None },
        ToolDef { pocket: 11, asm_id: "BM-4", name: "4mm Ball End Mill", category: "ball_end_mill", dia: 4.0, flute: 14.0, reach: 30.0, flutes: 2, pitch: None },
        ToolDef { pocket: 12, asm_id: "CH-10", name: "10mm 90deg Chamfer Mill", category: "chamfer_mill", dia: 10.0, flute: 10.0, reach: 35.0, flutes: 4, pitch: None },
        ToolDef { pocket: 13, asm_id: "SD-8", name: "8mm 90deg Spot Drill", category: "spot_drill", dia: 8.0, flute: 15.0, reach: 40.0, flutes: 2, pitch: None },
        ToolDef { pocket: 14, asm_id: "DR-3", name: "3.0mm Carbide Drill", category: "drill_bit", dia: 3.0, flute: 28.0, reach: 40.0, flutes: 2, pitch: None },
        ToolDef { pocket: 15, asm_id: "DR-4", name: "4.0mm Carbide Drill", category: "drill_bit", dia: 4.0, flute: 36.0, reach: 50.0, flutes: 2, pitch: None },
        ToolDef { pocket: 16, asm_id: "DR-5", name: "5.0mm Carbide Drill", category: "drill_bit", dia: 5.0, flute: 45.0, reach: 60.0, flutes: 2, pitch: None },
        ToolDef { pocket: 17, asm_id: "DR-6", name: "6.0mm Carbide Drill", category: "drill_bit", dia: 6.0, flute: 50.0, reach: 65.0, flutes: 2, pitch: None },
        ToolDef { pocket: 18, asm_id: "DR-6.8", name: "6.8mm Carbide Drill", category: "drill_bit", dia: 6.8, flute: 55.0, reach: 70.0, flutes: 2, pitch: None },
        ToolDef { pocket: 19, asm_id: "DR-8", name: "8.0mm Carbide Drill", category: "drill_bit", dia: 8.0, flute: 60.0, reach: 75.0, flutes: 2, pitch: None },
        ToolDef { pocket: 20, asm_id: "DR-8.5", name: "8.5mm Carbide Drill", category: "drill_bit", dia: 8.5, flute: 60.0, reach: 75.0, flutes: 2, pitch: None },
        ToolDef { pocket: 21, asm_id: "DR-10", name: "10.0mm Carbide Drill", category: "drill_bit", dia: 10.0, flute: 70.0, reach: 85.0, flutes: 2, pitch: None },
        ToolDef { pocket: 22, asm_id: "DR-12", name: "12.0mm Carbide Drill", category: "drill_bit", dia: 12.0, flute: 80.0, reach: 95.0, flutes: 2, pitch: None },
        ToolDef { pocket: 23, asm_id: "TAP-M6", name: "M6x1.0 Machine Tap", category: "tap", dia: 6.0, flute: 22.0, reach: 45.0, flutes: 3, pitch: Some(1.0) },
        ToolDef { pocket: 24, asm_id: "TAP-M8", name: "M8x1.25 Machine Tap", category: "tap", dia: 8.0, flute: 26.0, reach: 50.0, flutes: 3, pitch: Some(1.25) },
    ];

    defs.iter()
        .map(|d| {
            let mut v = json!({
                "assembly_id": d.asm_id,
                "name": d.name,
                "category": d.category,
                "diameter_mm": d.dia,
                "flute_length_mm": d.flute,
                "reach_mm": d.reach,
                "flutes": d.flutes,
                "pocket": d.pocket,
                "tool_number": d.pocket,
                "length_offset_number": d.pocket,
                "diameter_offset_number": d.pocket,
                "tool_material": "carbide",
            });
            if let Some(p) = d.pitch {
                v["pitch_mm"] = json!(p);
            }
            // Long-reach starter end mills (`reach > flute`) carry standard relieved necks
            // (0.6–0.8 mm diametral clearance) so their declared reach is usable on deep walls
            // without shank rubbing (`CNC-M05` / `CNC-SIM03`), matching `internal_shop_m80_milling_tools`.
            if d.category == "end_mill" && d.reach > d.flute + 1.0 && d.dia >= 10.0 {
                let relief = if d.dia >= 16.0 { 0.8 } else { 0.6 };
                v["neck_diameter_mm"] = json!((d.dia - relief).max(1.0));
                v["neck_length_mm"] = json!(d.reach);
            }
            v
        })
        .collect()
}

fn iso_group_for_material_family(family: &str) -> &'static str {
    match family.to_ascii_lowercase().as_str() {
        "steel" | "mild_steel" | "mild steel" | "carbon_steel" | "carbon steel" | "alloy_steel" => "P",
        "stainless" | "stainless_steel" | "stainless steel" => "M",
        "cast_iron" | "cast iron" => "K",
        "titanium" | "inconel" | "superalloy" => "S",
        "hardened" | "tool_steel" => "H",
        _ => "N",
    }
}

fn holder_dia_for_shank(shank_mm: f64) -> f64 {
    if shank_mm <= 10.0 {
        28.0 // ER16
    } else if shank_mm <= 16.0 {
        42.0 // ER25
    } else if shank_mm <= 20.0 {
        50.0 // ER32
    } else if shank_mm <= 26.0 {
        63.0 // ER40
    } else {
        72.0 // BT40 SLA32 side-lock
    }
}

fn cached_vmc_toolcat_rows() -> &'static Vec<Value> {
    static ROWS: OnceLock<Vec<Value>> = OnceLock::new();
    ROWS.get_or_init(|| {
        d2cnc_toolcat::data::all_rows()
            .unwrap_or_default()
            .into_iter()
            .filter(|r| {
                r.get("machines")
                    .and_then(Value::as_array)
                    .is_some_and(|m| m.iter().any(|x| x.as_str() == Some("vmc")))
            })
            .collect()
    })
}

/// Build Tier-2 market catalog VMC cutters from `d2cnc-toolcat` for the given material family.
///
/// Every entry carries `source: "catalogue"` and `owned: false` so `d2cnc-milling-cam` always
/// prefers Tier-1 owned shop crib tools first and only pulls from this standard catalog when
/// the owned crib cannot physically fit or reach a feature (e.g. deep holes in thick plates,
/// indexable U-drills Ø13–40 mm, DIN 340/1869 long-series drills, and long-neck end mills).
pub fn standard_vmc_catalog_tools(material_family: &str) -> Vec<Value> {
    cached_standard_vmc_catalog_tools(iso_group_for_material_family(material_family)).clone()
}

fn cached_standard_vmc_catalog_tools(iso: &'static str) -> &'static Vec<Value> {
    static ISO_P: OnceLock<Vec<Value>> = OnceLock::new();
    static ISO_M: OnceLock<Vec<Value>> = OnceLock::new();
    static ISO_K: OnceLock<Vec<Value>> = OnceLock::new();
    static ISO_S: OnceLock<Vec<Value>> = OnceLock::new();
    static ISO_H: OnceLock<Vec<Value>> = OnceLock::new();
    static ISO_N: OnceLock<Vec<Value>> = OnceLock::new();
    let slot = match iso {
        "P" => &ISO_P,
        "M" => &ISO_M,
        "K" => &ISO_K,
        "S" => &ISO_S,
        "H" => &ISO_H,
        _ => &ISO_N,
    };
    slot.get_or_init(|| build_standard_vmc_catalog_tools_for_iso(iso))
}

fn build_standard_vmc_catalog_tools_for_iso(iso: &str) -> Vec<Value> {
    let preferred_flutes = if iso == "N" { 3_i64 } else { 4_i64 };
    let mut out = Vec::new();

    for row in cached_vmc_toolcat_rows() {
        let Some(family) = row.get("family").and_then(Value::as_str) else {
            continue;
        };
        let groups_ok = row
            .get("material_groups")
            .and_then(Value::as_array)
            .is_some_and(|g| g.iter().any(|x| x.as_str() == Some(iso)));
        if !groups_ok {
            continue;
        }
        let Some(params) = row.get("params").and_then(Value::as_object) else {
            continue;
        };
        let raw_id = row.get("id").and_then(Value::as_str).unwrap_or("");
        if raw_id.is_empty() {
            continue;
        }
        let order_code = row
            .get("order_code")
            .and_then(Value::as_str)
            .unwrap_or(raw_id);
        let raw_mat = row
            .get("tool_material")
            .and_then(Value::as_str)
            .unwrap_or("carbide");
        let price = row.get("price_inr").and_then(Value::as_f64).unwrap_or(1000.0);

        match family {
            "u_drill" => {
                let Some(dia) = params.get("diameter_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let Some(max_depth) = params.get("max_depth_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let ratio = params.get("depth_ratio").and_then(Value::as_i64).unwrap_or(3);
                let shank = params.get("shank_diameter_mm").and_then(Value::as_f64).unwrap_or(25.0);
                let holder_dia = holder_dia_for_shank(shank).max(dia + 12.0);
                // Prefix `01_udrill_{ratio}d` ensures U-drills beat twist drills and shorter L/D wins.
                let sort_id = format!("cat_01_udrill_{ratio}d_{raw_id}");
                let asm_id = format!("CAT-{raw_id}");
                out.push(json!({
                    "id": sort_id,
                    "assembly_id": asm_id,
                    "catalogue_id": raw_id,
                    "cutter_tool_item_id": format!("cid-cat-{raw_id}"),
                    "name": format!("Indexable U-Drill {order_code}"),
                    "category": "drill_bit",
                    "tool_type": "drill",
                    "diameter_mm": dia,
                    "flute_length_mm": max_depth,
                    "flute_mm": max_depth,
                    "reach_mm": max_depth + 4.0,
                    "usable_length_mm": max_depth + 4.0,
                    "max_depth_mm": max_depth,
                    "flutes": 2,
                    "num_flutes": 2,
                    "angle_deg": 180.0,
                    "tip_angle_deg": 180.0,
                    "point_angle_deg": 180.0,
                    "tool_material": "indexable_carbide",
                    "coolant_through": true,
                    "coolant_type": "through_spindle",
                    "shank_diameter_mm": shank,
                    "holder_diameter_mm": holder_dia,
                    "measured_length_mm": max_depth + 65.0,
                    "center_cutting": true,
                    "source": "catalogue",
                    "owned": false,
                    "tier": 2,
                    "price_inr": price,
                    "pack_qty": 1,
                }));
            }
            "twist_drill" => {
                let shank_kind = params
                    .get("shank")
                    .and_then(Value::as_str)
                    .unwrap_or("straight");
                if !shank_kind.eq_ignore_ascii_case("straight") {
                    continue;
                }
                let point_angle = params
                    .get("point_angle_deg")
                    .and_then(Value::as_f64)
                    .unwrap_or(118.0);
                let length_class = params
                    .get("length_class")
                    .and_then(Value::as_str)
                    .unwrap_or("jobber");
                // Keep one canonical grade per DIN length series (carbide 3xD/5xD + HSS-Co 135°).
                if raw_mat.eq_ignore_ascii_case("HSS") {
                    continue;
                }
                if raw_mat.eq_ignore_ascii_case("HSS-Co") && (point_angle - 118.0).abs() < 1.0 {
                    continue;
                }
                let Some(dia) = params.get("diameter_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let Some(flute) = params.get("flute_length_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let oal = params
                    .get("overall_length_mm")
                    .and_then(Value::as_f64)
                    .unwrap_or(flute + 45.0);
                let max_depth = params
                    .get("max_depth_mm")
                    .and_then(Value::as_f64)
                    .filter(|&v| v > 0.0)
                    .unwrap_or((flute - dia).max(flute * 0.8));
                let shank = params
                    .get("shank_diameter_mm")
                    .and_then(Value::as_f64)
                    .filter(|&v| v > 0.0)
                    .unwrap_or(dia);
                let reach = (oal - 28.0).max(flute);
                let holder_dia = holder_dia_for_shank(shank).max(dia + 12.0);
                let tool_material = if raw_mat.eq_ignore_ascii_case("carbide") {
                    "coated_carbide"
                } else {
                    "hss_co"
                };
                let coolant_through = params
                    .get("coolant_through")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                // Deterministic stiffness & productivity priority:
                // 02 = DIN 6537 3xD carbide, 03 = DIN 6537 5xD carbide,
                // 04 = DIN 338 jobber HSS-Co, 05 = DIN 340 long HSS-Co, 06 = DIN 1869 extra-long HSS-Co.
                let rank = match length_class {
                    "3xD" => "02_c3d",
                    "5xD" => "03_c5d",
                    "jobber" => "04_jobber",
                    "long" => "05_long",
                    _ => "06_xlong",
                };
                let sort_id = format!("cat_{rank}_{raw_id}");
                let asm_id = format!("CAT-{raw_id}");
                let mut entry = json!({
                    "id": sort_id,
                    "assembly_id": asm_id,
                    "catalogue_id": raw_id,
                    "cutter_tool_item_id": format!("cid-cat-{raw_id}"),
                    "name": order_code,
                    "category": "drill_bit",
                    "tool_type": "drill",
                    "diameter_mm": dia,
                    "flute_length_mm": flute,
                    "flute_mm": flute,
                    "reach_mm": reach,
                    "usable_length_mm": reach,
                    "max_depth_mm": max_depth,
                    "flutes": 2,
                    "num_flutes": 2,
                    "angle_deg": point_angle,
                    "tip_angle_deg": point_angle,
                    "point_angle_deg": point_angle,
                    "tool_material": tool_material,
                    "shank_diameter_mm": shank,
                    "holder_diameter_mm": holder_dia,
                    "measured_length_mm": reach + 35.0,
                    "center_cutting": true,
                    "source": "catalogue",
                    "owned": false,
                    "tier": 2,
                    "price_inr": price,
                    "pack_qty": 1,
                });
                if coolant_through {
                    entry["coolant_through"] = json!(true);
                    entry["coolant_type"] = json!("through_spindle");
                }
                out.push(entry);
            }
            "end_mill" => {
                if params.get("centre_cutting").and_then(Value::as_bool) != Some(true) {
                    continue;
                }
                if !raw_mat.eq_ignore_ascii_case("carbide") {
                    continue;
                }
                let is_long_neck = params.get("neck_diameter_mm").and_then(Value::as_f64).is_some();
                let flutes = params.get("flutes").and_then(Value::as_i64).unwrap_or(4);
                if !is_long_neck && flutes != preferred_flutes {
                    continue;
                }
                let Some(dia) = params.get("diameter_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let Some(flute) = params.get("length_of_cut_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let reach = params
                    .get("reach_mm")
                    .and_then(Value::as_f64)
                    .filter(|&v| v > 0.0)
                    .unwrap_or(flute)
                    .max(flute);
                let shank = params
                    .get("shank_diameter_mm")
                    .and_then(Value::as_f64)
                    .filter(|&v| v > 0.0)
                    .unwrap_or(dia);
                let holder_dia = holder_dia_for_shank(shank).max(dia + 12.0);
                // Prefer shortest sufficient reach class and largest fitting diameter (stiffest cut).
                let ratio_rank = if !is_long_neck && reach <= dia * 3.0 {
                    "01_std"
                } else if !is_long_neck {
                    "02_long"
                } else if reach <= dia * 3.5 {
                    "03_ln3d"
                } else if reach <= dia * 4.5 {
                    "04_ln4d"
                } else if reach <= dia * 5.5 {
                    "05_ln5d"
                } else if reach <= dia * 6.5 {
                    "06_ln6d"
                } else if reach <= dia * 8.5 {
                    "07_ln8d"
                } else {
                    "08_ln10d"
                };
                let inv_dia = ((100.0 - dia).clamp(0.0, 99.9) * 10.0).round() as i64;
                let sort_id = format!("cat_{ratio_rank}_{inv_dia:04}_{raw_id}");
                let asm_id = format!("CAT-{raw_id}");
                let mut entry = json!({
                    "id": sort_id,
                    "assembly_id": asm_id,
                    "catalogue_id": raw_id,
                    "cutter_tool_item_id": format!("cid-cat-{raw_id}"),
                    "name": order_code,
                    "category": "end_mill",
                    "tool_type": "flat_endmill",
                    "end_type": "Flat",
                    "diameter_mm": dia,
                    "flute_length_mm": flute,
                    "flute_mm": flute,
                    "reach_mm": reach,
                    "usable_length_mm": reach,
                    "flutes": flutes,
                    "num_flutes": flutes,
                    "tool_material": "coated_carbide",
                    "comp_mode": "wear",
                    "shank_diameter_mm": shank,
                    "holder_diameter_mm": holder_dia,
                    "measured_length_mm": reach + 35.0,
                    "center_cutting": true,
                    "source": "catalogue",
                    "owned": false,
                    "tier": 2,
                    "price_inr": price,
                    "pack_qty": 1,
                });
                if let Some(nd) = params.get("neck_diameter_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) {
                    entry["neck_diameter_mm"] = json!(nd);
                    entry["neck_length_mm"] = json!(reach);
                }
                out.push(entry);
            }
            "ball_end_mill" => {
                let Some(dia) = params.get("diameter_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let Some(flute) = params.get("length_of_cut_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) else {
                    continue;
                };
                let reach = params
                    .get("reach_mm")
                    .and_then(Value::as_f64)
                    .filter(|&v| v > 0.0)
                    .unwrap_or(flute)
                    .max(flute);
                let shank = params
                    .get("shank_diameter_mm")
                    .and_then(Value::as_f64)
                    .filter(|&v| v > 0.0)
                    .unwrap_or(dia);
                let flutes = params.get("flutes").and_then(Value::as_i64).unwrap_or(2);
                let holder_dia = holder_dia_for_shank(shank).max(dia + 12.0);
                let rank = if reach <= dia * 2.5 { "01_std" } else if reach <= dia * 4.5 { "02_ln4d" } else { "03_ln6d" };
                let sort_id = format!("cat_ball_{rank}_{raw_id}");
                let asm_id = format!("CAT-{raw_id}");
                let mut entry = json!({
                    "id": sort_id,
                    "assembly_id": asm_id,
                    "catalogue_id": raw_id,
                    "cutter_tool_item_id": format!("cid-cat-{raw_id}"),
                    "name": order_code,
                    "category": "ball_end_mill",
                    "tool_type": "ball_endmill",
                    "end_type": "Ball",
                    "diameter_mm": dia,
                    "corner_radius_mm": dia * 0.5,
                    "flute_length_mm": flute,
                    "flute_mm": flute,
                    "reach_mm": reach,
                    "usable_length_mm": reach,
                    "flutes": flutes,
                    "num_flutes": flutes,
                    "tool_material": "coated_carbide",
                    "shank_diameter_mm": shank,
                    "holder_diameter_mm": holder_dia,
                    "measured_length_mm": reach + 35.0,
                    "center_cutting": true,
                    "source": "catalogue",
                    "owned": false,
                    "tier": 2,
                    "price_inr": price,
                    "pack_qty": 1,
                });
                if let Some(nd) = params.get("neck_diameter_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) {
                    entry["neck_diameter_mm"] = json!(nd);
                    entry["neck_length_mm"] = json!(reach);
                }
                out.push(entry);
            }
            _ => {}
        }
    }

    out
}

fn merge_json_object(base: &mut Value, overlay: &Value) {
    if let (Some(dst), Some(src)) = (base.as_object_mut(), overlay.as_object()) {
        for (k, v) in src {
            if v.is_object() && dst.get(k).is_some_and(Value::is_object) {
                if let Some(existing) = dst.get_mut(k) {
                    merge_json_object(existing, v);
                }
            } else {
                dst.insert(k.clone(), v.clone());
            }
        }
    }
}

/// Build a complete 3-axis VMC setup, merging any caller machine/controller/tooling overrides.
pub fn build_milling_setup(overrides: &PresetOverrides<'_>) -> MillingMachineSetup {
    let material_family = overrides
        .material_family
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("aluminum")
        .to_string();
    let material_grade = overrides
        .material_grade
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or(match material_family.to_ascii_lowercase().as_str() {
            "steel" | "mild_steel" | "mild steel" => "EN8",
            "stainless" | "stainless_steel" => "SS304",
            "brass" => "C36000",
            _ => "AL6061-T6",
        })
        .to_string();

    let controller = overrides
        .controller
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            overrides
                .machine_profile
                .and_then(|m| m.get("nc_dialect").or_else(|| m.get("controller")))
                .and_then(Value::as_str)
        })
        .unwrap_or("mitsubishi_m80")
        .to_string();

    let mut machine = json!({
        "id": "vmc-default-1",
        "code": "VMC-01",
        "name": "BT40 3-Axis VMC",
        "nc_dialect": controller,
        "controller": controller,
        "spindle_interface": "BT40",
        "tool_changer": "arm",
        "tool_magazine_capacity": 24,
        "maximum_spindle_speed_rpm": 12000.0,
        "rapid_rate_mm_min": 24000.0,
        "tool_change_seconds": 6.0,
        "spindle_power_kw": 11.0,
        "max_cutting_feed_mm_min": 8000.0,
        "rigid_tapping": "normal",
        "travels": { "x": 800.0, "y": 500.0, "z": 500.0 },
        "table": { "length_mm": 900.0, "width_mm": 500.0 },
        "max_workpiece_height_mm": 400.0,
        "max_workpiece_weight_kg": 500.0,
        "stylus_reach_mm": 100.0,
    });
    if let Some(ov) = overrides.machine_profile {
        merge_json_object(&mut machine, ov);
        machine["nc_dialect"] = json!(controller);
        machine["controller"] = json!(controller);
    }

    let raw_tools: Vec<Value> = match overrides.tools {
        Some(list) if !list.is_empty() => list.to_vec(),
        _ => default_milling_tools(),
    };

    let mut snapshot_tools = Vec::with_capacity(raw_tools.len());
    let mut cutters = Vec::with_capacity(raw_tools.len());
    let mut mounts = Map::new();
    let mut store_assemblies = Vec::with_capacity(raw_tools.len());
    let mut store_cutters = Vec::with_capacity(raw_tools.len());
    let mut mag_tools = Vec::with_capacity(raw_tools.len());
    let mut tool_dias = BTreeMap::new();

    for (idx, raw) in raw_tools.iter().enumerate() {
        let pocket = raw
            .get("pocket")
            .or_else(|| raw.get("tool_number"))
            .and_then(Value::as_u64)
            .map(|n| n as usize)
            .unwrap_or(idx + 1);
        let asm_id = raw
            .get("assembly_id")
            .or_else(|| raw.get("id"))
            .and_then(Value::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| format!("T{pocket:02}"));
        let name = raw
            .get("name")
            .and_then(Value::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| asm_id.clone());
        let raw_category = raw
            .get("category")
            .or_else(|| raw.get("tool_type"))
            .and_then(Value::as_str)
            .unwrap_or("end_mill");
        let category = match raw_category.to_ascii_lowercase().as_str() {
            "flat_endmill" | "flat_end_mill" | "endmill" | "square_end_mill" => "end_mill",
            "drill" | "twist_drill" | "carbide_drill" | "hss_drill" => "drill_bit",
            "bull_nose" | "bull_nose_end_mill" => "corner_radius_end_mill",
            "ball_endmill" | "ball_nose" | "ball_nose_end_mill" => "ball_end_mill",
            "chamfer" => "chamfer_mill",
            "corner_round" => "corner_rounding_mill",
            "face" | "shell_mill" => "face_mill",
            "spot" => "spot_drill",
            other => other,
        }
        .to_string();
        let dia = raw
            .get("diameter_mm")
            .and_then(Value::as_f64)
            .unwrap_or(10.0);
        let flute = raw
            .get("flute_length_mm")
            .or_else(|| raw.get("flute_mm"))
            .or_else(|| raw.get("flute_len_mm"))
            .or_else(|| raw.get("flute_len"))
            .or_else(|| raw.get("length_of_cut_mm"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
            .unwrap_or((dia * 2.5).max(10.0));
        let reach = raw
            .get("reach_mm")
            .or_else(|| raw.get("usable_length_mm"))
            .or_else(|| raw.get("reach"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
            .unwrap_or((flute + 15.0).max(30.0));
        let flutes = raw
            .get("flutes")
            .or_else(|| raw.get("num_flutes"))
            .and_then(Value::as_i64)
            .unwrap_or(3);
        let tool_number = raw
            .get("tool_number")
            .and_then(Value::as_u64)
            .map(|n| n as usize)
            .unwrap_or(pocket);
        let length_offset = raw
            .get("length_offset_number")
            .and_then(Value::as_u64)
            .map(|n| n as usize)
            .unwrap_or(tool_number);
        let diameter_offset = raw
            .get("diameter_offset_number")
            .and_then(Value::as_u64)
            .map(|n| n as usize)
            .unwrap_or(tool_number);
        let cutter_id = raw
            .get("cutter_tool_item_id")
            .and_then(Value::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| format!("cid-{asm_id}"));

        tool_dias.insert(tool_number, dia);

        let shank_dia = raw
            .get("shank_diameter_mm")
            .or_else(|| raw.get("shank_dia_mm"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
            .unwrap_or_else(|| dia.min(20.0));
        let holder_dia = raw
            .get("holder_diameter_mm")
            .or_else(|| raw.get("holder_dia_mm"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
            .unwrap_or_else(|| (shank_dia + 22.0).max(32.0));
        let center_cutting = raw
            .get("center_cutting")
            .and_then(Value::as_bool)
            .unwrap_or_else(|| category != "face_mill");
        let tool_material = raw
            .get("tool_material")
            .or_else(|| raw.get("material"))
            .and_then(Value::as_str)
            .unwrap_or(if category == "face_mill" {
                "indexable_carbide"
            } else {
                "carbide"
            });

        let mut entry = json!({
            "id": cutter_id,
            "assembly_id": asm_id,
            "cutter_tool_item_id": cutter_id,
            "name": name,
            "category": category,
            "tool_type": category,
            "diameter_mm": dia,
            "flute_length_mm": flute,
            "flute_mm": flute,
            "reach_mm": reach,
            "usable_length_mm": reach,
            "flutes": flutes,
            "num_flutes": flutes,
            "tool_material": tool_material,
            "source": "owned",
            "owned": true,
            "pocket": pocket,
            "tool_number": tool_number,
            "length_offset_number": length_offset,
            "diameter_offset_number": diameter_offset,
            "measured_length_mm": reach + 35.0,
            "shank_diameter_mm": shank_dia,
            "holder_diameter_mm": holder_dia,
            "center_cutting": center_cutting,
        });
        if let Some(p) = raw
            .get("pitch_mm")
            .or_else(|| raw.get("thread_pitch_mm"))
            .and_then(Value::as_f64)
        {
            entry["pitch_mm"] = json!(p);
            entry["thread_pitch_mm"] = json!(p);
        }
        if let Some(ang) = raw
            .get("angle_deg")
            .or_else(|| raw.get("tip_angle_deg"))
            .or_else(|| raw.get("point_angle_deg"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
        {
            entry["angle_deg"] = json!(ang);
            entry["tip_angle_deg"] = json!(ang);
        }
        if let Some(dr) = raw.get("depth_ref").and_then(Value::as_str) {
            entry["depth_ref"] = json!(dr);
        }
        if let Some(cm) = raw.get("comp_mode").and_then(Value::as_str) {
            entry["comp_mode"] = json!(cm);
        }
        if let Some(mso) = raw
            .get("max_step_over_pct")
            .or_else(|| raw.get("max_step_over"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
        {
            entry["max_step_over_pct"] = json!(mso);
        }
        if let Some(tr) = raw
            .get("tip_rad_mm")
            .or_else(|| raw.get("tip_radius_mm"))
            .and_then(Value::as_f64)
            .filter(|&v| v >= 0.0)
        {
            entry["tip_rad_mm"] = json!(tr);
        }
        if let Some(nd) = raw
            .get("neck_diameter_mm")
            .or_else(|| raw.get("neck_dia_mm"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
        {
            entry["neck_diameter_mm"] = json!(nd);
        }
        if let Some(nl) = raw
            .get("neck_length_mm")
            .or_else(|| raw.get("neck_len_mm"))
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
        {
            entry["neck_length_mm"] = json!(nl);
        }

        snapshot_tools.push(entry.clone());
        cutters.push(entry);
        mounts.insert(
            asm_id.clone(),
            json!({
                "assembly_id": asm_id,
                "pocket": pocket,
                "tool_number": tool_number,
                "length_offset_number": length_offset,
                "measured_length_mm": reach + 35.0,
            }),
        );
        store_assemblies.push(json!({
            "assembly_id": asm_id,
            "cutter_id": cutter_id,
            "name": name,
            "pocket": pocket,
        }));
        store_cutters.push(json!({
            "id": cutter_id,
            "name": name,
            "diameter_mm": dia,
        }));
        mag_tools.push(json!({
            "assembly_id": asm_id,
            "name": name,
            "pocket": pocket,
            "tool_number": tool_number,
            "length_offset_number": length_offset,
            "diameter_offset_number": diameter_offset,
            "action": "keep",
        }));
    }

    // When `strict_owned_tools` is false (default), append our Tier-2 standard VMC catalog
    // (`d2cnc-toolcat`: indexable U-drills Ø13–40 mm, DIN 338/340/1869 drills, DIN 6537 solid
    // carbide drills, and long-neck relieved-neck flat/ball end mills). Tier-1 owned shop tools
    // always take precedence; catalog cutters are pulled only when the owned crib cannot reach.
    if !overrides.strict_owned_tools {
        for cat_entry in standard_vmc_catalog_tools(&material_family) {
            snapshot_tools.push(cat_entry.clone());
            cutters.push(cat_entry);
        }
    }

    let tool_snapshot = json!({
        "tools": snapshot_tools,
        "machine": machine,
    });
    let travels = machine
        .get("travels")
        .cloned()
        .unwrap_or_else(|| json!({ "x": 800.0, "y": 500.0, "z": 500.0 }));

    let (placement, workholding) =
        build_milling_placement_and_workholding(&machine, overrides.workholding);
    let mut safety = json!({
        "optional_stop": overrides.optional_stop,
    });
    if let Some(wh) = overrides.workholding {
        if let Some(mdz) = wh
            .get("max_drill_tip_z_mm")
            .or_else(|| wh.get("max_drill_tip_z"))
            .and_then(Value::as_f64)
        {
            safety["max_drill_tip_z_mm"] = json!(mdz);
        }
    }

    let state = json!({
        "values": machine,
        "machine_values": machine,
        "material_family": material_family,
        "material_grade": material_grade,
        "travels": travels,
        "mounts": Value::Object(mounts),
        "safety": safety,
        "magazine": {
            "tools": mag_tools,
            "unload": [],
            "conditions": []
        },
        "store": {
            "assemblies": store_assemblies,
            "cutters": store_cutters,
            "reserved": [],
            "planned": []
        },
        "placement": placement,
        "workholding": workholding,
        "parts": [
            {
                "material_family": material_family,
                "material_grade": material_grade,
                "values": {
                    "snapshot": tool_snapshot
                }
            }
        ]
    });

    let cutting = cutting_data_for_material(&material_family);

    MillingMachineSetup {
        machine,
        tool_snapshot,
        cutters,
        cutting,
        state,
        tool_diameters: tool_dias,
        material_family,
        material_grade,
        controller,
        stock_override: overrides.stock_override.cloned(),
        stock_allowance_mm: overrides.stock_allowance_mm,
        strict_owned_tools: overrides.strict_owned_tools,
    }
}

fn machine_num(val: &Value, path: &[&str]) -> Option<f64> {
    let mut cur = val;
    for key in path {
        cur = cur.get(*key)?;
    }
    if let Some(obj) = cur.as_object() {
        cur = obj.get("value")?;
    }
    cur.as_f64().filter(|v| v.is_finite() && *v > 0.0)
}

fn default_shop_table_layout(machine: &Value) -> Value {
    let travel_x = machine_num(machine, &["travels", "x"]).unwrap_or(800.0);
    let travel_y = machine_num(machine, &["travels", "y"]).unwrap_or(500.0);
    let table_len = machine_num(machine, &["table", "length_mm"])
        .or_else(|| machine_num(machine, &["table_size", "length"]))
        .unwrap_or_else(|| travel_x.max(900.0))
        .max(travel_x);
    let table_wid = machine_num(machine, &["table", "width_mm"])
        .or_else(|| machine_num(machine, &["table_size", "width"]))
        .unwrap_or_else(|| travel_y.max(500.0))
        .max(travel_y);
    let slot_width = machine_num(machine, &["t_slots", "width"]).unwrap_or(18.0);
    let overhang = machine_num(machine, &["max_overhang"]).unwrap_or(0.0);

    // If the caller explicitly configured `t_slots` on `machine_profile`, honor it via `table_layout`.
    if machine.get("t_slots").is_some_and(Value::is_object) {
        let mut normalized = machine.clone();
        if let Some(m) = normalized.as_object_mut() {
            m.entry("table_size".to_string()).or_insert_with(|| {
                json!({ "length": table_len, "width": table_wid })
            });
            m.entry("travels".to_string()).or_insert_with(|| {
                json!({ "x": travel_x, "y": travel_y })
            });
        }
        if let Ok(Some(layout)) = d2cnc_milling_cam::milling_placement::table_layout(&normalized) {
            return layout;
        }
    }

    // Standard VMC table T-slot layout: odd count centered on Y = table_wid / 2 at 100 mm pitch
    // (e.g. 500 mm wide table -> 5 T-slots at [50, 150, 250, 350, 450] mm) so both a centered
    // machine vise and front/back/end strap clamps reach T-slots cleanly.
    let pitch = 100.0;
    let half_slots = (((table_wid * 0.5) - 40.0) / pitch).floor().max(0.0) as i64;
    let count = (2 * half_slots + 1).max(1);
    let first = ((table_wid - (count - 1) as f64 * pitch) * 0.5).max(0.0);
    let slots: Vec<f64> = (0..count)
        .map(|i| ((first + i as f64 * pitch) * 1000.0).round() / 1000.0)
        .collect();
    let origin_x = ((table_len - travel_x) * 0.5 * 10.0).round() / 10.0;
    let origin_y = ((table_wid - travel_y) * 0.5 * 10.0).round() / 10.0;

    json!({
        "length": table_len,
        "width": table_wid,
        "slot_width": slot_width,
        "slots": slots,
        "reach": [origin_x, origin_x + travel_x, origin_y, origin_y + travel_y],
        "overhang": overhang,
        "assumed": []
    })
}

fn has_explicit_manual_clearnc_geometry(wh: &Map<String, Value>) -> bool {
    const MANUAL_ARRAY_KEYS: [&str; 9] = [
        "clamps",
        "first_clamps",
        "second_clamps",
        "stages",
        "supports",
        "studs",
        "risers",
        "dowels",
        "parallels",
    ];
    MANUAL_ARRAY_KEYS
        .iter()
        .any(|k| wh.get(*k).is_some_and(Value::is_array))
}

fn build_default_shop_placement(machine: &Value, wh_opt: Option<&Map<String, Value>>) -> Value {
    let layout = default_shop_table_layout(machine);
    let table_len = layout["length"].as_f64().unwrap_or(900.0);
    let table_wid = layout["width"].as_f64().unwrap_or(500.0);
    let slot_width = layout["slot_width"].as_f64().unwrap_or(18.0);

    let wh_type = wh_opt
        .and_then(|wh| {
            wh.get("type")
                .or_else(|| wh.get("method"))
                .or_else(|| wh.get("kind"))
                .and_then(Value::as_str)
        })
        .unwrap_or("auto")
        .to_ascii_lowercase();
    let force_strap_clamps = wh_type.contains("clamp") || wh_type.contains("strap");

    let vise_sub = wh_opt.and_then(|wh| wh.get("vise")).and_then(Value::as_object);
    let jaw_width_mm = wh_opt
        .and_then(|wh| {
            wh.get("jaw_width_mm")
                .or_else(|| wh.get("vise_jaw_width_mm"))
                .and_then(Value::as_f64)
        })
        .or_else(|| {
            vise_sub
                .and_then(|v| v.get("jaw_width_mm").or_else(|| v.get("jaw_width")))
                .and_then(Value::as_f64)
        })
        .filter(|&v| v > 0.0)
        .unwrap_or(150.0);
    let max_opening_mm = wh_opt
        .and_then(|wh| {
            wh.get("max_opening_mm")
                .or_else(|| wh.get("vise_max_opening_mm"))
                .and_then(Value::as_f64)
        })
        .or_else(|| {
            vise_sub
                .and_then(|v| v.get("max_opening_mm").or_else(|| v.get("opening")))
                .and_then(Value::as_f64)
        })
        .filter(|&v| v > 0.0)
        .unwrap_or(200.0);
    let jaw_height_mm = wh_opt
        .and_then(|wh| wh.get("jaw_height_mm").and_then(Value::as_f64))
        .or_else(|| {
            vise_sub
                .and_then(|v| v.get("jaw_height_mm").or_else(|| v.get("jaw_height")))
                .and_then(Value::as_f64)
        })
        .filter(|&v| v > 0.0)
        .unwrap_or(45.0);
    let grip_mm = wh_opt
        .and_then(|wh| {
            wh.get("jaw_grip_height_mm")
                .or_else(|| wh.get("grip_mm"))
                .and_then(Value::as_f64)
        })
        .or_else(|| vise_sub.and_then(|v| v.get("grip_mm")).and_then(Value::as_f64))
        .filter(|&v| v > 0.0);
    let parallels_mm = wh_opt
        .and_then(|wh| {
            wh.get("parallels_height_mm")
                .or_else(|| wh.get("parallels_mm"))
                .and_then(Value::as_f64)
        })
        .filter(|&v| v > 0.0);
    let clamp_clearance_mm = wh_opt
        .and_then(|wh| wh.get("clamp_clearance_mm").and_then(Value::as_f64))
        .filter(|&v| v > 0.0);

    let mut shop_items: Vec<Value> = Vec::new();
    if !force_strap_clamps {
        let body_len = (max_opening_mm + 180.0).min(table_wid);
        let body_wid = (jaw_width_mm + 30.0).min(table_len);
        shop_items.push(json!({
            "id": "default-shop-vise-150",
            "name": format!("{}mm Machine Vise ({}mm opening)", jaw_width_mm as i64, max_opening_mm as i64),
            "category": "machine_vise",
            "status": "available",
            "quantity": 1,
            "specs": {
                "jaw_width_mm": jaw_width_mm,
                "max_opening_mm": max_opening_mm,
                "jaw_height_mm": jaw_height_mm,
                "height_mm": 135.0,
                "body_length_mm": body_len,
                "body_width_mm": body_wid,
                "jaw_type": "Smooth",
                "fixed_jaw": "back",
                "clamp_force_kn": 25.0
            }
        }));
    }

    // Standard shop M16/M12 strap-clamp kit (12 straps across 200 mm and 150 mm lengths)
    // so 1-stage and 2-stage strap clamping work cleanly on any part exceeding vise limits.
    shop_items.push(json!({
        "id": "default-shop-strap-kit",
        "name": "58-piece Step Clamp Kit (M16, 18 mm T-slot)",
        "category": "clamp",
        "status": "available",
        "quantity": 1,
        "specs": {
            "clamp_type": "Step clamp kit",
            "slot_width_mm": slot_width,
            "strap_count": 12,
            "strap_length_mm": 200.0,
            "strap_width_mm": 32.0,
            "strap_sizes": "6x200x32, 6x150x32",
            "capacity_mm": 150.0,
            "stud_thread": "M16",
            "strap_force_kn": 15.0,
            "strap_thickness_mm": 20.0,
            "nut_height_mm": 18.0,
            "washer_diameter_mm": 30.0,
            "stud_diameter_mm": 16.0,
            "stud_projection_mm": 15.0
        }
    }));

    // Standard matched parallel pairs (or caller's explicit parallel height).
    let parallel_heights: Vec<f64> = match parallels_mm {
        Some(h) => vec![h],
        None => vec![15.0, 20.0, 25.0, 30.0, 35.0, 40.0],
    };
    for h in parallel_heights {
        shop_items.push(json!({
            "id": format!("default-parallels-{}mm", h as i64),
            "name": format!("{} mm Matched Parallels", h),
            "category": "parallels",
            "status": "available",
            "quantity": 1,
            "specs": {
                "height_mm": h,
                "pair_tolerance_mm": 0.01
            }
        }));
    }

    let kit = d2cnc_milling_cam::milling_placement::holding_kit(&shop_items, Some(slot_width))
        .unwrap_or_else(|_| json!({"vises": [], "straps": Value::Null}));
    let mut rates = Map::new();
    if let Some(g) = grip_mm {
        rates.insert("vise_grip_mm".to_string(), json!(g));
    }
    if let Some(c) = clamp_clearance_mm {
        rates.insert("clamp_clearance_mm".to_string(), json!(c));
    }
    let values = d2cnc_milling_cam::milling_placement::placement_values(&Value::Object(rates))
        .unwrap_or_else(|_| json!({}));

    json!({
        "layout": layout,
        "kit": kit,
        "values": values,
        "assumed": [],
        "jaw_tools": Value::Null
    })
}

fn build_milling_placement_and_workholding(
    machine: &Value,
    workholding: Option<&Value>,
) -> (Value, Value) {
    let Some(wh) = workholding.and_then(Value::as_object) else {
        // Default realistic shop kit: 150 mm vise (200 mm max opening) + M16 strap-clamp kit + parallels.
        return (build_default_shop_placement(machine, None), Value::Null);
    };
    // If the caller supplied a complete factory `milling_placement::placement_inputs` object
    // (`kit`, `layout`, `values`), forward it directly.
    if wh.contains_key("kit") && wh.contains_key("layout") && wh.contains_key("values") {
        return (Value::Object(wh.clone()), Value::Object(wh.clone()));
    }

    let wh_type = wh
        .get("type")
        .or_else(|| wh.get("method"))
        .or_else(|| wh.get("kind"))
        .and_then(Value::as_str)
        .unwrap_or("hard_vise")
        .to_ascii_lowercase();
    let method = if wh_type.contains("clamp") || wh_type.contains("strap") {
        "strap_clamps"
    } else if wh_type.contains("fixture") {
        "fixture"
    } else {
        "vise"
    };
    let soft_jaws = wh_type.contains("soft")
        || wh.get("soft_jaws").and_then(Value::as_bool).unwrap_or(false);
    let grip_mm = wh
        .get("jaw_grip_height_mm")
        .or_else(|| wh.get("grip_mm"))
        .and_then(Value::as_f64)
        .filter(|&v| v > 0.0);
    let parallels_mm = wh
        .get("parallels_height_mm")
        .or_else(|| wh.get("parallels_mm"))
        .and_then(Value::as_f64)
        .filter(|&v| v >= 0.0);
    let jaw_width_mm = wh
        .get("jaw_width_mm")
        .or_else(|| wh.get("vise_jaw_width_mm"))
        .and_then(Value::as_f64)
        .filter(|&v| v > 0.0)
        .unwrap_or(150.0);
    let max_opening_mm = wh
        .get("max_opening_mm")
        .or_else(|| wh.get("vise_max_opening_mm"))
        .and_then(Value::as_f64)
        .filter(|&v| v > 0.0)
        .unwrap_or(200.0);

    // When the caller explicitly provides manual ClearNC clamp/stage/support/stud geometry or a
    // custom fixture plate, keep `state["placement"] = Null` so `state["workholding"]` is honored
    // verbatim without `job_placements` replacing it. Otherwise build the realistic shop placement
    // kit incorporating all caller vise/clamp/parallel overrides.
    let full_placement = if method == "fixture" || has_explicit_manual_clearnc_geometry(wh) {
        Value::Null
    } else {
        build_default_shop_placement(machine, Some(wh))
    };

    let mut obj = wh.clone();
    obj.insert("method".to_string(), json!(method));
    obj.insert("soft_jaws".to_string(), json!(soft_jaws));
    if let Some(g) = grip_mm {
        obj.insert("grip_mm".to_string(), json!(g));
    }
    if let Some(p) = parallels_mm {
        obj.insert("parallels_mm".to_string(), json!(p));
    }
    if method == "vise" || obj.get("vise").is_some_and(Value::is_object) {
        let mut vise = obj
            .get("vise")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        vise.entry("jaw_width_mm".to_string())
            .or_insert_with(|| json!(jaw_width_mm));
        vise.entry("max_opening_mm".to_string())
            .or_insert_with(|| json!(max_opening_mm));
        if let Some(jh) = wh
            .get("jaw_height_mm")
            .and_then(Value::as_f64)
            .filter(|&v| v > 0.0)
        {
            vise.entry("jaw_height_mm".to_string())
                .or_insert_with(|| json!(jh));
        }
        if let Some(g) = grip_mm {
            vise.insert("grip_mm".to_string(), json!(g));
        }
        obj.insert("vise".to_string(), Value::Object(vise));
    }
    if let Some(clamps) = wh.get("clamps").filter(|v| v.is_array()) {
        obj.insert("clamps".to_string(), clamps.clone());
    }
    if let Some(cz) = wh.get("clamp_clearance_z_mm").and_then(Value::as_f64) {
        obj.insert("clamp_clearance_z_mm".to_string(), json!(cz));
    }
    (full_placement, Value::Object(obj))
}

/// Build a canonical `d2o-lathe-engine` v1 request map from caller overrides.
pub fn build_lathe_request(overrides: &PresetOverrides<'_>) -> JsonMap<String, Value> {
    let material_family = overrides
        .material_family
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("steel");
    let material_grade = overrides
        .material_grade
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or(match material_family.to_ascii_lowercase().as_str() {
            "aluminum" | "aluminium" => "AL6061-T6",
            "stainless" | "stainless_steel" => "SS304",
            "brass" => "C36000",
            _ => "EN8",
        });
    let material_name = match material_family.to_ascii_lowercase().as_str() {
        "aluminum" | "aluminium" => "aluminum",
        "stainless" | "stainless_steel" => "stainless_steel",
        "brass" => "brass",
        _ => "mild_steel",
    };
    let grade_upper = material_grade.to_ascii_uppercase();
    let fam_lower = material_family.to_ascii_lowercase();
    let material_iso_group = if grade_upper.starts_with("SS")
        || grade_upper.contains("304")
        || grade_upper.contains("316")
        || fam_lower == "stainless"
        || fam_lower == "stainless_steel"
    {
        "M"
    } else if grade_upper.starts_with("AL")
        || grade_upper.starts_with("6061")
        || grade_upper.starts_with("7075")
        || grade_upper.starts_with("C360")
        || matches!(
            fam_lower.as_str(),
            "aluminum" | "aluminium" | "brass" | "copper" | "bronze"
        )
    {
        "N"
    } else if fam_lower == "cast_iron" {
        "K"
    } else if matches!(fam_lower.as_str(), "plastic" | "polymer") {
        "O"
    } else {
        "P"
    };

    let controller = overrides
        .controller
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("syntec_22ta");
    let nc_dialect = if controller.eq_ignore_ascii_case("syntec_22ta") {
        "syntec_22ta_lathe"
    } else {
        controller
    };

    let mut req = json!({
        "routing": {
            "family": "turn_mill"
        },
        "material": {
            "family": material_family,
            "grade": material_grade,
            "name": material_name,
            "iso_group": material_iso_group
        },
        "machine": {
            "controller": controller,
            "nc_dialect": nc_dialect,
            "max_spindle_rpm": 3500,
            "turret": {
                "stations": 12,
                "insert_change_s": 120.0
            },
            "chuck": {
                "clamp_force_kn": 35.0,
                "min_grip_length_mm": 10.0,
                "jaw_count": 3,
                "reclamp_s": 45.0,
                "work_zero_s": 30.0,
                "jaw_sets": ["hard", "soft"],
                "soft_jaw_blank": {
                    "height_mm": 40.0,
                    "length_mm": 80.0,
                    "material": "mild_steel"
                },
                "grip_ranges": [
                    { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                    { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                    { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                ]
            },
            "tailstock": {
                "present": true,
                "max_slenderness_chuck_only": 3.5,
                "max_slenderness_with_tailstock": 15.0,
                "centre_body_diameter_mm": 40.0,
                "centre_point_length_mm": 28.0,
                "tailstock_stop_s": 30.0,
                "centre_type": "live"
            }
        },
        "options": {
            "plan_only": false,
            "optimize": { "enabled": false },
            "procurable_tools": true,
            "standard_thread_profiles": true
        }
    });

    if let Some(mp) = overrides.machine_profile {
        if let Some(dst) = req.get_mut("machine") {
            merge_json_object(dst, mp);
            if let Some(rpm) = mp.get("maximum_spindle_speed_rpm").and_then(Value::as_f64) {
                if rpm > 0.0 {
                    dst["max_spindle_rpm"] = json!(rpm);
                }
            }
            dst["controller"] = json!(controller);
            dst["nc_dialect"] = json!(nc_dialect);
        }
    }
    if let Some(tools) = overrides.tools {
        if !tools.is_empty() {
            // Keep top-level `tools` for legacy callers AND align with `tooling.turret`
            // (consumed by `clearnc_adapter::adapt_lathe_tooling`) as well as
            // `tooling.stations` / `tooling.spares` / `tooling.inventory.tools` (consumed by
            // `d2cnc_lathe_cam::v1_engine`).
            req["tools"] = Value::Array(tools.to_vec());

            let mut max_seen_station: i64 = 0;
            for item in tools {
                if let Some(st) = item
                    .get("station")
                    .or_else(|| item.get("turret_station"))
                    .or_else(|| item.get("pocket"))
                    .or_else(|| item.get("tool_number"))
                    .and_then(Value::as_i64)
                    .filter(|&s| s > 0)
                {
                    max_seen_station = max_seen_station.max(st);
                }
            }
            let configured_turret_stations = req
                .get("machine")
                .and_then(|m| m.get("turret"))
                .and_then(|t| t.get("stations"))
                .and_then(Value::as_i64)
                .filter(|&n| n > 0)
                .unwrap_or(12);
            let max_turret_stations = configured_turret_stations.max(12).max(max_seen_station);
            if let Some(m) = req.get_mut("machine").and_then(Value::as_object_mut) {
                let turret = m
                    .entry("turret".to_string())
                    .or_insert_with(|| json!({}));
                if let Some(tobj) = turret.as_object_mut() {
                    tobj.insert("stations".to_string(), json!(max_turret_stations));
                }
            }

            let mut turret_entries: Vec<Value> = Vec::with_capacity(tools.len());
            let mut station_entries: Vec<Value> = Vec::new();
            let mut spare_entries: Vec<Value> = Vec::new();
            let mut inventory_tools: Vec<Value> = Vec::new();
            let mut seen_stations = std::collections::HashSet::new();
            let mut stations_valid = true;

            for item in tools {
                let mut normalized = item.clone();
                if let Some(obj) = normalized.as_object_mut() {
                    let station_opt = obj
                        .get("station")
                        .or_else(|| obj.get("turret_station"))
                        .or_else(|| obj.get("pocket"))
                        .or_else(|| obj.get("tool_number"))
                        .and_then(Value::as_i64)
                        .filter(|&s| s > 0);
                    if let Some(st) = station_opt {
                        obj.entry("station".to_string()).or_insert_with(|| json!(st));
                        if st <= max_turret_stations && seen_stations.insert(st) {
                            if obj.get("assembly_id").and_then(Value::as_str).is_some()
                                || obj.get("tool_key").and_then(Value::as_str).is_some()
                            {
                                station_entries.push(Value::Object(obj.clone()));
                            }
                        } else {
                            stations_valid = false;
                        }
                    } else if obj.get("item_id").and_then(Value::as_str).is_some()
                        && obj.get("quantity").and_then(Value::as_i64).is_some()
                    {
                        inventory_tools.push(Value::Object(obj.clone()));
                    } else if obj.get("assembly_id").and_then(Value::as_str).is_some()
                        || obj.get("tool_key").and_then(Value::as_str).is_some()
                    {
                        spare_entries.push(Value::Object(obj.clone()));
                    }
                }
                turret_entries.push(normalized);
            }

            let mut tooling_obj = req
                .get("tooling")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            tooling_obj.insert("turret".to_string(), Value::Array(turret_entries));
            if stations_valid && !station_entries.is_empty() {
                tooling_obj.insert("stations".to_string(), Value::Array(station_entries));
            }
            if !spare_entries.is_empty() {
                tooling_obj.insert("spares".to_string(), Value::Array(spare_entries));
            }
            if !inventory_tools.is_empty() {
                let mut inv = tooling_obj
                    .get("inventory")
                    .and_then(Value::as_object)
                    .cloned()
                    .unwrap_or_default();
                inv.insert("tools".to_string(), Value::Array(inventory_tools));
                tooling_obj.insert("inventory".to_string(), Value::Object(inv));
            }
            req["tooling"] = Value::Object(tooling_obj);
        }
    }
    if let Some(stock) = overrides.stock_override {
        req["stock"] = stock.clone();
    }
    if let Some(wh) = overrides.workholding.and_then(Value::as_object) {
        if let Some(chuck) = req.get_mut("machine").and_then(|m| m.get_mut("chuck")) {
            if let Some(min_grip) = wh.get("min_grip_mm").and_then(Value::as_f64).filter(|&v| v > 0.0) {
                chuck["min_grip_length_mm"] = json!(min_grip);
            }
            if let Some(ct) = wh.get("chuck_type").and_then(Value::as_str) {
                if ct == "soft_jaws" {
                    chuck["jaw_sets"] = json!(["soft", "hard"]);
                } else if ct == "hard_jaws" {
                    chuck["jaw_sets"] = json!(["hard", "soft"]);
                }
            }
            if let (Some(min_d), Some(max_d)) = (
                wh.get("min_dia_mm").and_then(Value::as_f64).filter(|&v| v > 0.0),
                wh.get("max_dia_mm").and_then(Value::as_f64).filter(|&v| v > 0.0),
            ) {
                chuck["grip_ranges"] = json!([
                    { "kind": "hard", "min_diameter_mm": min_d, "max_diameter_mm": max_d },
                    { "kind": "soft_s", "min_diameter_mm": min_d, "max_diameter_mm": (max_d * 0.5).max(min_d) },
                    { "kind": "soft_l", "min_diameter_mm": (max_d * 0.3).max(min_d), "max_diameter_mm": max_d }
                ]);
            }
        }
        if let Some(ts) = req.get_mut("machine").and_then(|m| m.get_mut("tailstock")) {
            if let Some(en) = wh.get("tailstock_enabled").and_then(Value::as_bool) {
                ts["present"] = json!(en);
            }
            if let Some(ld) = wh.get("tailstock_min_ld_ratio").and_then(Value::as_f64).filter(|&v| v > 0.0) {
                ts["max_slenderness_chuck_only"] = json!(ld);
            }
        }
    }
    if overrides.strict_owned_tools {
        if let Some(opts) = req.get_mut("options") {
            opts["procurable_tools"] = json!(false);
        }
    }
    if let Some(purpose) = overrides.lathe_purpose.map(str::trim).filter(|s| !s.is_empty()) {
        req["client_ref"] = json!({ "purpose": purpose });
    }

    req.as_object().cloned().unwrap_or_default()
}

fn parse_mill5_tool_kind(raw: &str) -> Mill5ToolKind {
    match raw.trim().to_ascii_lowercase().as_str() {
        "face_mill" | "face" | "shell_mill" => Mill5ToolKind::FaceMill,
        "bull_nose" | "bull_nose_end_mill" | "corner_radius_end_mill" => {
            Mill5ToolKind::BullNoseEndMill
        }
        "ball_end_mill" | "ball_endmill" | "ball_nose" | "ball_nose_end_mill" => {
            Mill5ToolKind::BallEndMill
        }
        "chamfer_mill" | "chamfer" => Mill5ToolKind::ChamferMill,
        "spot_drill" | "spot" => Mill5ToolKind::SpotDrill,
        "center_drill" => Mill5ToolKind::CenterDrill,
        "twist_drill" | "drill" | "drill_bit" | "carbide_drill" | "hss_drill" => {
            Mill5ToolKind::TwistDrill
        }
        "reamer" => Mill5ToolKind::Reamer,
        "bore_head" | "boring_head" => Mill5ToolKind::BoreHead,
        "rigid_tap" | "tap" => Mill5ToolKind::RigidTap,
        "thread_mill" => Mill5ToolKind::ThreadMill,
        _ => Mill5ToolKind::FlatEndMill,
    }
}

fn parse_mill5_tool_value(raw: &Value, idx: usize) -> Option<Mill5ToolCribEntry> {
    if let Ok(mut entry) = serde_json::from_value::<Mill5ToolCribEntry>(raw.clone()) {
        if entry.diameter_mm.is_finite() && entry.diameter_mm > 0.0 {
            if entry.pocket.is_none() {
                entry.pocket = Some((idx + 1) as u32);
            }
            if entry.h_offset.is_none() {
                entry.h_offset = entry.pocket;
            }
            if entry.d_offset.is_none() {
                entry.d_offset = entry.pocket;
            }
            return Some(entry);
        }
    }
    let obj = raw.as_object()?;
    let dia = obj
        .get("diameter_mm")
        .or_else(|| obj.get("dia_mm"))
        .or_else(|| obj.get("dia"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)?;
    let raw_kind = obj
        .get("kind")
        .or_else(|| obj.get("category"))
        .or_else(|| obj.get("tool_type"))
        .or_else(|| obj.get("type"))
        .and_then(Value::as_str)
        .unwrap_or("flat_end_mill");
    let kind = parse_mill5_tool_kind(raw_kind);
    let pocket = obj
        .get("pocket")
        .or_else(|| obj.get("tool_number"))
        .and_then(Value::as_u64)
        .map(|n| n as u32)
        .unwrap_or((idx + 1) as u32);
    let h_offset = obj
        .get("h_offset")
        .or_else(|| obj.get("length_offset_number"))
        .and_then(Value::as_u64)
        .map(|n| n as u32)
        .unwrap_or(pocket);
    let d_offset = obj
        .get("d_offset")
        .or_else(|| obj.get("diameter_offset_number"))
        .and_then(Value::as_u64)
        .map(|n| n as u32)
        .unwrap_or(pocket);
    let id = obj
        .get("id")
        .or_else(|| obj.get("assembly_id"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
        .unwrap_or_else(|| format!("t{pocket:02}"));
    let flute_len = obj
        .get("flute_len_mm")
        .or_else(|| obj.get("flute_length_mm"))
        .or_else(|| obj.get("flute_mm"))
        .or_else(|| obj.get("flute_len"))
        .or_else(|| obj.get("length_of_cut_mm"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or((dia * 2.5).max(10.0));
    let reach = obj
        .get("reach_mm")
        .or_else(|| obj.get("usable_length_mm"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(flute_len + 12.0)
        .max(flute_len);
    let shank_dia = obj
        .get("shank_dia_mm")
        .or_else(|| obj.get("shank_diameter_mm"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(dia);
    let holder_dia = obj
        .get("holder_dia_mm")
        .or_else(|| obj.get("holder_diameter_mm"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or_else(|| holder_dia_for_shank(shank_dia).max(dia + 12.0));
    let flutes = obj
        .get("flutes")
        .or_else(|| obj.get("num_flutes"))
        .and_then(Value::as_u64)
        .map(|n| n as u32)
        .unwrap_or(if matches!(kind, Mill5ToolKind::BallEndMill | Mill5ToolKind::TwistDrill | Mill5ToolKind::SpotDrill) { 2 } else { 3 });
    let angle_deg = obj
        .get("angle_deg")
        .or_else(|| obj.get("tip_angle_deg"))
        .or_else(|| obj.get("point_angle_deg"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .or(match kind {
            Mill5ToolKind::SpotDrill | Mill5ToolKind::ChamferMill => Some(90.0),
            Mill5ToolKind::TwistDrill => Some(118.0),
            _ => None,
        });
    let material = obj
        .get("material")
        .or_else(|| obj.get("tool_material"))
        .and_then(Value::as_str)
        .unwrap_or("carbide")
        .to_string();
    let coolant_type = obj
        .get("coolant_type")
        .and_then(Value::as_str)
        .unwrap_or("flood")
        .to_string();

    Some(Mill5ToolCribEntry {
        id,
        kind,
        diameter_mm: dia,
        flutes,
        flute_len_mm: flute_len,
        reach_mm: reach,
        shank_dia_mm: Some(shank_dia),
        neck_dia_mm: obj
            .get("neck_dia_mm")
            .or_else(|| obj.get("neck_diameter_mm"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0),
        neck_len_mm: obj
            .get("neck_len_mm")
            .or_else(|| obj.get("neck_length_mm"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0),
        holder_dia_mm: Some(holder_dia),
        holder_len_mm: obj
            .get("holder_len_mm")
            .or_else(|| obj.get("holder_length_mm"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
            .or(Some(42.0)),
        gauge_len_mm: obj
            .get("gauge_len_mm")
            .or_else(|| obj.get("measured_length_mm"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
            .or(Some(reach + 48.0)),
        corner_rad_mm: obj
            .get("corner_rad_mm")
            .or_else(|| obj.get("corner_radius_mm"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0),
        angle_deg,
        center_cutting: obj
            .get("center_cutting")
            .and_then(Value::as_bool)
            .unwrap_or(!matches!(kind, Mill5ToolKind::FaceMill | Mill5ToolKind::ChamferMill)),
        max_depth_mm: obj
            .get("max_depth_mm")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0),
        material,
        coolant_type,
        pocket: Some(pocket),
        h_offset: Some(h_offset),
        d_offset: Some(d_offset),
        catalog_id: obj
            .get("catalog_id")
            .or_else(|| obj.get("catalogue_id"))
            .and_then(Value::as_str)
            .map(str::to_string),
        owned: obj.get("owned").and_then(Value::as_bool).unwrap_or(true),
    })
}

fn parse_angle_pair(val: &Value) -> Option<[f64; 2]> {
    let arr = val.as_array()?;
    if arr.len() != 2 {
        return None;
    }
    let a = arr[0].as_f64()?;
    let b = arr[1].as_f64()?;
    if a.is_finite() && b.is_finite() {
        Some([a, b])
    } else {
        None
    }
}

/// Build a complete 5-axis machine setup backed by ClearNC's 15 built-in `mill_5axis` profiles
/// (`clearnc::resolve_machine`, default `"fanuc_5axis"`), preserving exact kinematics, rotary
/// limits, linear travels, spindle RPM, and `remap_rotary_to_limits` flags.
pub fn build_mill5_setup(overrides: &PresetOverrides<'_>) -> Mill5MachineSetup {
    let material_family = overrides
        .material_family
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("aluminum")
        .to_string();
    let material_grade = overrides
        .material_grade
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or(match material_family.to_ascii_lowercase().as_str() {
            "steel" | "mild_steel" | "mild steel" | "carbon_steel" | "carbon steel" => "EN8",
            "stainless" | "stainless_steel" | "stainless steel" => "SS304",
            "brass" => "C36000",
            "titanium" => "Ti-6Al-4V",
            _ => "AL6061-T6",
        })
        .to_string();

    let controller = overrides
        .controller
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            overrides
                .machine_profile
                .and_then(|m| m.get("controller").or_else(|| m.get("nc_dialect")))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
        })
        .unwrap_or("fanuc_5axis")
        .to_string();

    let resolved_profile = clearnc::resolve_machine(&controller)
        .filter(|m| m.flavor.eq_ignore_ascii_case("mill_5axis"))
        .or_else(|| clearnc::resolve_machine("fanuc_5axis"));

    let mut machine = if let Some(prof) = resolved_profile {
        let kin = Mill5Kinematics::from_str_lossy(&prof.kinematics.archetype)
            .unwrap_or(Mill5Kinematics::TrunnionAc);
        let a_limits = prof.kinematics.a_limits_deg.unwrap_or(if kin.uses_b_axis() {
            [0.0, 0.0]
        } else {
            [-120.0, 30.0]
        });
        let b_limits = prof.kinematics.b_limits_deg.unwrap_or(if kin.uses_b_axis() {
            [-35.0, 120.0]
        } else {
            [0.0, 0.0]
        });
        let c_limits = prof.kinematics.c_limits_deg.unwrap_or([-360.0, 360.0]);
        let travels = [
            if prof.kinematics.x_travel_mm.is_finite() && prof.kinematics.x_travel_mm > 0.0 {
                prof.kinematics.x_travel_mm
            } else {
                650.0
            },
            if prof.kinematics.y_travel_mm.is_finite() && prof.kinematics.y_travel_mm > 0.0 {
                prof.kinematics.y_travel_mm
            } else {
                500.0
            },
            if prof.kinematics.z_travel_mm.is_finite() && prof.kinematics.z_travel_mm > 0.0 {
                prof.kinematics.z_travel_mm
            } else {
                450.0
            },
        ];
        let max_rpm = if prof.kinematics.max_spindle_rpm > 0 {
            prof.kinematics.max_spindle_rpm as f64
        } else {
            15_000.0
        };
        Mill5MachineSpec {
            controller: controller.clone(),
            kinematics: kin,
            a_limits_deg: a_limits,
            b_limits_deg: b_limits,
            c_limits_deg: c_limits,
            travels_mm: travels,
            max_rpm,
            max_feed_mm_min: 8_000.0,
            spindle_power_kw: 15.0,
            base_rpm: Some(1500.0),
            max_torque_nm: Some(95.0),
            trunnion_dia_mm: Some(500.0),
            remap_rotary_to_limits: prof.options.remap_rotary_to_limits,
        }
    } else {
        Mill5MachineSpec {
            controller: controller.clone(),
            ..Mill5MachineSpec::default()
        }
    };

    if let Some(mp) = overrides.machine_profile.and_then(Value::as_object) {
        if let Some(kin_str) = mp.get("kinematics").and_then(Value::as_str) {
            if let Some(kin) = Mill5Kinematics::from_str_lossy(kin_str) {
                machine.kinematics = kin;
            }
        }
        if let Some(al) = mp
            .get("a_limits_deg")
            .or_else(|| mp.get("a_limits"))
            .and_then(parse_angle_pair)
        {
            machine.a_limits_deg = al;
        }
        if let Some(bl) = mp
            .get("b_limits_deg")
            .or_else(|| mp.get("b_limits"))
            .and_then(parse_angle_pair)
        {
            machine.b_limits_deg = bl;
        }
        if let Some(cl) = mp
            .get("c_limits_deg")
            .or_else(|| mp.get("c_limits"))
            .and_then(parse_angle_pair)
        {
            machine.c_limits_deg = cl;
        }
        if let Some(arr) = mp.get("travels_mm").and_then(Value::as_array) {
            if arr.len() == 3 {
                if let (Some(x), Some(y), Some(z)) =
                    (arr[0].as_f64(), arr[1].as_f64(), arr[2].as_f64())
                {
                    if x > 0.0 && y > 0.0 && z > 0.0 {
                        machine.travels_mm = [x, y, z];
                    }
                }
            }
        } else if let Some(tr) = mp.get("travels").and_then(Value::as_object) {
            let x = tr.get("x").and_then(Value::as_f64).unwrap_or(machine.travels_mm[0]);
            let y = tr.get("y").and_then(Value::as_f64).unwrap_or(machine.travels_mm[1]);
            let z = tr.get("z").and_then(Value::as_f64).unwrap_or(machine.travels_mm[2]);
            if x > 0.0 && y > 0.0 && z > 0.0 {
                machine.travels_mm = [x, y, z];
            }
        }
        if let Some(rpm) = mp
            .get("max_rpm")
            .or_else(|| mp.get("maximum_spindle_speed_rpm"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            machine.max_rpm = rpm;
        }
        if let Some(feed) = mp
            .get("max_feed_mm_min")
            .or_else(|| mp.get("max_cutting_feed_mm_min"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            machine.max_feed_mm_min = feed;
        }
        if let Some(kw) = mp
            .get("spindle_power_kw")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            machine.spindle_power_kw = kw;
        }
        if let Some(brpm) = mp
            .get("base_rpm")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            machine.base_rpm = Some(brpm);
        }
        if let Some(tq) = mp
            .get("max_torque_nm")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            machine.max_torque_nm = Some(tq);
        }
        if let Some(td) = mp
            .get("trunnion_dia_mm")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            machine.trunnion_dia_mm = Some(td);
        }
        if let Some(remap) = mp.get("remap_rotary_to_limits").and_then(Value::as_bool) {
            machine.remap_rotary_to_limits = remap;
        }
    }

    let tools: Vec<Mill5ToolCribEntry> = match overrides.tools {
        Some(list) if !list.is_empty() => {
            let parsed: Vec<Mill5ToolCribEntry> = list
                .iter()
                .enumerate()
                .filter_map(|(i, v)| parse_mill5_tool_value(v, i))
                .collect();
            if parsed.is_empty() {
                default_mill5_tools()
            } else {
                parsed
            }
        }
        _ => default_mill5_tools(),
    };

    let stock_form = overrides
        .stock_override
        .and_then(|s| s.get("form").or_else(|| s.get("shape")))
        .and_then(Value::as_str)
        .map(|s| match s.trim().to_ascii_lowercase().as_str() {
            "block" => Mill5StockForm::Block,
            "dovetail_block" | "dovetail" => Mill5StockForm::DovetailBlock,
            "cylinder" | "round" | "round_bar" => Mill5StockForm::Cylinder,
            "tube" => Mill5StockForm::Tube,
            _ => Mill5StockForm::Auto,
        })
        .unwrap_or(Mill5StockForm::Auto);

    let stock_allowance_mm = overrides
        .stock_allowance_mm
        .filter(|v| v.is_finite() && *v >= 0.0)
        .unwrap_or(2.0);

    let work_offset = overrides
        .workholding
        .and_then(|w| w.get("work_offset"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("G54")
        .to_string();

    let grip_stub_mm = overrides
        .workholding
        .and_then(|w| {
            w.get("grip_stub_mm")
                .or_else(|| w.get("grip_mm"))
                .or_else(|| w.get("jaw_grip_height_mm"))
        })
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 6.0)
        .unwrap_or(12.0);

    Mill5MachineSetup {
        machine,
        tools,
        material_family,
        material_grade,
        controller,
        stock_form,
        stock_allowance_mm,
        top_allowance_mm: 1.0,
        grip_stub_mm,
        work_offset,
        strict_owned_tools: overrides.strict_owned_tools,
        optional_stop: overrides.optional_stop,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn internal_shop_m80_crib_preserves_hss_and_holder_metadata() {
        let shop_tools = internal_shop_m80_milling_tools();
        assert_eq!(shop_tools.len(), 11);
        let wh = json!({
            "type": "hard_vise",
            "parallels_height_mm": 32.0,
            "jaw_grip_height_mm": 6.0,
            "jaw_width_mm": 150.0
        });
        let stock = json!({
            "shape": "block",
            "x_mm": 120.0,
            "y_mm": 80.0,
            "z_mm": 25.0
        });
        let setup = build_milling_setup(&PresetOverrides {
            material_family: Some("stainless"),
            material_grade: Some("SS304"),
            controller: Some("mitsubishi_m80"),
            tools: Some(&shop_tools),
            stock_override: Some(&stock),
            stock_allowance_mm: Some(2.0),
            workholding: Some(&wh),
            strict_owned_tools: true,
            optional_stop: true,
            ..Default::default()
        });
        let drill65 = setup
            .cutters
            .iter()
            .find(|c| c["assembly_id"] == "drill_65")
            .expect("drill_65 present");
        assert_eq!(drill65["tool_material"], "hss");
        assert_eq!(drill65["shank_diameter_mm"], 6.5);
        assert_eq!(drill65["holder_diameter_mm"], 36.0);
        assert_eq!(drill65["angle_deg"], 118.0);
        assert_eq!(drill65["depth_ref"], "full_dia");

        let face63 = setup
            .cutters
            .iter()
            .find(|c| c["assembly_id"] == "face_63")
            .expect("face_63 present");
        assert_eq!(face63["tool_material"], "indexable_carbide");
        assert_eq!(face63["holder_diameter_mm"], 63.0);
        assert_eq!(face63["max_step_over_pct"], 60.0);
        assert_eq!(face63["center_cutting"], false);

        assert!(setup.state["placement"].is_object());
        assert_eq!(setup.state["placement"]["kit"]["vises"][0]["jaw_width"], 150.0);
        assert_eq!(setup.state["placement"]["kit"]["vises"][0]["opening"], 200.0);
        assert!(setup.state["placement"]["kit"]["straps"]["count"].as_i64().unwrap_or(0) >= 8);
        assert_eq!(setup.state["workholding"]["method"], "vise");
        assert_eq!(setup.state["workholding"]["grip_mm"], 6.0);
        assert_eq!(setup.state["workholding"]["parallels_mm"], 32.0);
        assert_eq!(setup.state["safety"]["optional_stop"], true);
        assert!(setup.strict_owned_tools);
        assert_eq!(setup.stock_override, Some(stock));
    }

    #[test]
    fn custom_tool_aliases_and_flute_len_keys_normalize_cleanly() {
        let custom = vec![
            json!({
                "id": "em4",
                "name": "4mm End Mill",
                "tool_type": "flat_endmill",
                "diameter_mm": 4.0,
                "flute_len": 14.0,
                "reach_mm": 22.0
            }),
            json!({
                "id": "dr6",
                "name": "6mm Drill",
                "category": "twist_drill",
                "diameter_mm": 6.0,
                "length_of_cut_mm": 40.0,
                "reach_mm": 55.0
            }),
        ];
        let setup = build_milling_setup(&PresetOverrides {
            tools: Some(&custom),
            strict_owned_tools: true,
            ..Default::default()
        });
        let em4 = setup
            .cutters
            .iter()
            .find(|c| c["assembly_id"] == "em4")
            .expect("em4 present");
        assert_eq!(em4["category"], "end_mill");
        assert_eq!(em4["flute_mm"], 14.0);
        assert_eq!(em4["reach_mm"], 22.0);
        let dr6 = setup
            .cutters
            .iter()
            .find(|c| c["assembly_id"] == "dr6")
            .expect("dr6 present");
        assert_eq!(dr6["category"], "drill_bit");
        assert_eq!(dr6["flute_mm"], 40.0);
    }

    #[test]
    fn lathe_request_wires_workholding_and_strict_owned_tools() {
        let wh = json!({
            "chuck_type": "soft_jaws",
            "min_grip_mm": 18.0,
            "min_dia_mm": 12.0,
            "max_dia_mm": 180.0,
            "tailstock_enabled": false,
            "tailstock_min_ld_ratio": 3.0
        });
        let req = build_lathe_request(&PresetOverrides {
            material_family: Some("stainless"),
            material_grade: Some("SS304"),
            workholding: Some(&wh),
            strict_owned_tools: true,
            ..Default::default()
        });
        assert_eq!(req["machine"]["chuck"]["min_grip_length_mm"], 18.0);
        assert_eq!(req["machine"]["tailstock"]["present"], false);
        assert_eq!(req["options"]["procurable_tools"], false);
    }

    #[test]
    fn lathe_request_aligns_tool_overrides_with_tooling_turret_and_stations() {
        let tools = vec![
            json!({ "station": 1, "assembly_id": "OD-CNMG-12", "tool_key": "od_rough" }),
            json!({ "turret_station": 4, "assembly_id": "ID-S16Q", "tool_key": "id_bore" }),
            json!({ "assembly_id": "SPARE-GRV", "tool_key": "od_groove" }),
        ];
        let req = build_lathe_request(&PresetOverrides {
            tools: Some(&tools),
            ..Default::default()
        });
        assert_eq!(req["tools"].as_array().map(Vec::len), Some(3));
        let turret = req["tooling"]["turret"].as_array().expect("tooling.turret");
        assert_eq!(turret.len(), 3);
        assert_eq!(turret[1]["station"], 4);
        let stations = req["tooling"]["stations"].as_array().expect("tooling.stations");
        assert_eq!(stations.len(), 2);
        let spares = req["tooling"]["spares"].as_array().expect("tooling.spares");
        assert_eq!(spares.len(), 1);
    }

    #[test]
    fn milling_preset_preserves_simplified_workholding_extra_fields() {
        let wh = json!({
            "type": "hard_vise",
            "jaw_grip_height_mm": 8.0,
            "parallels_height_mm": 25.0,
            "jaw_height_mm": 45.0,
            "supports": [{ "x": -30.0, "y": 0.0, "z_top": -20.0 }],
            "studs": [{ "x": 40.0, "y": 20.0, "dia": 10.0 }],
            "stages": [{ "name": "Stage 1A" }]
        });
        let setup = build_milling_setup(&PresetOverrides {
            workholding: Some(&wh),
            ..Default::default()
        });
        let stored = &setup.state["workholding"];
        assert_eq!(stored["method"], "vise");
        assert_eq!(stored["grip_mm"], 8.0);
        assert_eq!(stored["parallels_mm"], 25.0);
        assert_eq!(stored["vise"]["jaw_height_mm"], 45.0);
        assert_eq!(stored["supports"].as_array().map(Vec::len), Some(1));
        assert_eq!(stored["studs"].as_array().map(Vec::len), Some(1));
        assert_eq!(stored["stages"].as_array().map(Vec::len), Some(1));
        // Explicit manual ClearNC arrays bypass automatic placement override.
        assert!(setup.state["placement"].is_null());
    }

    #[test]
    fn default_milling_setup_populates_realistic_shop_placement_and_honors_overrides() {
        // 1. Default setup (no overrides) gets 150 mm vise (200 mm opening), M16 strap kit,
        //    matched parallels, and centered 5-slot VMC table layout.
        let default_setup = build_milling_setup(&PresetOverrides::default());
        let p = &default_setup.state["placement"];
        assert!(p.is_object(), "default milling setup must populate state.placement");
        assert_eq!(p["layout"]["length"], 900.0);
        assert_eq!(p["layout"]["width"], 500.0);
        assert_eq!(p["layout"]["slots"], json!([50.0, 150.0, 250.0, 350.0, 450.0]));
        assert_eq!(p["kit"]["vises"].as_array().map(Vec::len), Some(1));
        assert_eq!(p["kit"]["vises"][0]["jaw_width"], 150.0);
        assert_eq!(p["kit"]["vises"][0]["opening"], 200.0);
        assert_eq!(p["kit"]["straps"]["count"], 12);
        assert!(p["kit"]["parallels"].as_array().map(Vec::len).unwrap_or(0) >= 4);

        // 2. Custom vise override (e.g. max_opening_mm: 300, jaw_width_mm: 180).
        let custom_vise = json!({
            "jaw_width_mm": 180.0,
            "max_opening_mm": 300.0,
            "jaw_height_mm": 55.0,
            "grip_mm": 7.0,
            "parallels_mm": 25.0
        });
        let custom_setup = build_milling_setup(&PresetOverrides {
            workholding: Some(&custom_vise),
            ..Default::default()
        });
        let cp = &custom_setup.state["placement"];
        assert_eq!(cp["kit"]["vises"][0]["jaw_width"], 180.0);
        assert_eq!(cp["kit"]["vises"][0]["opening"], 300.0);
        assert_eq!(cp["kit"]["vises"][0]["jaw_height"], 55.0);
        assert_eq!(cp["values"]["vise_grip_mm"], 7.0);
        assert_eq!(cp["kit"]["parallels"].as_array().map(Vec::len), Some(1));
        assert_eq!(cp["kit"]["parallels"][0]["height_mm"], 25.0);

        // 3. Explicit strap_clamps request omits vises so placement routes straight to strap clamps.
        let force_clamps = json!({ "type": "strap_clamps" });
        let clamp_setup = build_milling_setup(&PresetOverrides {
            workholding: Some(&force_clamps),
            ..Default::default()
        });
        let sp = &clamp_setup.state["placement"];
        assert!(sp.is_object());
        assert_eq!(sp["kit"]["vises"].as_array().map(Vec::len), Some(0));
        assert_eq!(sp["kit"]["straps"]["count"], 12);
    }

    #[test]
    fn two_tier_vmc_catalog_appends_industrial_tools_and_honors_strict_owned_mode() {
        // Default (`strict_owned_tools: false`) keeps all 24 Tier-1 owned starter tools AND
        // appends Tier-2 catalog tools (U-drills Ø13..40, DIN 340/1869 deep drills, long-neck mills).
        let setup = build_milling_setup(&PresetOverrides {
            material_family: Some("steel"),
            strict_owned_tools: false,
            ..Default::default()
        });
        let owned_count = setup.cutters.iter().filter(|c| c["owned"] == true).count();
        let cat_count = setup.cutters.iter().filter(|c| c["source"] == "catalogue").count();
        assert_eq!(owned_count, 24, "must retain all 24 owned starter tools");
        assert!(cat_count > 300, "must append Tier-2 market catalog tools (got {cat_count})");
        assert!(
            setup.cutters.iter().any(|c| {
                c["source"] == "catalogue"
                    && c["name"].as_str().is_some_and(|n| n.contains("U-Drill"))
                    && c["diameter_mm"].as_f64() == Some(40.0)
                    && c["max_depth_mm"].as_f64() == Some(200.0)
            }),
            "catalog must expose Ø40 5D indexable U-drill for heavy steel plates"
        );
        assert!(
            setup.cutters.iter().any(|c| {
                c["source"] == "catalogue"
                    && c["category"] == "drill_bit"
                    && c["diameter_mm"].as_f64() == Some(5.8)
                    && c["flute_length_mm"].as_f64().is_some_and(|f| f >= 135.0)
            }),
            "catalog must expose DIN 1869 extra-long Ø5.8 mm drill"
        );
        assert!(
            setup.cutters.iter().any(|c| {
                c["source"] == "catalogue"
                    && c["category"] == "end_mill"
                    && c["diameter_mm"].as_f64() == Some(20.0)
                    && c["reach_mm"].as_f64().is_some_and(|r| r >= 150.0)
                    && c["neck_diameter_mm"].as_f64().is_some_and(|n| n < 19.0)
            }),
            "catalog must expose Ø20 relieved-neck 8D end mill"
        );
        // Magazine mounts must only contain Tier-1 owned tools, never unmounted catalog items.
        assert_eq!(setup.state["magazine"]["tools"].as_array().map(Vec::len), Some(24));

        // Strict owned mode (`strict_owned_tools: true`) excludes all Tier-2 catalog tools.
        let m80 = internal_shop_m80_milling_tools();
        let strict = build_milling_setup(&PresetOverrides {
            material_family: Some("stainless"),
            tools: Some(&m80),
            strict_owned_tools: true,
            ..Default::default()
        });
        assert_eq!(strict.cutters.len(), m80.len());
        assert!(strict.cutters.iter().all(|c| c["owned"] == true));
    }

    #[test]
    fn standard_vmc_catalog_tools_caches_identically_by_iso_group() {
        let steel_a = standard_vmc_catalog_tools("steel");
        let steel_b = standard_vmc_catalog_tools("carbon_steel");
        let alum = standard_vmc_catalog_tools("aluminum");
        assert!(!steel_a.is_empty());
        assert_eq!(steel_a, steel_b, "same ISO P group must return identical cached catalog");
        assert!(!alum.is_empty());
    }

    #[test]
    fn setup_surface_nearest_fast_matches_legacy_on_vertical_bore_walls() {
        use d2cnc_milling_cam::milling_program_check::{Frame, Seg, V3, _SetupSurface, A2_OFF};

        let n_sides = 64usize;
        let radius = 10.0_f64;
        let (z0, z1) = (-50.0_f64, 0.0_f64);
        let mut verts: Vec<V3> = Vec::with_capacity(n_sides * 2 + 1);
        let mut tris: Vec<[usize; 3]> = Vec::with_capacity(n_sides * 3);
        for i in 0..n_sides {
            let a = 2.0 * std::f64::consts::PI * (i as f64) / (n_sides as f64);
            verts.push([radius * a.cos(), radius * a.sin(), z0]);
            verts.push([radius * a.cos(), radius * a.sin(), z1]);
        }
        let fc = verts.len();
        verts.push([0.0, 0.0, z0]);
        for i in 0..n_sides {
            let j = (i + 1) % n_sides;
            tris.push([2 * i, 2 * j, 2 * j + 1]);
            tris.push([2 * i, 2 * j + 1, 2 * i + 1]);
            tris.push([fc, 2 * i, 2 * j]);
        }
        let frame: Frame = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let mut surface = _SetupSurface::__init__(&verts, &tris, &frame).unwrap();
        let n_seg = 80usize;
        let orbit_r = 4.0_f64;
        let segs: Vec<Seg> = (0..n_seg)
            .map(|i| {
                let a0 = 2.0 * std::f64::consts::PI * (i as f64) / (n_seg as f64);
                let a1 = 2.0 * std::f64::consts::PI * ((i + 1) as f64) / (n_seg as f64);
                [
                    [orbit_r * a0.cos(), orbit_r * a0.sin()],
                    [orbit_r * a1.cos(), orbit_r * a1.sin()],
                ]
            })
            .collect();

        let fast_safe = surface.nearest(&segs, -45.0, -10.0, 5.95, -45.0, None).unwrap();
        let fast_hit = surface.nearest(&segs, -45.0, -10.0, 6.15, -45.0, None).unwrap();
        A2_OFF.store(true, std::sync::atomic::Ordering::Relaxed);
        let leg_safe = surface.nearest(&segs, -45.0, -10.0, 5.95, -45.0, None).unwrap();
        let leg_hit = surface.nearest(&segs, -45.0, -10.0, 6.15, -45.0, None).unwrap();
        A2_OFF.store(false, std::sync::atomic::Ordering::Relaxed);

        assert!(fast_safe.is_none() && leg_safe.is_none());
        let (fd, _, _) = fast_hit.expect("fast must detect vertical cylinder gouge");
        let (ld, _, _) = leg_hit.expect("legacy must detect vertical cylinder gouge");
        assert!((fd - ld).abs() < 1e-6, "fast depth {fd} != legacy depth {ld}");
    }

    #[test]
    fn drill_tool_selection_honors_180deg_udrill_tip_angle_and_fallback() {
        use d2cnc_milling_cam::milling_math_program::MathematicalProgram;

        let op = json!({
            "id": "op20_drill_u40",
            "operation_type": "drill",
            "status": "ready",
            "params": {
                "face_selector": ">Z",
                "diameter": 40.0,
                "depth": 148.3,
                "cx": 0.0,
                "cy": 0.0,
                "through": true,
                "method": "drill",
                "tool": {
                    "id": "cat_01_udrill_4d",
                    "assembly_id": "CAT-WC40-4D",
                    "category": "drill_bit",
                    "diameter_mm": 40.0,
                    "flute_mm": 160.0,
                    "reach_mm": 164.0,
                    "max_depth_mm": 160.0,
                    "tip_angle_deg": 180.0
                }
            }
        });
        let plan = json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 152.3, "stock_form": "block"},
            "finished_envelope": {"length": 100.0, "width": 100.0, "height": 148.3, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
            "operations": [op.clone()]
        });
        let snapshot = json!({
            "tools": [{
                "assembly_id": "CAT-WC40-4D",
                "cutter_tool_item_id": "cid-wc40-4d",
                "tool_type": "drill",
                "diameter_mm": 40.0,
                "flute_length_mm": 160.0,
                "reach_mm": 164.0,
                "max_depth_mm": 160.0,
                "tip_angle_deg": 180.0,
                "num_flutes": 2,
                "tool_material": "indexable_carbide",
                "source": "catalogue",
                "owned": false
            }]
        });
        let cutters = vec![json!({
            "id": "cat_01_udrill_4d",
            "assembly_id": "CAT-WC40-4D",
            "cutter_tool_item_id": "cid-wc40-4d",
            "category": "drill_bit",
            "diameter_mm": 40.0,
            "flute_mm": 160.0,
            "reach_mm": 164.0,
            "max_depth_mm": 160.0,
            "tip_angle_deg": 180.0,
            "flutes": 2,
            "source": "catalogue",
            "owned": false
        })];
        let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 11.0});
        let cutting = json!({"drill": {"vc_m_min": 20.0, "feed_per_rev_ratio": 0.015}});
        let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &cutters, &machine, &cutting).unwrap();
        assert!(!prog.generate(&op, None).unwrap().is_empty());

        // Deep 165 mm stock where preferred 4D (160 mm) is slightly short must fall back to 5D (200 mm).
        let plan_deep = json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 165.0, "stock_form": "block"},
            "finished_envelope": {"length": 100.0, "width": 100.0, "height": 161.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
            "operations": [op.clone()]
        });
        let snapshot_two = json!({
            "tools": [
                snapshot["tools"][0].clone(),
                {
                    "assembly_id": "CAT-WC40-5D",
                    "cutter_tool_item_id": "cid-wc40-5d",
                    "tool_type": "drill",
                    "diameter_mm": 40.0,
                    "flute_length_mm": 200.0,
                    "reach_mm": 204.0,
                    "max_depth_mm": 200.0,
                    "tip_angle_deg": 180.0,
                    "num_flutes": 2,
                    "tool_material": "indexable_carbide",
                    "source": "catalogue",
                    "owned": false
                }
            ]
        });
        let mut cutters_two = cutters.clone();
        cutters_two.push(json!({
            "id": "cat_01_udrill_5d",
            "assembly_id": "CAT-WC40-5D",
            "cutter_tool_item_id": "cid-wc40-5d",
            "category": "drill_bit",
            "diameter_mm": 40.0,
            "flute_mm": 200.0,
            "reach_mm": 204.0,
            "max_depth_mm": 200.0,
            "tip_angle_deg": 180.0,
            "flutes": 2,
            "source": "catalogue",
            "owned": false
        }));
        let mut prog_deep = MathematicalProgram::__init__(&plan_deep, json!({}), &snapshot_two, &cutters_two, &machine, &cutting).unwrap();
        assert!(!prog_deep.generate(&op, None).unwrap().is_empty());
    }

    #[test]
    fn vmc_catalog_exposes_small_relieved_long_neck_end_mills_with_stub_first_sort_ids() {
        let tools = standard_vmc_catalog_tools("aluminum");
        for (dia, mult) in [
            (3.0_f64, 4.0_f64),
            (3.0, 8.0),
            (4.0, 4.0),
            (4.0, 8.0),
            (4.0, 10.0),
            (5.0, 6.0),
            (5.0, 8.0),
            (6.0, 4.0),
            (6.0, 8.0),
            (8.0, 10.0),
            (10.0, 10.0),
            (12.0, 8.0),
        ] {
            let expected_reach = dia * mult;
            let hit = tools.iter().find(|t| {
                t["category"] == "end_mill"
                    && t["diameter_mm"].as_f64() == Some(dia)
                    && t["reach_mm"].as_f64() == Some(expected_reach)
                    && t["neck_diameter_mm"].as_f64().is_some_and(|n| n < dia - 0.1)
                    && t["neck_length_mm"].as_f64() == Some(expected_reach)
            });
            assert!(
                hit.is_some(),
                "expected D{dia} {mult}D relieved long-neck end mill in VMC catalog"
            );
        }
        // Standard stub D6 must sort strictly ahead of 4D, 6D, 8D, 10D long-neck D6 tools.
        let id_of = |reach: f64, long_neck: bool| -> String {
            tools
                .iter()
                .find(|t| {
                    t["category"] == "end_mill"
                        && t["diameter_mm"].as_f64() == Some(6.0)
                        && (t["reach_mm"].as_f64().unwrap_or(0.0) - reach).abs() < 0.5
                        && t.get("neck_diameter_mm").is_some() == long_neck
                })
                .and_then(|t| t["id"].as_str())
                .unwrap_or_else(|| panic!("missing D6 reach={reach} long_neck={long_neck}"))
                .to_string()
        };
        let std_id = id_of(15.0, false);
        let ln4_id = id_of(24.0, true);
        let ln6_id = id_of(36.0, true);
        let ln8_id = id_of(48.0, true);
        let ln10_id = id_of(60.0, true);
        assert!(std_id < ln4_id && ln4_id < ln6_id && ln6_id < ln8_id && ln8_id < ln10_id);
    }
}
