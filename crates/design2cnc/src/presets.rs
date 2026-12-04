//! Default shop machine, cutting-data, and tool-crib presets with explicit caller overrides.

use std::collections::BTreeMap;

use sc_py::JsonMap;
use serde_json::{json, Map, Value};

/// Caller-supplied overrides for machine, controller, tooling, stock, and material.
#[derive(Clone, Debug, Default)]
pub struct PresetOverrides<'a> {
    pub material_family: Option<&'a str>,
    pub material_grade: Option<&'a str>,
    pub controller: Option<&'a str>,
    pub machine_profile: Option<&'a Value>,
    pub tools: Option<&'a [Value]>,
    pub stock_override: Option<&'a Value>,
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
}

fn cutting_data_for_material(family: &str) -> Value {
    match family.to_ascii_lowercase().as_str() {
        "steel" | "mild_steel" | "mild steel" | "carbon_steel" | "carbon steel" => json!({
            "_group": "ST",
            "end_mill": { "vc_m_min": 110.0, "feed_per_tooth_ratio": 0.006 },
            "drill": { "vc_m_min": 55.0, "feed_per_rev_ratio": 0.016 },
            "indexable": { "vc_m_min": 160.0, "fz_mm": 0.10 },
            "high_feed": { "vc_m_min": 140.0, "fz_mm": 0.25 }
        }),
        "stainless" | "stainless_steel" | "stainless steel" => json!({
            "_group": "SS",
            "end_mill": { "vc_m_min": 80.0, "feed_per_tooth_ratio": 0.005 },
            "drill": { "vc_m_min": 35.0, "feed_per_rev_ratio": 0.014 },
            "indexable": { "vc_m_min": 110.0, "fz_mm": 0.08 },
            "high_feed": { "vc_m_min": 100.0, "fz_mm": 0.20 }
        }),
        "brass" | "copper" => json!({
            "_group": "BR",
            "end_mill": { "vc_m_min": 220.0, "feed_per_tooth_ratio": 0.008 },
            "drill": { "vc_m_min": 80.0, "feed_per_rev_ratio": 0.02 },
            "indexable": { "vc_m_min": 280.0, "fz_mm": 0.12 },
            "high_feed": { "vc_m_min": 250.0, "fz_mm": 0.30 }
        }),
        _ => json!({
            "_group": "AL",
            "end_mill": { "vc_m_min": 240.0, "feed_per_tooth_ratio": 0.008 },
            "drill": { "vc_m_min": 90.0, "feed_per_rev_ratio": 0.02 },
            "indexable": { "vc_m_min": 350.0, "fz_mm": 0.12 },
            "high_feed": { "vc_m_min": 300.0, "fz_mm": 0.35 }
        }),
    }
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
            v
        })
        .collect()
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
        let category = raw
            .get("category")
            .or_else(|| raw.get("tool_type"))
            .and_then(Value::as_str)
            .unwrap_or("end_mill")
            .to_string();
        let dia = raw
            .get("diameter_mm")
            .and_then(Value::as_f64)
            .unwrap_or(10.0);
        let flute = raw
            .get("flute_length_mm")
            .or_else(|| raw.get("flute_mm"))
            .and_then(Value::as_f64)
            .unwrap_or((dia * 2.5).max(10.0));
        let reach = raw
            .get("reach_mm")
            .or_else(|| raw.get("usable_length_mm"))
            .and_then(Value::as_f64)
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
            "tool_material": raw.get("tool_material").and_then(Value::as_str).unwrap_or("carbide"),
            "source": "owned",
            "owned": true,
            "pocket": pocket,
            "tool_number": tool_number,
            "length_offset_number": length_offset,
            "diameter_offset_number": diameter_offset,
            "measured_length_mm": reach + 35.0,
            "shank_diameter_mm": dia.min(20.0),
            "holder_diameter_mm": 42.0,
            "center_cutting": true,
        });
        if let Some(p) = raw
            .get("pitch_mm")
            .or_else(|| raw.get("thread_pitch_mm"))
            .and_then(Value::as_f64)
        {
            entry["pitch_mm"] = json!(p);
            entry["thread_pitch_mm"] = json!(p);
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

    let tool_snapshot = json!({
        "tools": snapshot_tools,
        "machine": machine,
    });
    let travels = machine
        .get("travels")
        .cloned()
        .unwrap_or_else(|| json!({ "x": 800.0, "y": 500.0, "z": 500.0 }));

    let state = json!({
        "values": machine,
        "machine_values": machine,
        "material_family": material_family,
        "material_grade": material_grade,
        "travels": travels,
        "mounts": Value::Object(mounts),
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
        "placement": Value::Null,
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
    }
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
            req["tools"] = Value::Array(tools.to_vec());
        }
    }
    if let Some(stock) = overrides.stock_override {
        req["stock"] = stock.clone();
    }
    if let Some(purpose) = overrides.lathe_purpose.map(str::trim).filter(|s| !s.is_empty()) {
        req["client_ref"] = json!({ "purpose": purpose });
    }

    req.as_object().cloned().unwrap_or_default()
}
