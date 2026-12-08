use std::sync::LazyLock;

use regex::Regex;
use serde::{Deserialize, Serialize};

use sc_py::{py_strip, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::iso_tooling::decode_insert;

static RE_PREFIX: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^(?:(?:AISI|SAE|DIN|EN|SS)-?)+").unwrap());
static RE_GF_SUFFIX: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"-?GF\d*(?:%?)$").unwrap());
static RE_GF_ANY: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"GF\d*").unwrap());
static RE_AL_CODE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^(?:ENAW-?|AL)\d{4}(?:-T\d+)?$").unwrap());
static RE_WS: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"\s+").unwrap());

pub const ISO_CLASSES: &[(&str, &str)] = &[
    ("P", "steel"),
    ("M", "stainless"),
    ("K", "cast_iron"),
    ("N", "non_ferrous"),
    ("O", "plastic"),
];

pub const STEELS: &[&str] = &[
    "EN1A",
    "EN3",
    "EN3B",
    "EN8",
    "EN9",
    "EN19",
    "EN24",
    "EN31",
    "EN36",
    "MS",
    "1018",
    "1020",
    "1040",
    "1045",
    "1050",
    "4140",
    "4340",
    "52100",
    "C15",
    "C22",
    "C45",
    "C45E",
    "C60",
    "S235",
    "S235JR",
    "S275",
    "S355",
    "S355JR",
    "16MNCR5",
    "20MNCR5",
    "42CRMO4",
    "34CRNIMO6",
    "1.0503",
    "1.1191",
    "1.7225",
    "1.6582",
];

pub const STAINLESS: &[&str] = &[
    "303",
    "304",
    "304L",
    "316",
    "316L",
    "316TI",
    "321",
    "347",
    "410",
    "416",
    "420",
    "430",
    "440C",
    "17-4",
    "17-4PH",
    "17-7",
    "17-7PH",
    "2205",
    "2507",
    "EN56",
    "EN58",
    "1.4301",
    "1.4305",
    "1.4401",
    "1.4404",
    "1.4542",
    "X5CRNI18-10",
    "X2CRNI18-9",
    "X5CRNIMO17-12-2",
    "X2CRNIMO17-12-2",
    "X8CRNIS18-9",
    "X5CRNICUNB16-4",
];

pub const PLASTICS: &[&str] = &[
    "POM", "POM-C", "POM-H", "ACETAL", "DELRIN", "PA6", "PA66", "NYLON", "PEEK", "PTFE", "UHMW-PE",
    "UHMWPE", "PE", "PP", "PC", "PVC", "ABS", "PMMA", "PET", "PBT",
];

fn row_alias(lower: &str) -> Option<&'static str> {
    match lower {
        "mild_steel" | "steel" | "carbon_steel" => Some("steel"),
        "stainless_steel" | "stainless" => Some("stainless"),
        "cast_iron" => Some("cast_iron"),
        "aluminium" | "aluminum" | "non_ferrous" | "brass" | "bronze" | "copper" => {
            Some("non_ferrous")
        }
        "plastic" => Some("plastic"),
        _ => None,
    }
}

fn is_copper_alloy_grade(grade: &str) -> bool {
    ["BRASS", "BRONZE", "COPPER", "CUSN", "CUZN", "CUCR", "C360"]
        .iter()
        .any(|tok| grade.contains(tok))
        || grade.starts_with("CW")
        || grade == "CU"
}

fn iso_class_name(group: &str) -> Option<&'static str> {
    ISO_CLASSES
        .iter()
        .find(|&&(k, _)| k == group)
        .map(|&(_, v)| v)
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialClass {
    pub name: String,
    pub iso_group: Option<String>,
    pub grade: String,
    pub abrasive: bool,
    pub cutting_grade: Option<String>,
    pub hardness_hb: Option<f64>,
}

impl MaterialClass {
    // py: lathe_cam/material_classes.py::MaterialClass.compatibility_name @ 79922bad268a
    pub fn compatibility_name(&self) -> &str {
        if self.name == "steel" {
            "mild_steel"
        } else {
            &self.name
        }
    }
}

// py: lathe_cam/material_classes.py::_grade_class @ d71fb3b098f7
pub fn _grade_class(grade: &str) -> Option<&'static str> {
    let lower = grade.to_lowercase();
    if let Some(alias) = row_alias(&lower) {
        return Some(alias);
    }
    if let Some(cls) = iso_class_name(grade) {
        return Some(cls);
    }
    let bare = RE_PREFIX.replace(grade, "");
    if STAINLESS.contains(&grade) || STAINLESS.contains(&bare.as_ref()) {
        return Some("stainless");
    }
    if STEELS.contains(&grade) || STEELS.contains(&bare.as_ref()) {
        return Some("steel");
    }
    let polymer = RE_GF_SUFFIX.replace(grade, "");
    if PLASTICS.contains(&polymer.as_ref()) {
        return Some("plastic");
    }
    let nf_prefixes = [
        "ALUMINIUM",
        "ALUMINUM",
        "BRASS",
        "BRONZE",
        "COPPER",
        "PHOSPHORBRONZE",
        "CUSN",
        "CUZN",
        "CW",
    ];
    let nf_exact = ["CU", "AL", "6061", "6063", "6082", "7075", "2024"];
    if nf_prefixes.iter().any(|p| grade.starts_with(p))
        || nf_exact.contains(&grade)
        || RE_AL_CODE.is_match(grade)
    {
        return Some("non_ferrous");
    }
    let ci_prefixes = ["CASTIRON", "GG", "GJL", "GJS", "EN-GJL", "EN-GJS"];
    if ci_prefixes.iter().any(|p| grade.starts_with(p)) {
        return Some("cast_iron");
    }
    if let Some((base, _)) = grade.split_once('(') {
        let base = base.trim();
        if !base.is_empty() && base != grade {
            return _grade_class(base);
        }
    }
    None
}

// py: lathe_cam/material_classes.py::material_hardness @ e894f0a5f1ea
pub fn material_hardness(spec: Option<&Value>) -> ScResult<Option<f64>> {
    let value = spec
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("hardness_hb"));
    let Some(val) = value else {
        return Ok(None);
    };
    if val.is_null() {
        return Ok(None);
    }
    let num = match val {
        Value::Number(n) => n.as_f64(),
        _ => None,
    };
    match num {
        Some(v) if v.is_finite() && v > 0.0 => Ok(Some(v)),
        _ => Err(ScError::ValueError(
            "material.hardness_hb must be a positive number (Brinell HB) or null.".to_string(),
        )),
    }
}

// py: lathe_cam/material_classes.py::resolve_material @ ac1ee5ec3047
pub fn resolve_material(material: &Value) -> ScResult<MaterialClass> {
    let spec: Value = if material.is_object() {
        material.clone()
    } else {
        let mut m = JsonMap::new();
        m.insert("grade".to_string(), material.clone());
        Value::Object(m)
    };
    let hardness = material_hardness(Some(&spec))?;
    let spec_map = spec.as_object().unwrap();

    let raw_grade = match spec_map.get("grade") {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Null) | None => String::new(),
        Some(other) => other.to_string(),
    };
    let grade = RE_WS
        .replace_all(&raw_grade.to_uppercase(), "")
        .into_owned();

    let raw_group = match spec_map.get("iso_group") {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Null) | None => String::new(),
        Some(other) => other.to_string(),
    };
    let group = py_strip(&raw_group, None).to_uppercase();

    let inferred = _grade_class(&grade);
    if !group.is_empty() && iso_class_name(&group).is_none() {
        return Err(ScError::ValueError(
            "The ISO group is unsupported. Supply ISO group P, M, K, N, or O for plastic."
                .to_string(),
        ));
    }
    let name_opt = iso_class_name(&group).or(inferred);
    if !group.is_empty() {
        if let (Some(inf), Some(nm)) = (inferred, name_opt) {
            if nm != inf {
                return Err(ScError::ValueError(
                    "The material grade conflicts with the ISO group.".to_string(),
                ));
            }
        }
    }
    let Some(name) = name_opt else {
        return Err(ScError::ValueError(
            "The material has no cutting data. Supply the ISO group P, M, K, N, or O for plastic."
                .to_string(),
        ));
    };

    let abrasive = name == "plastic" && RE_GF_ANY.is_match(&grade);
    let mut cutting_grade: Option<String> = None;
    if name == "steel" {
        if matches!(grade.as_str(), "EN8" | "EN19" | "MS" | "EN1A") {
            cutting_grade = Some(grade.clone());
        } else if grade == "MILD_STEEL" {
            cutting_grade = Some("MS".to_string());
        }
    } else if name == "plastic" && abrasive {
        cutting_grade = Some("glass_filled".to_string());
    } else if name == "non_ferrous"
        && !["BRONZE", "BRASS", "COPPER", "CUSN", "CUZN"]
            .iter()
            .any(|tok| grade.contains(tok))
        && (["ALUMINIUM", "ALUMINUM", "ENAW", "AL"]
            .iter()
            .any(|p| grade.starts_with(p))
            || matches!(grade.as_str(), "2024" | "6061" | "6063" | "6082" | "7075"))
    {
        cutting_grade = Some("aluminium".to_string());
    }

    let iso = ISO_CLASSES
        .iter()
        .find(|&&(k, v)| v == name && k != "O")
        .map(|&(k, _)| k.to_string());

    Ok(MaterialClass {
        name: name.to_string(),
        iso_group: iso,
        grade,
        abrasive,
        cutting_grade,
        hardness_hb: hardness,
    })
}

// py: lathe_cam/material_classes.py::row_material_classes @ 886b31d7e541
pub fn row_material_classes(materials: &[String]) -> IndexSet<String> {
    let mut classes: IndexSet<String> = IndexSet::new();
    for value in materials {
        let lower = py_strip(value, None).to_lowercase();
        if let Some(name) = row_alias(&lower) {
            classes.insert(name.to_string());
        }
    }
    classes
}

// py: lathe_cam/material_classes.py::materials_match @ 149d525a0fe4
pub fn materials_match(row: &JsonMap<String, Value>, material: &Value) -> bool {
    let Ok(resolved) = resolve_material(material) else {
        return false;
    };
    let declarations: Vec<String> = row
        .get("materials")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .map(|v| match v {
                    Value::String(s) => s.clone(),
                    other => other.to_string(),
                })
                .collect()
        })
        .unwrap_or_default();
    let declared_classes = row_material_classes(&declarations);
    let role = row.get("role").and_then(|v| v.as_str()).unwrap_or("");
    let insert_code = row
        .get("insert_iso")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .or_else(|| row.get("insert_code").and_then(|v| v.as_str()));

    if resolved.name == "plastic" {
        if role == "bore" {
            // Real-crib ISO-N / plastic boring bars use positive-clearance inserts
            // (ground CCGT/DCGT/VCGT or 7-deg positive carbide CCMT/DCMT/TCMT).
            // Steel-only bars and 0-deg negative-rake inserts remain excluded.
            if !declared_classes.contains("plastic") && !declared_classes.contains("non_ferrous") {
                return false;
            }
            let insert = decode_insert(insert_code);
            let tol_g = insert.get("tolerance_class").and_then(|v| v.as_str()) == Some("G");
            let clr_pos = insert
                .get("clearance_angle_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0)
                > 0.0;
            let sharp = row.get("edge_preparation").and_then(|v| v.as_str())
                == Some("sharp_ground_polished");
            if tol_g && clr_pos && sharp {
                return true;
            }
            let sub = row.get("substrate").and_then(|v| v.as_str()).unwrap_or("");
            let is_carbide = sub.eq_ignore_ascii_case("carbide") || sub.is_empty();
            return clr_pos && (tol_g || (!resolved.abrasive && is_carbide));
        }
        if !declared_classes.contains("plastic") {
            return false;
        }
        if matches!(role, "face" | "od_rough" | "od_finish" | "od_profile") {
            let insert = decode_insert(insert_code);
            let tol_g = insert.get("tolerance_class").and_then(|v| v.as_str()) == Some("G");
            let clr_pos = insert
                .get("clearance_angle_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0)
                > 0.0;
            let sharp = row.get("edge_preparation").and_then(|v| v.as_str())
                == Some("sharp_ground_polished");
            return tol_g && clr_pos && sharp;
        }
        let code = insert_code.unwrap_or("").to_uppercase();
        if code.starts_with("MGMN") && (code.contains("-PM") || code.contains("-MM")) {
            return false;
        }
        return true;
    }
    if !declared_classes.contains(&resolved.name) {
        return false;
    }
    if resolved.name != "non_ferrous" {
        return true;
    }
    let full_scope = row.get("non_ferrous_scope").and_then(|v| v.as_str()) == Some("all");
    let sub = row.get("substrate").and_then(|v| v.as_str()).unwrap_or("");
    let axial = matches!(role, "drill" | "pilot_drill" | "center_drill" | "ream")
        && (sub.to_uppercase().starts_with("HSS") || sub.to_lowercase() == "carbide");
    let copper_alloy_bore = role == "bore" && is_copper_alloy_grade(&resolved.grade) && {
        let insert = decode_insert(insert_code);
        let clr_pos = insert
            .get("clearance_angle_deg")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            > 0.0;
        let explicit_cu = declarations.iter().any(|d| {
            matches!(
                d.trim().to_lowercase().as_str(),
                "brass" | "bronze" | "copper" | "non_ferrous"
            )
        });
        clr_pos || explicit_cu
    };
    full_scope || axial || copper_alloy_bore || resolved.cutting_grade.as_deref() == Some("aluminium")
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn map_from(v: Value) -> JsonMap<String, Value> {
        v.as_object().unwrap().clone()
    }

    #[test]
    fn brass_cw614n_matches_real_crib_iso_n_boring_bars_and_rejects_steel_only() {
        let brass = json!({"grade": "CW614N", "iso_group": "N"});

        // Market catalogue boring bar (CCMT09T304, ISO P/M/K/N, no non_ferrous_scope)
        let cat_bar = map_from(json!({
            "assembly_id": "bore_cat_s_d25_ccmt09",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CCMT09T304",
            "materials": ["aluminium", "brass", "copper", "non_ferrous", "steel"]
        }));
        assert!(materials_match(&cat_bar, &brass));

        // Procurable carbide boring bar (CCMT060204, materials includes aluminium)
        let carb_bar = map_from(json!({
            "assembly_id": "bore_carbide_d12",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CCMT060204",
            "materials": ["mild_steel", "steel", "stainless_steel", "cast_iron", "aluminium"]
        }));
        assert!(materials_match(&carb_bar, &brass));

        // Steel-only boring bar must still be rejected for CW614N brass
        let steel_bar = map_from(json!({
            "assembly_id": "bore_ccmt06_d8",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CCMT060204",
            "materials": ["mild_steel", "steel"]
        }));
        assert!(!materials_match(&steel_bar, &brass));

        // Negative-rake (0-deg clearance) insert declaring only aluminium must still be rejected
        let neg_bar = map_from(json!({
            "assembly_id": "bore_neg_cnmg",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CNMG120408",
            "materials": ["aluminium"]
        }));
        assert!(!materials_match(&neg_bar, &brass));
    }

    #[test]
    fn ptfe_plastic_matches_real_crib_positive_clearance_boring_bars_and_rejects_incompatible() {
        let ptfe = json!({"grade": "PTFE", "iso_group": "O"});
        let ptfe_teflon = json!({"grade": "PTFE (Teflon)", "iso_group": "O"});
        let ptfe_plain = json!("PTFE (Teflon)");
        assert_eq!(resolve_material(&ptfe_plain).unwrap().name, "plastic");

        // Real-crib ISO-N positive-clearance carbide boring bar (CCMT09T304)
        let cat_bar = map_from(json!({
            "assembly_id": "bore_cat_s_d25_ccmt09",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CCMT09T304",
            "materials": ["aluminium", "brass", "copper", "non_ferrous", "steel"]
        }));
        assert!(materials_match(&cat_bar, &ptfe));
        assert!(materials_match(&cat_bar, &ptfe_teflon));

        // Ground positive insert (CCGT060204) without sharp_ground_polished tag
        let ground_bar = map_from(json!({
            "assembly_id": "bore_ccgt06_d12",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CCGT060204",
            "materials": ["non_ferrous"]
        }));
        assert!(materials_match(&ground_bar, &ptfe));
        // Ground positive insert also allowed on abrasive glass-filled plastic
        let gf_nylon = json!({"grade": "PA66-GF30", "iso_group": "O"});
        assert!(materials_match(&ground_bar, &gf_nylon));
        // Unpolished pressed CCMT bar is NOT allowed on abrasive glass-filled plastic
        assert!(!materials_match(&cat_bar, &gf_nylon));

        // Steel-only boring bar must still be rejected for PTFE
        let steel_bar = map_from(json!({
            "assembly_id": "bore_ccmt06_d8",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CCMT060204",
            "materials": ["mild_steel", "steel"]
        }));
        assert!(!materials_match(&steel_bar, &ptfe));

        // Negative-rake (0-deg clearance) boring bar must still be rejected for PTFE
        let neg_bar = map_from(json!({
            "assembly_id": "bore_neg_cnmg",
            "role": "bore",
            "substrate": "carbide",
            "insert_code": "CNMG120408",
            "materials": ["non_ferrous", "plastic"]
        }));
        assert!(!materials_match(&neg_bar, &ptfe));

        // OD turning plastic strictness remains intact (still requires tol_g + clr_pos + sharp)
        let od_unpolished = map_from(json!({
            "assembly_id": "od_ccmt",
            "role": "od_rough",
            "substrate": "carbide",
            "insert_code": "CCMT09T304",
            "materials": ["plastic", "non_ferrous"]
        }));
        assert!(!materials_match(&od_unpolished, &ptfe));
    }
}
