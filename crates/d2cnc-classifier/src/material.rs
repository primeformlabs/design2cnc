use serde::{Deserialize, Serialize};

use sc_py::{JsonMap, ScError, ScResult, Value};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MaterialType {
    #[serde(rename = "mild_steel")]
    MILD_STEEL,
    #[serde(rename = "stainless_steel")]
    STAINLESS_STEEL,
    #[serde(rename = "high_strength_steel")]
    HIGH_STRENGTH_STEEL,
    #[serde(rename = "aluminium")]
    ALUMINIUM,
}

impl MaterialType {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::MILD_STEEL => "mild_steel",
            Self::STAINLESS_STEEL => "stainless_steel",
            Self::HIGH_STRENGTH_STEEL => "high_strength_steel",
            Self::ALUMINIUM => "aluminium",
        }
    }

    pub fn from_value(value: &str) -> ScResult<Self> {
        match value {
            "mild_steel" => Ok(Self::MILD_STEEL),
            "stainless_steel" => Ok(Self::STAINLESS_STEEL),
            "high_strength_steel" => Ok(Self::HIGH_STRENGTH_STEEL),
            "aluminium" => Ok(Self::ALUMINIUM),
            other => Err(ScError::ValueError(format!(
                "'{other}' is not a valid MaterialType"
            ))),
        }
    }
}

impl std::fmt::Display for MaterialType {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TensileRange {
    pub min: i64,
    pub max: i64,
    pub typical: i64,
}

pub fn material_tensile_strength(material: MaterialType) -> TensileRange {
    match material {
        MaterialType::MILD_STEEL => TensileRange {
            min: 400,
            max: 500,
            typical: 450,
        },
        MaterialType::STAINLESS_STEEL => TensileRange {
            min: 515,
            max: 620,
            typical: 570,
        },
        MaterialType::HIGH_STRENGTH_STEEL => TensileRange {
            min: 700,
            max: 2000,
            typical: 1000,
        },
        MaterialType::ALUMINIUM => TensileRange {
            min: 290,
            max: 310,
            typical: 300,
        },
    }
}

pub fn material_k_factor(material: MaterialType) -> f64 {
    match material {
        MaterialType::MILD_STEEL => 0.44,
        MaterialType::STAINLESS_STEEL => 0.38,
        MaterialType::HIGH_STRENGTH_STEEL => 0.33,
        MaterialType::ALUMINIUM => 0.35,
    }
}

pub fn material_display_name(material: MaterialType) -> &'static str {
    match material {
        MaterialType::MILD_STEEL => "Mild Steel (CR/HR)",
        MaterialType::STAINLESS_STEEL => "Stainless Steel (SS304/316)",
        MaterialType::HIGH_STRENGTH_STEEL => "High-Strength Steel",
        MaterialType::ALUMINIUM => "Aluminium",
    }
}

// py: classifier/material.py::zero_radius_assumed_ratio @ 86160a506c5d
pub fn zero_radius_assumed_ratio(material_type: &str) -> Option<f64> {
    let parsed = match MaterialType::from_value(material_type) {
        Ok(m) => m,
        Err(_) => return None,
    };
    match parsed {
        MaterialType::MILD_STEEL => Some(1.0),
        MaterialType::STAINLESS_STEEL => Some(1.5),
        MaterialType::ALUMINIUM => Some(1.5),
        MaterialType::HIGH_STRENGTH_STEEL => None,
    }
}

// py: classifier/material.py::get_k_factor @ b17429ccd38f
pub fn get_k_factor(material_type: &str) -> f64 {
    let parsed = match MaterialType::from_value(material_type) {
        Ok(m) => m,
        Err(_) => MaterialType::MILD_STEEL,
    };
    material_k_factor(parsed)
}

// py: classifier/material.py::get_material_tensile_mpa @ 4e92008f65fb
pub fn get_material_tensile_mpa(material_type: &str, use_max: bool) -> ScResult<f64> {
    let parsed = MaterialType::from_value(material_type)?;
    let props = material_tensile_strength(parsed);
    let selected = if use_max { props.max } else { props.typical };
    Ok(selected as f64)
}

// py: classifier/material.py::get_material_info @ a09731ec3e7e
pub fn get_material_info(material_type: &str) -> ScResult<JsonMap<String, Value>> {
    let parsed = MaterialType::from_value(material_type)?;
    let props = material_tensile_strength(parsed);
    let mut tensile_map = JsonMap::new();
    tensile_map.insert("min".to_string(), Value::Number(props.min.into()));
    tensile_map.insert("max".to_string(), Value::Number(props.max.into()));
    tensile_map.insert("typical".to_string(), Value::Number(props.typical.into()));

    let mut info = JsonMap::new();
    info.insert(
        "type".to_string(),
        Value::String(parsed.as_str().to_string()),
    );
    info.insert(
        "display_name".to_string(),
        Value::String(material_display_name(parsed).to_string()),
    );
    info.insert("tensile_mpa".to_string(), Value::Object(tensile_map));
    Ok(info)
}
