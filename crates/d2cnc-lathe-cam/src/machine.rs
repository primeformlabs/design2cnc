//! Lathe machine profile registry with generic default preset and runtime shop-profile registration.

use std::collections::BTreeMap;
use std::sync::{Mutex, OnceLock};

use sc_py::{JsonMap, ScError, ScResult, Value};

pub const GENERIC_LATHE_ID: &str = "generic-lathe-250";

const GENERIC_LATHE_250_JSON: &[u8] =
    include_bytes!("../resources/machines/generic-lathe-250.json");

struct MachineRegistry {
    default_id: String,
    profiles: BTreeMap<String, Vec<u8>>,
    cache: BTreeMap<String, JsonMap<String, Value>>,
}

fn registry() -> &'static Mutex<MachineRegistry> {
    static REG: OnceLock<Mutex<MachineRegistry>> = OnceLock::new();
    REG.get_or_init(|| {
        let mut profiles = BTreeMap::new();
        profiles.insert(GENERIC_LATHE_ID.to_string(), GENERIC_LATHE_250_JSON.to_vec());
        Mutex::new(MachineRegistry {
            default_id: GENERIC_LATHE_ID.to_string(),
            profiles,
            cache: BTreeMap::new(),
        })
    })
}

/// Register a custom lathe machine profile JSON (e.g. shop-specific machine) at runtime.
pub fn register_machine_profile(machine_id: &str, json_bytes: &[u8]) {
    let mut reg = registry().lock().unwrap();
    reg.profiles.insert(machine_id.to_string(), json_bytes.to_vec());
    reg.cache.remove(machine_id);
}

/// Override the default machine ID used when no explicit machine profile is specified.
pub fn set_default_machine_id(machine_id: &str) {
    let mut reg = registry().lock().unwrap();
    reg.default_id = machine_id.to_string();
}

/// Return the currently configured default machine ID (`"generic-lathe-250"` unless overridden).
pub fn default_machine_id() -> String {
    registry().lock().unwrap().default_id.clone()
}

pub fn load_machine(machine_id: &str) -> ScResult<JsonMap<String, Value>> {
    let raw_bytes = {
        let reg = registry().lock().unwrap();
        if let Some(cached) = reg.cache.get(machine_id) {
            return Ok(cached.clone());
        }
        if let Some(bytes) = reg.profiles.get(machine_id) {
            bytes.clone()
        } else {
            return Err(ScError::FileNotFoundError(format!(
                "Unknown lathe machine profile: {machine_id}"
            )));
        }
    };

    let parsed: Value = serde_json::from_slice(&raw_bytes)?;
    let mut data = match parsed {
        Value::Object(m) => m,
        _ => {
            return Err(ScError::ValueError(format!(
                "Machine profile {machine_id} is not a JSON object"
            )))
        }
    };

    let catalogue: Vec<Value> = data
        .get("catalogue_assemblies")
        .and_then(|v| v.as_array())
        .filter(|a| !a.is_empty())
        .or_else(|| {
            data.get("assemblies")
                .and_then(|v| v.as_array())
                .filter(|a| !a.is_empty())
        })
        .cloned()
        .unwrap_or_default();

    data.insert(
        "catalogue_assemblies".to_string(),
        Value::Array(catalogue.clone()),
    );
    data.insert("assemblies".to_string(), Value::Array(catalogue.clone()));

    if !data.contains_key("installed_tooling") {
        let installed: Vec<Value> = catalogue
            .iter()
            .map(|row| {
                let mut geom_off = JsonMap::new();
                geom_off.insert("x_diameter_mm".to_string(), Value::Null);
                geom_off.insert("z_mm".to_string(), Value::Null);
                let mut wear_off = JsonMap::new();
                wear_off.insert("x_diameter_mm".to_string(), Value::Null);
                wear_off.insert("z_mm".to_string(), Value::Null);
                let mut rec = JsonMap::new();
                rec.insert(
                    "catalogue_assembly_id".to_string(),
                    row.as_object()
                        .and_then(|m| m.get("assembly_id"))
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                rec.insert("station".to_string(), Value::Null);
                rec.insert("projection_mm".to_string(), Value::Null);
                rec.insert("geometry_offset".to_string(), Value::Object(geom_off));
                rec.insert("wear_offset".to_string(), Value::Object(wear_off));
                rec.insert(
                    "status".to_string(),
                    Value::String("not_installed_or_measured".to_string()),
                );
                Value::Object(rec)
            })
            .collect();
        data.insert("installed_tooling".to_string(), Value::Array(installed));
    }

    registry()
        .lock()
        .unwrap()
        .cache
        .insert(machine_id.to_string(), data.clone());
    Ok(data)
}

pub fn list_machines() -> ScResult<Vec<JsonMap<String, Value>>> {
    let entries: Vec<(String, Vec<u8>)> = {
        let reg = registry().lock().unwrap();
        reg.profiles
            .iter()
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect()
    };
    let mut machines = Vec::with_capacity(entries.len());
    for (stem, raw_bytes) in entries {
        let parsed: Value = serde_json::from_slice(&raw_bytes)?;
        let data = parsed.as_object().cloned().unwrap_or_default();
        let label = data
            .get("label")
            .filter(|v| !v.is_null())
            .cloned()
            .or_else(|| data.get("model").cloned())
            .unwrap_or(Value::Null);
        let env_ok = envelope_verified(&data);
        let mut item = JsonMap::new();
        item.insert("id".to_string(), Value::String(stem));
        item.insert(
            "machine_id".to_string(),
            data.get("machine_id").cloned().unwrap_or(Value::Null),
        );
        item.insert("label".to_string(), label);
        item.insert(
            "type".to_string(),
            data.get("type").cloned().unwrap_or(Value::Null),
        );
        item.insert("envelope_verified".to_string(), Value::Bool(env_ok));
        machines.push(item);
    }
    Ok(machines)
}

pub fn envelope_verified(machine: &JsonMap<String, Value>) -> bool {
    let Some(env) = machine.get("envelope").and_then(|v| v.as_object()) else {
        return false;
    };
    if env.get("verified").and_then(|v| v.as_bool()) == Some(true) {
        return true;
    }
    for key in [
        "max_turning_diameter_mm",
        "max_turning_length_mm",
        "spindle_bore_mm",
    ] {
        let ok = env
            .get(key)
            .and_then(|v| v.as_f64())
            .is_some_and(|n| n > 0.0);
        if !ok {
            return false;
        }
    }
    true
}
