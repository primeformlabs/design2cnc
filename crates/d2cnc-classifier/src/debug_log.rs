use std::sync::{Arc, RwLock};

use sc_py::{JsonMap, Value};

pub type StepListener = Arc<dyn Fn(&str) + Send + Sync>;

static STEP_LISTENER: RwLock<Option<StepListener>> = RwLock::new(None);

pub fn set_step_listener(listener: Option<StepListener>) {
    if let Ok(mut guard) = STEP_LISTENER.write() {
        *guard = listener;
    }
}

pub fn get_step_listener() -> Option<StepListener> {
    STEP_LISTENER.read().ok().and_then(|g| g.clone())
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct DebugLog {
    pub entries: Vec<JsonMap<String, Value>>,
}

impl DebugLog {
    pub fn new() -> Self {
        Self {
            entries: Vec::new(),
        }
    }

    // py: classifier/debug_log.py::DebugLog.add @ 5194343a5ec3
    pub fn add(&mut self, step: &str, message: &str, data: Option<JsonMap<String, Value>>) {
        let mut entry = JsonMap::new();
        entry.insert("step".to_string(), Value::String(step.to_string()));
        entry.insert("message".to_string(), Value::String(message.to_string()));
        if let Some(extra) = data {
            for (k, v) in extra {
                entry.insert(k, v);
            }
        }
        self.entries.push(entry);
        if let Some(listener) = get_step_listener() {
            listener(step);
        }
    }

    // py: classifier/debug_log.py::DebugLog.to_list @ d463b7c5622f
    pub fn to_list(&self) -> Vec<JsonMap<String, Value>> {
        self.entries.clone()
    }
}
