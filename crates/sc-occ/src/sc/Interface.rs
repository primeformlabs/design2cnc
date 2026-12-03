//! Pure-Rust `OCC.Core.Interface` (`Interface_Static`) configuration registry.

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use std::collections::HashMap;
use std::sync::{Mutex, OnceLock};

struct StaticStore {
    cvals: HashMap<String, String>,
    ivals: HashMap<String, i32>,
    rvals: HashMap<String, f64>,
}

fn store() -> &'static Mutex<StaticStore> {
    static STORE: OnceLock<Mutex<StaticStore>> = OnceLock::new();
    STORE.get_or_init(|| {
        let mut cvals = HashMap::new();
        cvals.insert("write.step.unit".into(), "MM".into());
        cvals.insert("xstep.cascade.unit".into(), "MM".into());
        cvals.insert("write.step.schema".into(), "AP214IS".into());
        let mut ivals = HashMap::new();
        ivals.insert("read.step.product.mode".into(), 1);
        ivals.insert("read.step.shape.repr".into(), 1);
        Mutex::new(StaticStore {
            cvals,
            ivals,
            rvals: HashMap::new(),
        })
    })
}

pub struct Interface_Static;

impl Interface_Static {
    pub fn SetCVal(name: &str, val: &str) -> OccResult<bool> {
        store()
            .lock()
            .unwrap()
            .cvals
            .insert(name.to_string(), val.to_string());
        Ok(true)
    }

    pub fn CVal(name: &str) -> OccResult<String> {
        Ok(store()
            .lock()
            .unwrap()
            .cvals
            .get(name)
            .cloned()
            .unwrap_or_default())
    }

    pub fn SetIVal(name: &str, val: i32) -> OccResult<bool> {
        store().lock().unwrap().ivals.insert(name.to_string(), val);
        Ok(true)
    }

    pub fn IVal(name: &str) -> OccResult<i32> {
        Ok(store()
            .lock()
            .unwrap()
            .ivals
            .get(name)
            .copied()
            .unwrap_or(0))
    }

    pub fn SetRVal(name: &str, val: f64) -> OccResult<bool> {
        store().lock().unwrap().rvals.insert(name.to_string(), val);
        Ok(true)
    }

    pub fn RVal(name: &str) -> OccResult<f64> {
        Ok(store()
            .lock()
            .unwrap()
            .rvals
            .get(name)
            .copied()
            .unwrap_or(0.0))
    }
}
