//! Standalone sheet-metal analysis worker (keeps OCC out of Streamlit; D8 JSON worker).

use std::path::Path;

use sc_py::{JsonMap, Value};

use crate::sheet_metal::{
    build_sheet_metal_analysis_from_step_inprocess, refresh_blank_flat_pattern_inprocess,
};

// py: classifier/sheet_metal_worker.py::main @ 2d57fb3b06a2
pub fn main(argv: Option<&[String]>) -> i32 {
    let owned_args: Vec<String>;
    let args: &[String] = match argv {
        Some(a) => a,
        None => {
            owned_args = std::env::args().skip(1).collect();
            &owned_args
        }
    };
    if args.len() < 3 {
        eprintln!(
            "usage: python -m classifier.sheet_metal_worker <analyze|refresh> <step-path> <output-pkl> \
             [blank-id | assumed-radius-json]"
        );
        return 2;
    }
    let mode = args[0].as_str();
    let step_path = Path::new(&args[1]);
    let output_path = Path::new(&args[2]);

    let payload: Value = if mode == "analyze" {
        let assumed: Option<JsonMap<String, Value>> = if args.len() > 3 {
            match serde_json::from_str::<Value>(&args[3]) {
                Ok(Value::Object(map)) => Some(map),
                Ok(Value::Null) => None,
                Ok(_) => None,
                Err(exc) => {
                    eprintln!("invalid assumed-radius-json: {exc}");
                    return 2;
                }
            }
        } else {
            None
        };
        match build_sheet_metal_analysis_from_step_inprocess(step_path, assumed.as_ref()) {
            Ok(result) => Value::Object(result),
            Err(exc) => {
                eprintln!("{exc}");
                return 1;
            }
        }
    } else if mode == "refresh" {
        if args.len() < 4 {
            eprintln!("refresh requires blank-id");
            return 2;
        }
        match refresh_blank_flat_pattern_inprocess(step_path, &args[3]) {
            Ok(Some(preview)) => Value::Object(preview),
            Ok(None) => Value::Null,
            Err(exc) => {
                eprintln!("{exc}");
                return 1;
            }
        }
    } else {
        eprintln!("unknown mode: {mode}");
        return 2;
    };

    match serde_json::to_vec(&payload) {
        Ok(bytes) => {
            if let Err(exc) = std::fs::write(output_path, bytes) {
                eprintln!("failed to write worker output: {exc}");
                return 1;
            }
            0
        }
        Err(exc) => {
            eprintln!("failed to serialize worker output: {exc}");
            return 1;
        }
    }
}
