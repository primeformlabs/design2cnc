use sc_py::{JsonMap, Value};

pub const VERSION: &str = "lathe-status-scopes/v2";

// py: lathe_cam/status_scopes.py::preparation_inputs @ f2cea47943f4
pub fn preparation_inputs(inputs: Option<&Value>) -> Option<Vec<Value>> {
    let arr = inputs?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    let material = arr[0].clone();
    let stock = arr[1].clone();
    let mut setup = match &arr[2] {
        Value::Object(m) => m.clone(),
        _ => JsonMap::new(),
    };
    for key in [
        "threading",
        "threading_development",
        "thread_entry_strategy",
        "thread_candidate",
        "installed_thread_geometry",
    ] {
        setup.shift_remove(key);
    }
    if let Some(Value::Object(prov)) = setup.get_mut("field_provenance") {
        for key in [
            "thread_candidate",
            "threading_development",
            "thread_entry_strategy",
            "threading_json",
        ] {
            prov.shift_remove(key);
        }
    }
    Some(vec![material, stock, Value::Object(setup)])
}

// py: lathe_cam/status_scopes.py::scoped_status @ 823808927603
pub fn scoped_status(
    payload: &JsonMap<String, Value>,
    setup_input: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let empty_map = JsonMap::new();
    let config = payload
        .get("thread_configuration")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let prep = payload
        .get("intermediate_turning_stage")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let execution = payload
        .get("preparation_execution")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let threading = payload
        .get("thread_execution")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let target = config
        .get("target_geometry_verification")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let axis = payload
        .get("handoff")
        .and_then(|v| v.as_object())
        .and_then(|h| h.get("axis"))
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let axis_confirmed = axis.get("status").and_then(|v| v.as_str()) == Some("human_confirmed");

    let mut inputs: Vec<Value> = if axis_confirmed {
        Vec::new()
    } else {
        vec![Value::String(
            "spindle_axis_orientation_confirmation".to_string(),
        )]
    };
    inputs.push(Value::String(
        "preparation_workholding_and_access_confirmation".to_string(),
    ));

    let mut implementation: Vec<Value> = prep
        .get("missing_capabilities")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    if !execution.is_empty() {
        implementation = execution
            .get("missing_implementation")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        inputs = execution
            .get("missing_inputs")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
    }

    let make_row = |stage: &str, status: Value, scope: &str, comparison: Option<Value>| -> Value {
        let mut r = JsonMap::new();
        r.insert("stage".to_string(), Value::String(stage.to_string()));
        r.insert("status".to_string(), status);
        r.insert("scope".to_string(), Value::String(scope.to_string()));
        if let Some(cmp) = comparison {
            r.insert("comparison".to_string(), cmp);
        }
        Value::Object(r)
    };

    let target_status = if target.get("ok").map(is_truthy).unwrap_or(false) {
        Value::String("passed".to_string())
    } else {
        target
            .get("status")
            .cloned()
            .unwrap_or_else(|| Value::String("not_evaluated".to_string()))
    };
    let prep_status = prep
        .get("status")
        .cloned()
        .unwrap_or_else(|| Value::String("not_evaluated".to_string()));
    let exec_status = execution
        .get("status")
        .cloned()
        .unwrap_or_else(|| Value::String("not_evaluated".to_string()));
    let thread_status = threading
        .get("status")
        .cloned()
        .unwrap_or_else(|| Value::String("not_evaluated".to_string()));
    let complete_status = if threading
        .get("complete_part_verified")
        .map(is_truthy)
        .unwrap_or(false)
    {
        Value::String("passed".to_string())
    } else {
        Value::String("not_verified".to_string())
    };
    let final_cmp = threading
        .get("final_target_comparison")
        .cloned()
        .unwrap_or(Value::Null);

    let rows = vec![
        make_row(
            "Original STEP geometry inspection",
            target_status,
            "Source identity and valid original solid; not manufacturing approval.",
            None,
        ),
        make_row(
            "Intermediate preparation geometry",
            prep_status,
            "Containment and ordered geometric removal solids; original faces remain unfinished.",
            None,
        ),
        make_row(
            "Executable preparation toolpaths and simulation",
            exec_status,
            "Preparation only \u{2014} threads unfinished. Ordered cutter replay under explicit setup/envelope contract; synthetic evidence is not operator approval.",
            None,
        ),
        make_row(
            "Thread machining",
            thread_status,
            "Synchronized rough teaching IR, ruled cutter replay and independent NC reconstruction are implemented separately. Compatible tooling, pre-thread stock and access must pass. Thread finish and conformity remain unverified.",
            None,
        ),
        make_row(
            "Complete-part verification",
            complete_status,
            "Whole original STEP compared with accumulated stock; includes all threads and secondary features.",
            Some(final_cmp),
        ),
        make_row(
            "Machine readiness",
            Value::String("not_verified".to_string()),
            "No physical setup, controller, tooling or complete swept-clearance approval. Catalogue insert labels are not installed geometry.",
            None,
        ),
    ];

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String(VERSION.to_string()),
    );
    out.insert("stages".to_string(), Value::Array(rows));
    out.insert(
        "missing_implementation".to_string(),
        Value::Array(implementation),
    );
    out.insert("missing_operator_input".to_string(), Value::Array(inputs));
    out.insert(
        "axis_orientation_confirmed".to_string(),
        Value::Bool(axis_confirmed),
    );
    out.insert(
        "setup_values".to_string(),
        Value::Object(setup_input.cloned().unwrap_or_default()),
    );
    out.insert(
        "setup_values_scope".to_string(),
        Value::String(
            "Supplied setup choices/allowances are retained. They are not measured workholding or access confirmation."
                .to_string(),
        ),
    );
    out.insert(
        "manufacturing_specifications_required_for_geometry".to_string(),
        Value::Bool(false),
    );
    out.insert(
        "preparation_simulation_allowed".to_string(),
        Value::Bool(
            execution
                .get("simulation_eligible")
                .map(is_truthy)
                .unwrap_or(false),
        ),
    );
    out.insert(
        "preparation_teaching_nc_allowed".to_string(),
        Value::Bool(
            execution
                .get("teaching_nc_eligible")
                .map(is_truthy)
                .unwrap_or(false),
        ),
    );
    out.insert("executable_output_allowed".to_string(), Value::Bool(false));
    out
}

fn is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}
