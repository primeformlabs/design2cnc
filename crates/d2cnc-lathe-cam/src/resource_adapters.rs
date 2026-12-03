//! Pure adapters into common resources; unknown data never becomes approval.
//! Ported 1:1 from `lathe_cam/resource_adapters.py`.

use sc_py::{IndexMap, IndexSet, JsonMap, ScResult, Value};

use crate::cam_contracts::ManufacturingJob;
use crate::cam_resources::{
    declared, finite, finite_opt, finite_tree, identity, DeclaredValue, FrameContract,
    FrameRegistration, FrameRelation, GeometryDescription, MachineAxis, MachineContract,
    ManufacturingResources, OperationResources, SourceRecord, ToolContract, ToolInstallation,
    RESOURCE_SCHEMA,
};
use crate::frame_contracts::validate_frames;
use crate::motion_contracts::{
    adapt_local_preparation_motion, adapt_preparation_motion, adapt_thread_motion,
    adapt_turning_motion,
};

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn val_to_str(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => "None".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Some(other) => other.to_string(),
    }
}

fn opt_str(map: &JsonMap<String, Value>, key: &str) -> Option<String> {
    map.get(key)
        .and_then(Value::as_str)
        .map(ToString::to_string)
}

// py: lathe_cam/resource_adapters.py::adapt_machine @ 77cae403f963
pub fn adapt_machine(
    machine: Option<&JsonMap<String, Value>>,
    machine_id: Option<&str>,
) -> MachineContract {
    let row: JsonMap<String, Value> = match machine.filter(|m| !m.is_empty()) {
        Some(m) => m.clone(),
        None => {
            let mut m = JsonMap::new();
            m.insert(
                "machine_id".to_string(),
                machine_id.map(Value::from).unwrap_or(Value::Null),
            );
            m
        }
    };
    let empty = JsonMap::new();
    let env = row
        .get("envelope")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let verification = env
        .get("field_verification")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let prop = |key: &str, unit: Option<&str>| -> DeclaredValue {
        let basis = verification
            .get(key)
            .and_then(Value::as_str)
            .unwrap_or("legacy_machine_profile");
        declared(
            env.get(key).cloned(),
            unit,
            Some(basis),
            Some(&format!("machine.envelope.{key}")),
            None,
        )
    };
    let mut axes: Vec<MachineAxis> = Vec::new();
    for name in ["X", "Z"] {
        let key = format!("{}_travel_mm", name.to_lowercase());
        if env.contains_key(&key) {
            axes.push(MachineAxis {
                name: name.to_string(),
                kind: "linear".to_string(),
                unit: "mm".to_string(),
                travel: prop(&key, Some("mm")),
                minimum: DeclaredValue::default(),
                maximum: DeclaredValue::default(),
            });
        }
    }
    // Future profiles can declare arbitrary axes without adding machine-name logic.
    if let Some(axis_list) = row.get("axes").and_then(Value::as_array) {
        for axis_val in axis_list {
            let Some(axis) = axis_val.as_object() else {
                continue;
            };
            let name = axis.get("name").and_then(Value::as_str).unwrap_or("");
            if !axes.iter().any(|a| a.name == name) {
                let unit = axis
                    .get("unit")
                    .and_then(Value::as_str)
                    .unwrap_or("unknown");
                let kind = axis
                    .get("kind")
                    .and_then(Value::as_str)
                    .unwrap_or("unknown");
                axes.push(MachineAxis {
                    name: name.to_string(),
                    kind: kind.to_string(),
                    unit: unit.to_string(),
                    travel: declared(axis.get("travel").cloned(), Some(unit), None, None, None),
                    minimum: declared(axis.get("minimum").cloned(), Some(unit), None, None, None),
                    maximum: declared(axis.get("maximum").cloned(), Some(unit), None, None, None),
                });
            }
        }
    }
    let capabilities = row
        .get("capabilities")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let mut cap_keys: Vec<String> = vec![
        "turning",
        "live_tool_spindle",
        "indexed_c_axis",
        "continuous_c_axis",
        "y_axis",
        "b_axis",
        "subspindle",
        "spindle_synchronization",
    ]
    .into_iter()
    .map(ToString::to_string)
    .collect();
    for k in capabilities.keys() {
        if !cap_keys.contains(k) {
            cap_keys.push(k.clone());
        }
    }
    cap_keys.sort();
    // Neither the name "turning centre" nor thread teaching IR establishes C/Y/live tooling.
    let mut caps: IndexMap<String, DeclaredValue> = IndexMap::new();
    for k in cap_keys {
        let src = format!("machine.capabilities.{k}");
        caps.insert(
            k.clone(),
            declared(capabilities.get(&k).cloned(), None, None, Some(&src), None),
        );
    }

    let mut spindles: IndexMap<String, IndexMap<String, DeclaredValue>> = IndexMap::new();
    let mut main_spindle = IndexMap::new();
    main_spindle.insert("max_rpm".to_string(), prop("max_spindle_rpm", Some("rpm")));
    main_spindle.insert("power_kw".to_string(), prop("spindle_power_kw", Some("kW")));
    spindles.insert("main".to_string(), main_spindle);
    if let Some(sp_map) = row.get("spindles").and_then(Value::as_object) {
        for (name, sp_val) in sp_map {
            if let Some(spindle) = sp_val.as_object() {
                let mut entry = IndexMap::new();
                for (k, v) in spindle {
                    let unit = if k.ends_with("rpm") {
                        Some("rpm")
                    } else {
                        None
                    };
                    let src = format!("machine.spindles.{name}.{k}");
                    entry.insert(
                        k.clone(),
                        declared(Some(v.clone()), unit, None, Some(&src), None),
                    );
                }
                spindles.insert(name.clone(), entry);
            }
        }
    }

    let mut env_out: IndexMap<String, DeclaredValue> = IndexMap::new();
    for k in env.keys() {
        if k != "field_verification" {
            let unit = if k.ends_with("_mm") { Some("mm") } else { None };
            env_out.insert(k.clone(), prop(k, unit));
        }
    }

    let mut turret_out: IndexMap<String, DeclaredValue> = IndexMap::new();
    if let Some(turret) = row.get("turret").and_then(Value::as_object) {
        for (k, v) in turret {
            let src = format!("machine.turret.{k}");
            turret_out.insert(
                k.clone(),
                declared(Some(v.clone()), None, None, Some(&src), None),
            );
        }
    }

    let mut controller_out: IndexMap<String, DeclaredValue> = IndexMap::new();
    for k in [
        "default_post_dialect",
        "controller_families",
        "controller_confirmed",
        "controller_notes",
    ] {
        let src = format!("machine.{k}");
        controller_out.insert(
            k.to_string(),
            declared(row.get(k).cloned(), None, None, Some(&src), None),
        );
    }

    let out_machine_id = if row.contains_key("machine_id") {
        row.get("machine_id")
            .and_then(Value::as_str)
            .map(ToString::to_string)
    } else {
        machine_id.map(ToString::to_string)
    };
    let kinematics = declared(
        row.get("kinematics").cloned(),
        None,
        None,
        Some("machine.kinematics"),
        None,
    );
    MachineContract {
        machine_id: out_machine_id,
        axes,
        capabilities: caps,
        envelope: env_out,
        spindles,
        turret: turret_out,
        controller: controller_out,
        source: SourceRecord::capture(&Value::Object(row), "pipeline.machine"),
        kinematics,
    }
}

// py: lathe_cam/resource_adapters.py::adapt_tool @ 693b5ce98d2d
pub fn adapt_tool(
    record: &JsonMap<String, Value>,
    source_path: &str,
    basis: &str,
    machine: Option<&JsonMap<String, Value>>,
    field_states: Option<&JsonMap<String, Value>>,
) -> ToolContract {
    let mut row: JsonMap<String, Value> = record
        .get("inventory")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    for (k, v) in record {
        row.insert(k.clone(), v.clone());
    }
    let aid = opt_str(&row, "assembly_id");
    let mut id_payload = JsonMap::new();
    id_payload.insert("record".to_string(), Value::Object(record.clone()));
    id_payload.insert("basis".to_string(), Value::from(basis));
    let aid_label = match row.get("assembly_id") {
        Some(v) if value_is_truthy(v) => val_to_str(Some(v)),
        _ => "unresolved".to_string(),
    };
    let tid = format!("tool:{aid_label}:{}", identity(&Value::Object(id_payload)));
    let frame_id = format!("{tid}:local");

    let prop = |name: &str, unit: Option<&str>| -> DeclaredValue {
        let value = row.get(name).cloned();
        let state = if let (Some(fs), Some(v)) = (field_states, value.as_ref()) {
            if !v.is_null() {
                fs.get(name).and_then(Value::as_str)
            } else {
                None
            }
        } else {
            None
        };
        let src = format!("{source_path}.{name}");
        declared(value, unit, Some(basis), Some(&src), state)
    };
    let unit = |name: &str| -> Option<&'static str> {
        if name.ends_with("_deg") {
            Some("deg")
        } else if name.ends_with("_mm") || matches!(name, "cutting_polygon" | "bodies") {
            Some("mm")
        } else {
            None
        }
    };

    let cutting_fields = [
        "nose_radius_mm",
        "radius_mm",
        "tip_radius_mm",
        "groove_width_mm",
        "drill_dia_mm",
        "angle_deg",
        "profile_zr_mm",
        "cutting_polygon",
        "tip_length_mm",
        "construction",
        "declared_tip_flat_mm",
        "measurement_uncertainty_mm",
        "profile_error_mm",
        "cutting_boundary_reference",
        "rounded_insert_core_zr_mm",
    ];
    let has_poly = row.get("profile_zr_mm").is_some_and(value_is_truthy)
        || row.get("cutting_polygon").is_some_and(value_is_truthy);
    let cutting_repr = if row
        .get("rounded_insert_core_zr_mm")
        .is_some_and(|v| !v.is_null())
    {
        "rounded_polygon_zr"
    } else if record.get("kind").and_then(Value::as_str) == Some("nose")
        && row.get("nose_radius_mm").is_some_and(|v| !v.is_null())
        && !has_poly
    {
        "circle_zr"
    } else if has_poly {
        "polygon_zr"
    } else {
        "declared_parameters_only"
    };
    let mut cutting_params = IndexMap::new();
    for k in cutting_fields {
        cutting_params.insert(k.to_string(), prop(k, unit(k)));
    }
    let cutting = GeometryDescription {
        representation: cutting_repr.to_string(),
        frame_id: frame_id.clone(),
        parameters: cutting_params,
        artifact_ref: None,
    };

    let noncutting_repr = if row.get("holder_zr_mm").is_some_and(value_is_truthy)
        || row.get("bodies").is_some_and(value_is_truthy)
    {
        "polygons_zr"
    } else {
        "unknown"
    };
    let mut noncutting_params = IndexMap::new();
    for k in ["holder_zr_mm", "bodies", "bar_od_mm", "reach_mm"] {
        noncutting_params.insert(k.to_string(), prop(k, unit(k)));
    }
    let noncutting = GeometryDescription {
        representation: noncutting_repr.to_string(),
        frame_id,
        parameters: noncutting_params,
        artifact_ref: None,
    };

    let mut reference: Option<Value> = row
        .get("ir_reference")
        .filter(|v| value_is_truthy(v))
        .or_else(|| {
            row.get("z_program_reference")
                .filter(|v| value_is_truthy(v))
        })
        .or_else(|| row.get("reference_point").filter(|v| value_is_truthy(v)))
        .cloned();
    match record.get("kind").and_then(Value::as_str) {
        Some("nose") => reference = Some(Value::from("nose_centre")),
        Some("drill") => reference = Some(Value::from("drill_tip")),
        _ => {
            if reference.is_none() {
                let role_s = row.get("role").and_then(Value::as_str).unwrap_or("");
                if role_s.starts_with("thread")
                    && record.get("profile_zr_mm").is_some_and(value_is_truthy)
                {
                    reference = Some(Value::from("thread_tip"));
                }
            }
        }
    }

    let mut installations: Vec<ToolInstallation> = Vec::new();
    // Synthetic cutter geometry cannot inherit installed status from an assembly label.
    let synthetic = record.get("basis").and_then(Value::as_str) == Some("synthetic_geometry_tool")
        || matches!(basis, "synthetic" | "development" | "diagnostic");
    if let Some(inst_list) = machine
        .and_then(|m| m.get("installed_tooling"))
        .and_then(Value::as_array)
    {
        for (index, inst_val) in inst_list.iter().enumerate() {
            let Some(installed) = inst_val.as_object() else {
                continue;
            };
            let matches_aid = !synthetic
                && aid.as_deref().is_some_and(|s| !s.is_empty())
                && installed
                    .get("catalogue_assembly_id")
                    .and_then(Value::as_str)
                    == aid.as_deref();
            if matches_aid {
                let path = format!("machine.installed_tooling[{index}]");
                let measured = |key: &str, u: Option<&str>| -> DeclaredValue {
                    declared(
                        installed.get(key).cloned(),
                        u,
                        Some("installation_record_not_approval"),
                        Some(&format!("{path}.{key}")),
                        None,
                    )
                };
                installations.push(ToolInstallation {
                    machine_id: machine.and_then(|m| opt_str(m, "machine_id")),
                    station: measured("station", None),
                    projection: measured("projection_mm", Some("mm")),
                    geometry_offset: measured("geometry_offset", Some("mm; X diameter")),
                    wear_offset: measured("wear_offset", Some("mm; X diameter")),
                    status: measured("status", None),
                    source: SourceRecord::capture(inst_val, &path),
                });
            }
        }
    }

    let mut missing_set: IndexSet<String> = IndexSet::new();
    let raw_missing = row
        .get("missing_specifications")
        .filter(|v| value_is_truthy(v))
        .or_else(|| row.get("missing_evidence").filter(|v| value_is_truthy(v)));
    if let Some(arr) = raw_missing.and_then(Value::as_array) {
        for item in arr {
            if let Some(s) = item.as_str() {
                missing_set.insert(s.to_string());
            }
        }
    }
    if reference.is_none() {
        missing_set.insert("reference_point".to_string());
    }
    if noncutting.representation == "unknown" {
        missing_set.insert("noncutting_geometry".to_string());
    }
    if installations.is_empty() {
        missing_set.insert("installation_measurements".to_string());
    }
    let mut missing: Vec<String> = missing_set.into_iter().collect();
    missing.sort();

    let role = row
        .get("role")
        .filter(|v| value_is_truthy(v))
        .and_then(Value::as_str)
        .map(ToString::to_string)
        .or_else(|| {
            row.get("side")
                .filter(|v| value_is_truthy(v))
                .and_then(Value::as_str)
                .map(|s| format!("thread_{s}"))
        });

    let mut mounting = IndexMap::new();
    for k in [
        "orientation",
        "mounting",
        "station_hint",
        "socket",
        "projection_mm",
        "turret_station",
        "centre_height_mm",
    ] {
        mounting.insert(k.to_string(), prop(k, unit(k)));
    }
    let mut limits = IndexMap::new();
    for k in [
        "min_bore_mm",
        "max_depth_mm",
        "reach_mm",
        "pitch_range_mm",
        "maximum_doc",
        "maximum_feed",
        "max_rpm",
        "coolant_requirements",
        "manufacturer_cutting_ranges",
    ] {
        limits.insert(k.to_string(), prop(k, unit(k)));
    }

    ToolContract {
        tool_id: tid,
        assembly_id: aid,
        role,
        cutting,
        noncutting,
        mounting,
        limits,
        materials: prop("materials", None),
        reference_point: declared(reference, None, Some(basis), Some(source_path), None),
        physical_evidence: prop("physical_evidence", None),
        source: SourceRecord::capture(&Value::Object(record.clone()), source_path),
        installations,
        missing,
    }
}

// py: lathe_cam/resource_adapters.py::_axis_frame @ 9f0cc03b053b
pub fn _axis_frame(
    frame_id: &str,
    origin: Option<&Value>,
    direction: Option<&Value>,
    path: &str,
    u: Option<&Value>,
    v: Option<&Value>,
) -> FrameContract {
    let mut params = IndexMap::new();
    for (k, val) in [
        ("origin", origin),
        ("direction", direction),
        ("radial_u", u),
        ("radial_v", v),
    ] {
        params.insert(
            k.to_string(),
            declared(
                val.cloned(),
                if k == "origin" { Some("mm") } else { None },
                None,
                Some(path),
                None,
            ),
        );
    }
    let mut src_obj = JsonMap::new();
    src_obj.insert("origin".to_string(), origin.cloned().unwrap_or(Value::Null));
    src_obj.insert(
        "direction".to_string(),
        direction.cloned().unwrap_or(Value::Null),
    );
    src_obj.insert("u".to_string(), u.cloned().unwrap_or(Value::Null));
    src_obj.insert("v".to_string(), v.cloned().unwrap_or(Value::Null));
    let state = if u.is_some_and(|x| !x.is_null()) && v.is_some_and(|x| !x.is_null()) {
        "declared"
    } else {
        "partial"
    };
    // A spindle line alone has no azimuth. No arbitrary 3D basis is chosen here.
    FrameContract {
        frame_id: frame_id.to_string(),
        coordinate_system: "spindle_meridian".to_string(),
        parent_id: Some("original_step".to_string()),
        to_parent: Some(FrameRelation {
            kind: "spindle_axis_basis".to_string(),
            state: state.to_string(),
            matrix: None,
            parameters: params,
        }),
        linear_unit: "mm".to_string(),
        angular_unit: "deg".to_string(),
        source: Some(SourceRecord::capture(&Value::Object(src_obj), path)),
    }
}

// py: lathe_cam/resource_adapters.py::build_resources @ 9c5a69cd6134
pub fn build_resources(
    job: &ManufacturingJob,
    payload: &JsonMap<String, Value>,
    machine: Option<&JsonMap<String, Value>>,
) -> ScResult<ManufacturingResources> {
    let empty = JsonMap::new();
    let payload_machine_id = payload.get("machine_id").and_then(Value::as_str);
    let mut resources = ManufacturingResources {
        machine: Some(adapt_machine(machine, payload_machine_id)),
        ..ManufacturingResources::default()
    };
    resources.frames.push(FrameContract {
        frame_id: "original_step".to_string(),
        coordinate_system: "cartesian".to_string(),
        parent_id: None,
        to_parent: None,
        linear_unit: "mm".to_string(),
        angular_unit: "deg".to_string(),
        source: None,
    });
    let profile = payload
        .get("profile")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    resources.frames.push(_axis_frame(
        "turning_spindle",
        profile.get("axis_origin"),
        profile.get("axis_direction"),
        "profile.axis",
        None,
        None,
    ));
    let prep = payload
        .get("preparation_execution")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let thread = payload
        .get("thread_execution")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let contract = prep
        .get("contract")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let params = thread
        .get("regions")
        .and_then(Value::as_array)
        .and_then(|arr| {
            arr.iter().filter_map(Value::as_object).find_map(|r| {
                r.get("geometry_parameters")
                    .filter(|v| value_is_truthy(v))
                    .and_then(Value::as_object)
            })
        })
        .unwrap_or(&empty);
    let axis = params
        .get("axis")
        .filter(|v| value_is_truthy(v))
        .and_then(Value::as_object)
        .or_else(|| {
            prep.get("axis")
                .filter(|v| value_is_truthy(v))
                .and_then(Value::as_object)
        })
        .unwrap_or(&empty);
    resources.frames.push(_axis_frame(
        "original_spindle",
        axis.get("origin"),
        axis.get("direction"),
        "preparation_execution.axis / thread_execution.regions.geometry_parameters",
        params.get("frame_u"),
        params.get("frame_v"),
    ));
    if let Some(setups) = contract.get("setups").and_then(Value::as_array) {
        for (index, setup_val) in setups.iter().enumerate() {
            let setup = setup_val.as_object().unwrap_or(&empty);
            let sid = format!("preparation:setup:{index}");
            let fid = format!("{sid}:program_frame");
            resources.setup_frames.insert(sid, fid.clone());
            let mut values = IndexMap::new();
            values.insert(
                "z_sign".to_string(),
                declared(setup.get("sign").cloned(), None, None, None, None),
            );
            values.insert(
                "origin_z_mm".to_string(),
                declared(
                    setup.get("origin_z_mm").cloned(),
                    Some("mm"),
                    None,
                    None,
                    None,
                ),
            );
            let sign_ok = setup
                .get("sign")
                .and_then(Value::as_f64)
                .is_some_and(|s| s == -1.0 || s == 1.0);
            let origin_ok = setup.get("origin_z_mm").is_some_and(finite);
            let state = if sign_ok && origin_ok {
                "declared"
            } else {
                "unresolved"
            };
            resources.frames.push(FrameContract {
                frame_id: fid,
                coordinate_system: "spindle_meridian".to_string(),
                parent_id: Some("original_spindle".to_string()),
                to_parent: Some(FrameRelation {
                    kind: "axial_setup".to_string(),
                    state: state.to_string(),
                    matrix: None,
                    parameters: values,
                }),
                linear_unit: "mm".to_string(),
                angular_unit: "deg".to_string(),
                source: Some(SourceRecord::capture(
                    setup_val,
                    &format!("preparation_execution.contract.setups[{index}]"),
                )),
            });
        }
    }
    if job.setups.iter().any(|s| s.setup_id == "turning:setup") {
        resources
            .setup_frames
            .insert("turning:setup".to_string(), "turning_spindle".to_string());
    }

    let offsets = payload
        .get("resolved_offsets")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let offsets_source = SourceRecord::capture(&Value::Object(offsets.clone()), "resolved_offsets");
    resources.offsets = Some(offsets_source.clone());
    resources.frames.push(FrameContract {
        frame_id: "planning_machine".to_string(),
        coordinate_system: "spindle_meridian".to_string(),
        parent_id: None,
        to_parent: None,
        linear_unit: "mm".to_string(),
        angular_unit: "deg".to_string(),
        source: None,
    });
    resources.frames.push(FrameContract {
        frame_id: "machine_base".to_string(),
        coordinate_system: "cartesian".to_string(),
        parent_id: None,
        to_parent: None,
        linear_unit: "mm".to_string(),
        angular_unit: "deg".to_string(),
        source: None,
    });
    // A work registration is not a cutter correction or a measured machine pose.
    let mut registration_parameters: IndexMap<String, DeclaredValue> = IndexMap::new();
    for k in [
        "work_x_diameter_mm",
        "work_z_mm",
        "work_offset_code",
        "application_contract",
        "confirmed_physical_machine",
    ] {
        let unit = if k.ends_with("_mm") { Some("mm") } else { None };
        let src = format!("resolved_offsets.{k}");
        registration_parameters.insert(
            k.to_string(),
            declared(offsets.get(k).cloned(), unit, None, Some(&src), None),
        );
    }
    let dx = offsets.get("work_x_diameter_mm");
    let rad_trans = dx
        .filter(|v| finite(v))
        .and_then(Value::as_f64)
        .map(|v| Value::from(v / 2.0));
    registration_parameters.insert(
        "radius_translation_mm".to_string(),
        declared(
            rad_trans,
            Some("mm"),
            Some("diameter registration divided by two; not applied"),
            Some("resolved_offsets.work_x_diameter_mm"),
            None,
        ),
    );
    registration_parameters.insert(
        "z_translation_mm".to_string(),
        declared(
            offsets.get("work_z_mm").cloned(),
            Some("mm"),
            Some("legacy work registration; not applied"),
            Some("resolved_offsets.work_z_mm"),
            None,
        ),
    );
    let reg_state = if offsets.get("status").and_then(Value::as_str) == Some("resolved") {
        "declared"
    } else {
        "unresolved"
    };
    resources.registrations.push(FrameRegistration {
        registration_id: "turning:work_registration".to_string(),
        source_frame_id: "turning_spindle".to_string(),
        target_frame_id: "planning_machine".to_string(),
        relation: FrameRelation {
            kind: "legacy_work_registration".to_string(),
            state: reg_state.to_string(),
            matrix: None,
            parameters: registration_parameters,
        },
        application_boundary: "legacy_post_or_offline_placement_exactly_once".to_string(),
        source: offsets_source,
    });

    let operations: IndexMap<&str, &crate::cam_contracts::OperationNode> = job
        .operations
        .iter()
        .map(|o| (o.operation_id.as_str(), o))
        .collect();
    let mut tool_links: IndexMap<String, Vec<String>> = operations
        .keys()
        .map(|&k| (k.to_string(), Vec::new()))
        .collect();
    let mut motion_links: IndexMap<String, Vec<String>> = operations
        .keys()
        .map(|&k| (k.to_string(), Vec::new()))
        .collect();

    let register = |resources: &mut ManufacturingResources,
                    record: &JsonMap<String, Value>,
                    path: &str,
                    basis: &str|
     -> ToolContract {
        let tool = adapt_tool(record, path, basis, machine, None);
        if !resources.tools.iter().any(|t| t.tool_id == tool.tool_id) {
            resources.frames.push(FrameContract {
                frame_id: tool.cutting.frame_id.clone(),
                coordinate_system: "tool_local_zr".to_string(),
                parent_id: None,
                to_parent: None,
                linear_unit: "mm".to_string(),
                angular_unit: "deg".to_string(),
                source: Some(tool.source.clone()),
            });
            resources.tools.push(tool.clone());
        }
        tool
    };
    let link_tool = |tool_links: &mut IndexMap<String, Vec<String>>, oid: &str, tool_id: &str| {
        if let Some(list) = tool_links.get_mut(oid) {
            if !list.iter().any(|x| x == tool_id) {
                list.push(tool_id.to_string());
            }
        }
    };
    let add_stream = |resources: &mut ManufacturingResources,
                      motion_links: &mut IndexMap<String, Vec<String>>,
                      stream: crate::cam_resources::MotionStream,
                      oids: &[String]| {
        let sid = stream.stream_id.clone();
        resources.motions.push(stream);
        for oid in oids {
            if let Some(list) = motion_links.get_mut(oid.as_str()) {
                list.push(sid.clone());
            }
        }
    };

    let plan = payload
        .get("process_plan")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let mut turning_tools: IndexMap<String, String> = IndexMap::new();
    if let Some(plan_ops) = plan.get("operations").and_then(Value::as_array) {
        for (i, op_val) in plan_ops.iter().enumerate() {
            let Some(op) = op_val.as_object() else {
                continue;
            };
            if let Some(asm) = op
                .get("assembly")
                .filter(|v| value_is_truthy(v))
                .and_then(Value::as_object)
            {
                let basis = asm
                    .get("inventory_scope")
                    .and_then(Value::as_str)
                    .unwrap_or("legacy_selected_assembly");
                let tool = register(
                    &mut resources,
                    asm,
                    &format!("process_plan.operations[{i}].assembly"),
                    basis,
                );
                let oid = format!("turning:{}", val_to_str(op.get("op_id")));
                turning_tools.insert(oid.clone(), tool.tool_id.clone());
                link_tool(&mut tool_links, &oid, &tool.tool_id);
            }
        }
    }
    if job.operations.iter().any(|o| o.stage_id == "turning") {
        let ir = payload
            .get("toolpath_ir")
            .filter(|v| value_is_truthy(v))
            .cloned()
            .unwrap_or_else(|| Value::Object(JsonMap::new()));
        let reqs_by_op: IndexMap<String, Vec<String>> = operations
            .iter()
            .map(|(&k, v)| (k.to_string(), v.requirement_ids.clone()))
            .collect();
        let stream = adapt_turning_motion(&ir, &turning_tools, &reqs_by_op)?;
        let turning_oids: Vec<String> = job
            .operations
            .iter()
            .filter(|o| o.stage_id == "turning")
            .map(|o| o.operation_id.clone())
            .collect();
        add_stream(&mut resources, &mut motion_links, stream, &turning_oids);
    }

    let mut prep_tools: IndexMap<String, ToolContract> = IndexMap::new();
    if let Some(ct_tools) = contract.get("tools").and_then(Value::as_object) {
        let basis = contract
            .get("basis")
            .and_then(Value::as_str)
            .unwrap_or("legacy_preparation");
        for (token, row_val) in ct_tools {
            if let Some(row) = row_val.as_object() {
                let tool = register(
                    &mut resources,
                    row,
                    &format!("preparation_execution.contract.tools.{token}"),
                    basis,
                );
                link_tool(&mut tool_links, "preparation", &tool.tool_id);
                prep_tools.insert(token.clone(), tool);
            }
        }
    }
    if let Some(prep_ir) = prep.get("ir").filter(|v| value_is_truthy(v)) {
        let tools_by_token: IndexMap<String, String> = prep_tools
            .iter()
            .map(|(k, v)| (k.clone(), v.tool_id.clone()))
            .collect();
        let refs_by_token: IndexMap<String, String> = prep_tools
            .iter()
            .map(|(k, v)| {
                let r = if value_is_truthy(&v.reference_point.value) {
                    val_to_str(Some(&v.reference_point.value))
                } else {
                    "unresolved".to_string()
                };
                (k.clone(), r)
            })
            .collect();
        let stream = adapt_preparation_motion(prep_ir, &tools_by_token, &refs_by_token)?;
        add_stream(
            &mut resources,
            &mut motion_links,
            stream,
            &["preparation".to_string()],
        );
    }

    if let Some(thread_regions) = thread.get("regions").and_then(Value::as_array) {
        for (index, region_val) in thread_regions.iter().enumerate() {
            let Some(region) = region_val.as_object() else {
                continue;
            };
            let rid = val_to_str(region.get("region_id"));
            let base = format!("thread:{rid}");
            let source = format!("thread_execution.regions[{index}]");
            let blank_val = region
                .get("local_preparation")
                .filter(|v| value_is_truthy(v))
                .cloned()
                .unwrap_or_else(|| Value::Object(JsonMap::new()));
            let blank = blank_val.as_object().unwrap_or(&empty);
            let blank_aid = blank.get("assembly_id").and_then(Value::as_str);
            let candidates: Vec<&ToolContract> = prep_tools
                .values()
                .filter(|t| t.assembly_id.as_deref() == blank_aid)
                .collect();
            let local = if candidates.len() == 1 {
                Some(candidates[0])
            } else {
                None
            };
            let local_oid = format!("{base}:local");
            if let Some(loc) = local {
                link_tool(&mut tool_links, &local_oid, &loc.tool_id);
            }
            let node = operations.get(local_oid.as_str()).copied();
            let setup_id: Option<&str> = node.and_then(|n| n.setup_ids.first().map(String::as_str));
            if blank.get("history").is_some_and(value_is_truthy) {
                let reqs: &[String] = node.map(|n| n.requirement_ids.as_slice()).unwrap_or(&[]);
                let stream = adapt_local_preparation_motion(
                    &blank_val,
                    &local_oid,
                    local.map(|l| l.tool_id.as_str()),
                    setup_id,
                    &format!("{source}.local_preparation"),
                    reqs,
                )?;
                add_stream(
                    &mut resources,
                    &mut motion_links,
                    stream,
                    std::slice::from_ref(&local_oid),
                );
            }
            let rough_ir = region.get("candidate_ir");
            let finish_ir = region
                .get("finishing")
                .and_then(Value::as_object)
                .and_then(|f| f.get("candidate_ir"));
            for (suffix, ir_opt) in [("rough", rough_ir), ("finish", finish_ir)] {
                let oid = format!("{base}:{suffix}");
                let path = if suffix == "rough" {
                    format!("{source}.candidate_ir")
                } else {
                    format!("{source}.finishing.candidate_ir")
                };
                let ir_tool = ir_opt
                    .and_then(Value::as_object)
                    .and_then(|m| m.get("tool"))
                    .filter(|v| value_is_truthy(v));
                let (tool_record, tool_path) = if let Some(t) = ir_tool {
                    (Some(t), format!("{path}.tool"))
                } else {
                    (
                        region.get("thread_tool").filter(|v| value_is_truthy(v)),
                        format!("{source}.thread_tool"),
                    )
                };
                let tool = tool_record.and_then(Value::as_object).map(|tr| {
                    let b = tr
                        .get("basis")
                        .and_then(Value::as_str)
                        .unwrap_or("legacy_thread_tool");
                    register(&mut resources, tr, &tool_path, b)
                });
                if let Some(ref t) = tool {
                    link_tool(&mut tool_links, &oid, &t.tool_id);
                }
                if let Some(ir) = ir_opt.filter(|v| value_is_truthy(v)) {
                    let node = operations.get(oid.as_str()).copied();
                    let reqs: &[String] = node.map(|n| n.requirement_ids.as_slice()).unwrap_or(&[]);
                    let stream = adapt_thread_motion(
                        ir,
                        &oid,
                        tool.as_ref().map(|t| t.tool_id.as_str()),
                        setup_id,
                        &path,
                        reqs,
                    )?;
                    add_stream(
                        &mut resources,
                        &mut motion_links,
                        stream,
                        std::slice::from_ref(&oid),
                    );
                }
            }
        }
    }

    resources.operations = job
        .operations
        .iter()
        .map(|o| OperationResources {
            operation_id: o.operation_id.clone(),
            tool_ids: tool_links
                .get(o.operation_id.as_str())
                .cloned()
                .unwrap_or_default(),
            motion_stream_ids: motion_links
                .get(o.operation_id.as_str())
                .cloned()
                .unwrap_or_default(),
            legacy_tool_refs: o.tool_refs.clone(),
        })
        .collect();
    resources.limitations.extend([
        "Advisory adapters only; resources do not drive selection, planning, simulation, offsets, or NC."
            .to_string(),
        "Machine capabilities absent from the profile remain unknown; teaching thread motion does not establish C-axis/live-tool support."
            .to_string(),
        "Planning-machine work registration is not the physical machine-to-STEP transform."
            .to_string(),
        "Catalogue geometry, selected teaching assignments, and installation measurements remain distinct."
            .to_string(),
    ]);
    Ok(resources)
}

fn inspect_source(sr: &SourceRecord, path: &str, issues: &mut Vec<JsonMap<String, Value>>) {
    if sr.restore().is_err() {
        let mut m = JsonMap::new();
        m.insert(
            "code".to_string(),
            Value::from("resource_source_identity_mismatch"),
        );
        m.insert("path".to_string(), Value::from(path));
        issues.push(m);
    }
}

fn inspect_declared(dv: &DeclaredValue, path: &str, issues: &mut Vec<JsonMap<String, Value>>) {
    if !matches!(
        dv.state.as_str(),
        "unknown"
            | "declared"
            | "invalid"
            | "measured"
            | "confirmed"
            | "assumed"
            | "synthetic"
            | "not_applicable"
    ) {
        let mut m = JsonMap::new();
        m.insert("code".to_string(), Value::from("invalid_declaration_state"));
        m.insert("path".to_string(), Value::from(path));
        issues.push(m);
    }
    if dv.state == "invalid" || (dv.state == "unknown" && !dv.value.is_null()) {
        let mut m = JsonMap::new();
        m.insert("code".to_string(), Value::from("invalid_declared_value"));
        m.insert("path".to_string(), Value::from(path));
        issues.push(m);
    }
}

fn inspect_declared_map(
    map: &IndexMap<String, DeclaredValue>,
    path: &str,
    issues: &mut Vec<JsonMap<String, Value>>,
) {
    for (k, v) in map {
        inspect_declared(v, &format!("{path}.{k}"), issues);
    }
}

fn inspect_geom(g: &GeometryDescription, path: &str, issues: &mut Vec<JsonMap<String, Value>>) {
    inspect_declared_map(&g.parameters, &format!("{path}.parameters"), issues);
}

fn inspect_relation(rel: &FrameRelation, path: &str, issues: &mut Vec<JsonMap<String, Value>>) {
    inspect_declared_map(&rel.parameters, &format!("{path}.parameters"), issues);
}

fn inspect_resources(r: &ManufacturingResources, issues: &mut Vec<JsonMap<String, Value>>) {
    if let Some(ref m) = r.machine {
        let p = "resources.machine";
        for (i, ax) in m.axes.iter().enumerate() {
            let ap = format!("{p}.axes[{i}]");
            inspect_declared(&ax.travel, &format!("{ap}.travel"), issues);
            inspect_declared(&ax.minimum, &format!("{ap}.minimum"), issues);
            inspect_declared(&ax.maximum, &format!("{ap}.maximum"), issues);
        }
        inspect_declared_map(&m.capabilities, &format!("{p}.capabilities"), issues);
        inspect_declared_map(&m.envelope, &format!("{p}.envelope"), issues);
        for (sp_name, sp) in &m.spindles {
            inspect_declared_map(sp, &format!("{p}.spindles.{sp_name}"), issues);
        }
        inspect_declared_map(&m.turret, &format!("{p}.turret"), issues);
        inspect_declared_map(&m.controller, &format!("{p}.controller"), issues);
        inspect_source(&m.source, &format!("{p}.source"), issues);
        inspect_declared(&m.kinematics, &format!("{p}.kinematics"), issues);
    }
    for (i, t) in r.tools.iter().enumerate() {
        let tp = format!("resources.tools[{i}]");
        inspect_geom(&t.cutting, &format!("{tp}.cutting"), issues);
        inspect_geom(&t.noncutting, &format!("{tp}.noncutting"), issues);
        inspect_declared_map(&t.mounting, &format!("{tp}.mounting"), issues);
        inspect_declared_map(&t.limits, &format!("{tp}.limits"), issues);
        inspect_declared(&t.materials, &format!("{tp}.materials"), issues);
        inspect_declared(&t.reference_point, &format!("{tp}.reference_point"), issues);
        inspect_declared(
            &t.physical_evidence,
            &format!("{tp}.physical_evidence"),
            issues,
        );
        inspect_source(&t.source, &format!("{tp}.source"), issues);
        for (j, inst) in t.installations.iter().enumerate() {
            let ip = format!("{tp}.installations[{j}]");
            inspect_declared(&inst.station, &format!("{ip}.station"), issues);
            inspect_declared(&inst.projection, &format!("{ip}.projection"), issues);
            inspect_declared(
                &inst.geometry_offset,
                &format!("{ip}.geometry_offset"),
                issues,
            );
            inspect_declared(&inst.wear_offset, &format!("{ip}.wear_offset"), issues);
            inspect_declared(&inst.status, &format!("{ip}.status"), issues);
            inspect_source(&inst.source, &format!("{ip}.source"), issues);
        }
    }
    for (i, f) in r.frames.iter().enumerate() {
        let fp = format!("resources.frames[{i}]");
        if let Some(ref rel) = f.to_parent {
            inspect_relation(rel, &format!("{fp}.to_parent"), issues);
        }
        if let Some(ref src) = f.source {
            inspect_source(src, &format!("{fp}.source"), issues);
        }
    }
    for (i, reg) in r.registrations.iter().enumerate() {
        let rp = format!("resources.registrations[{i}]");
        inspect_relation(&reg.relation, &format!("{rp}.relation"), issues);
        inspect_source(&reg.source, &format!("{rp}.source"), issues);
    }
    for (i, stream) in r.motions.iter().enumerate() {
        let sp = format!("resources.motions[{i}]");
        for (j, ev) in stream.events.iter().enumerate() {
            let ep = format!("{sp}.events[{j}]");
            inspect_declared(&ev.compensation, &format!("{ep}.compensation"), issues);
            inspect_declared_map(&ev.parameters, &format!("{ep}.parameters"), issues);
        }
        inspect_source(&stream.source, &format!("{sp}.source"), issues);
    }
    if let Some(ref off) = r.offsets {
        inspect_source(off, "resources.offsets", issues);
    }
}

// py: lathe_cam/resource_adapters.py::validate_resources @ 490e27922547
pub fn validate_resources(job: &ManufacturingJob) -> JsonMap<String, Value> {
    let Some(ref r) = job.resources else {
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::from("not_evaluated"));
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("issues".to_string(), Value::Array(Vec::new()));
        out.insert("authorizes_output".to_string(), Value::Bool(false));
        return out;
    };
    let mut issues = validate_frames(&r.frames);
    let mut unresolved: Vec<JsonMap<String, Value>> = Vec::new();
    let push_issue =
        |issues: &mut Vec<JsonMap<String, Value>>, code: &str, ctx: &[(&str, Value)]| {
            let mut m = JsonMap::new();
            m.insert("code".to_string(), Value::from(code));
            for (k, v) in ctx {
                m.insert((*k).to_string(), v.clone());
            }
            issues.push(m);
        };

    if r.schema_version != RESOURCE_SCHEMA || r.authorizes_output {
        push_issue(&mut issues, "invalid_resource_contract_header", &[]);
    }
    let r_val = serde_json::to_value(r).unwrap_or(Value::Null);
    if job.bindings.get("resources").map(String::as_str) != Some(identity(&r_val).as_str()) {
        push_issue(&mut issues, "resource_binding_stale", &[]);
    }

    inspect_resources(r, &mut issues);

    let tool_set: IndexSet<&str> = r.tools.iter().map(|x| x.tool_id.as_str()).collect();
    if tool_set.len() != r.tools.len() {
        push_issue(&mut issues, "duplicate_resource_tools", &[]);
    }
    let motion_set: IndexSet<&str> = r.motions.iter().map(|x| x.stream_id.as_str()).collect();
    if motion_set.len() != r.motions.len() {
        push_issue(&mut issues, "duplicate_resource_motions", &[]);
    }
    let op_res_set: IndexSet<&str> = r
        .operations
        .iter()
        .map(|x| x.operation_id.as_str())
        .collect();
    if op_res_set.len() != r.operations.len() {
        push_issue(&mut issues, "duplicate_resource_operations", &[]);
    }

    let frames: IndexSet<&str> = r.frames.iter().map(|f| f.frame_id.as_str()).collect();
    let reg_set: IndexSet<&str> = r
        .registrations
        .iter()
        .map(|x| x.registration_id.as_str())
        .collect();
    if reg_set.len() != r.registrations.len() {
        push_issue(&mut issues, "duplicate_frame_registration", &[]);
    }
    for registration in &r.registrations {
        if !frames.contains(registration.source_frame_id.as_str())
            || !frames.contains(registration.target_frame_id.as_str())
        {
            push_issue(
                &mut issues,
                "unknown_registration_frame",
                &[(
                    "registration_id",
                    Value::from(registration.registration_id.as_str()),
                )],
            );
        }
    }

    let operations: IndexSet<&str> = job
        .operations
        .iter()
        .map(|o| o.operation_id.as_str())
        .collect();
    let setups: IndexSet<&str> = job.setups.iter().map(|s| s.setup_id.as_str()).collect();
    let requirements: IndexSet<&str> = job
        .requirements
        .iter()
        .map(|q| q.requirement_id.as_str())
        .collect();
    if op_res_set.len() != operations.len() || op_res_set.iter().any(|k| !operations.contains(k)) {
        push_issue(&mut issues, "operation_resource_coverage_incomplete", &[]);
    }
    for link in &r.operations {
        let invalid_ref = !operations.contains(link.operation_id.as_str())
            || link.tool_ids.iter().any(|t| !tool_set.contains(t.as_str()))
            || link
                .motion_stream_ids
                .iter()
                .any(|m| !motion_set.contains(m.as_str()));
        if invalid_ref {
            push_issue(
                &mut issues,
                "invalid_operation_resource_reference",
                &[("operation_id", Value::from(link.operation_id.as_str()))],
            );
        }
        if let Some(node) = job
            .operations
            .iter()
            .find(|o| o.operation_id == link.operation_id)
        {
            if node.tool_refs != link.legacy_tool_refs {
                push_issue(
                    &mut issues,
                    "legacy_tool_link_stale",
                    &[("operation_id", Value::from(link.operation_id.as_str()))],
                );
            }
        }
    }
    for (sid, fid) in &r.setup_frames {
        if !setups.contains(sid.as_str()) || !frames.contains(fid.as_str()) {
            push_issue(
                &mut issues,
                "invalid_setup_frame_reference",
                &[("setup_id", Value::from(sid.as_str()))],
            );
        }
    }
    for tool in &r.tools {
        if !frames.contains(tool.cutting.frame_id.as_str())
            || !frames.contains(tool.noncutting.frame_id.as_str())
        {
            push_issue(
                &mut issues,
                "unknown_tool_geometry_frame",
                &[("tool_id", Value::from(tool.tool_id.as_str()))],
            );
        }
        if !tool.missing.is_empty() {
            let mut u = JsonMap::new();
            u.insert("code".to_string(), Value::from("tool_data_missing"));
            u.insert("tool_id".to_string(), Value::from(tool.tool_id.as_str()));
            u.insert(
                "fields".to_string(),
                Value::Array(tool.missing.iter().cloned().map(Value::String).collect()),
            );
            unresolved.push(u);
        }
    }
    if let Some(ref machine) = r.machine {
        let unknown: Vec<Value> = machine
            .capabilities
            .iter()
            .filter(|(_, v)| v.state == "unknown")
            .map(|(k, _)| Value::String(k.clone()))
            .collect();
        if !unknown.is_empty() {
            let mut u = JsonMap::new();
            u.insert(
                "code".to_string(),
                Value::from("machine_capabilities_unknown"),
            );
            u.insert("fields".to_string(), Value::Array(unknown));
            unresolved.push(u);
        }
        for axis in &machine.axes {
            if !matches!(
                (axis.kind.as_str(), axis.unit.as_str()),
                ("linear", "mm") | ("rotary", "deg")
            ) {
                push_issue(
                    &mut issues,
                    "invalid_machine_axis_units",
                    &[("axis", Value::from(axis.name.as_str()))],
                );
            }
        }
        let axis_names: IndexSet<&str> = machine.axes.iter().map(|a| a.name.as_str()).collect();
        if axis_names.len() != machine.axes.len() {
            push_issue(&mut issues, "duplicate_machine_axis", &[]);
        }
    }
    for frame in &r.frames {
        if let Some(ref rel) = frame.to_parent {
            if matches!(rel.state.as_str(), "partial" | "unresolved") {
                let mut u = JsonMap::new();
                u.insert(
                    "code".to_string(),
                    Value::from("frame_transform_unresolved"),
                );
                u.insert("frame_id".to_string(), Value::from(frame.frame_id.as_str()));
                unresolved.push(u);
            }
        }
    }
    for stream in &r.motions {
        if stream.offset_applications != 0 {
            push_issue(
                &mut issues,
                "legacy_adapter_offsets_already_applied",
                &[("stream_id", Value::from(stream.stream_id.as_str()))],
            );
        }
        if stream.restore_legacy().is_err() {
            push_issue(
                &mut issues,
                "motion_source_or_content_changed",
                &[("stream_id", Value::from(stream.stream_id.as_str()))],
            );
        }
        for event in &stream.events {
            if !matches!(
                event.kind.as_str(),
                "rapid"
                    | "linear"
                    | "arc_cw"
                    | "arc_ccw"
                    | "synchronized_linear"
                    | "native_cycle"
                    | "tool_change"
                    | "spindle"
                    | "coolant"
                    | "dwell"
                    | "setup_change"
                    | "axis_index"
                    | "program_stop"
                    | "unmapped"
            ) {
                push_issue(
                    &mut issues,
                    "invalid_motion_kind",
                    &[("event_id", Value::from(event.event_id.as_str()))],
                );
            }
            if matches!(event.kind.as_str(), "unmapped" | "native_cycle") {
                let mut u = JsonMap::new();
                u.insert(
                    "code".to_string(),
                    Value::from("motion_requires_native_semantics"),
                );
                u.insert("event_id".to_string(), Value::from(event.event_id.as_str()));
                unresolved.push(u);
            }
            let expected_unit: Option<Option<&str>> = match event.feed.mode.as_str() {
                "per_minute" => Some(Some("mm/min")),
                "per_revolution" => Some(Some("mm/rev")),
                "inverse_time" => Some(Some("1/min")),
                "synchronized_lead" => Some(Some("mm/rev")),
                "unknown" => Some(None),
                _ => None,
            };
            if expected_unit.is_none() || expected_unit != Some(event.feed.unit.as_deref()) {
                push_issue(
                    &mut issues,
                    "invalid_feed_units",
                    &[("event_id", Value::from(event.event_id.as_str()))],
                );
            }
            if let Some(fv) = event.feed.value {
                if !fv.is_finite() {
                    push_issue(
                        &mut issues,
                        "invalid_feed_value",
                        &[("event_id", Value::from(event.event_id.as_str()))],
                    );
                }
            }
            let op_missing = event
                .operation_id
                .as_deref()
                .is_none_or(|oid| !operations.contains(oid));
            let tool_missing = event
                .tool_id
                .as_deref()
                .filter(|s| !s.is_empty())
                .is_some_and(|tid| !tool_set.contains(tid));
            if op_missing || tool_missing {
                push_issue(
                    &mut issues,
                    "unknown_motion_operation_or_tool",
                    &[("event_id", Value::from(event.event_id.as_str()))],
                );
            }
            if event
                .setup_id
                .as_deref()
                .filter(|s| !s.is_empty())
                .is_some_and(|sid| !setups.contains(sid))
            {
                push_issue(
                    &mut issues,
                    "unknown_motion_setup",
                    &[("event_id", Value::from(event.event_id.as_str()))],
                );
            }
            if event
                .requirement_ids
                .iter()
                .any(|rid| !requirements.contains(rid.as_str()))
            {
                push_issue(
                    &mut issues,
                    "unknown_motion_requirement",
                    &[("event_id", Value::from(event.event_id.as_str()))],
                );
            }
            for point_opt in [&event.start, &event.end] {
                if let Some(point) = point_opt {
                    let bad = !frames.contains(point.frame_id.as_str())
                        || !point.linear_mm.values().all(|v| finite_opt(*v))
                        || !point.rotary_deg.values().all(|v| finite_opt(*v))
                        || point.spindle_phase_deg.is_some_and(|p| !p.is_finite());
                    if bad {
                        push_issue(
                            &mut issues,
                            "invalid_motion_point",
                            &[("event_id", Value::from(event.event_id.as_str()))],
                        );
                    }
                }
            }
            if let Some(ref sync) = event.synchronization {
                let bad_sync = !finite_opt(sync.lead_mm)
                    || sync.lead_mm.is_none_or(|l| l <= 0.0)
                    || !finite_opt(sync.signed_lead_mm)
                    || sync.signed_lead_mm.map(f64::abs) != sync.lead_mm;
                if bad_sync {
                    push_issue(
                        &mut issues,
                        "invalid_spindle_synchronization",
                        &[("event_id", Value::from(event.event_id.as_str()))],
                    );
                }
            }
            if event.kind == "synchronized_linear" {
                let missing_sync = event.synchronization.is_none()
                    || event.feed.mode != "synchronized_lead"
                    || event.start.is_none()
                    || event.end.is_none()
                    || event
                        .start
                        .as_ref()
                        .is_some_and(|p| p.spindle_phase_deg.is_none())
                    || event
                        .end
                        .as_ref()
                        .is_some_and(|p| p.spindle_phase_deg.is_none());
                if missing_sync {
                    push_issue(
                        &mut issues,
                        "missing_spindle_synchronization",
                        &[("event_id", Value::from(event.event_id.as_str()))],
                    );
                }
            }
            if let (Some(ref sync), Some(ref machine)) = (&event.synchronization, &r.machine) {
                if !machine.spindles.contains_key(sync.spindle_id.as_str()) {
                    push_issue(
                        &mut issues,
                        "unknown_synchronization_spindle",
                        &[("event_id", Value::from(event.event_id.as_str()))],
                    );
                }
            }
        }
    }
    if !finite_tree(&r_val) {
        push_issue(&mut issues, "nonfinite_common_contract", &[]);
    }
    let status = if !issues.is_empty() {
        "invalid"
    } else if !unresolved.is_empty() {
        "valid_with_unknowns"
    } else {
        "valid"
    };
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::from(status));
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "unresolved".to_string(),
        Value::Array(unresolved.into_iter().map(Value::Object).collect()),
    );
    out.insert("authorizes_output".to_string(), Value::Bool(false));
    out.insert(
        "physical_readiness_evaluated".to_string(),
        Value::Bool(false),
    );
    out
}
