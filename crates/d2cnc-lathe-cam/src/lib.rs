#![forbid(unsafe_code)]
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

pub mod application_replay;
pub mod axial_holes;
pub mod banded_target;
pub mod bar_stock;
pub mod blocked_profile;
pub mod boss_features;
pub mod budgets;
pub mod cam_contracts;
pub mod cam_resources;
pub mod capabilities;
pub mod chuck_jaws;
pub mod common_route_planner;
pub mod compensation;
pub mod completed_replay;
pub mod contact_enclosure;
pub mod contact_evidence;
pub mod corner_deviations;
pub mod cutter_geometry;
pub mod cutting_data;
pub mod development_candidates;
pub mod drawing;
pub mod drill_cycles;
pub mod drill_point_bottom;
pub mod eccentric;
pub mod face_recess;
pub mod fast_check;
pub mod feasibility;
#[cfg(feature = "native-runtime")]
pub mod feasibility_api;
pub mod feature_tolerances;
pub mod features;
pub mod feeds;
pub mod frame_contracts;
pub mod gear_teeth;
pub mod general_pipeline;
pub mod geometry_service;
pub mod groove_fit;
pub mod handoff;
pub mod helical_contact;
pub mod helical_replay;
pub mod helical_sweep;
pub mod helix_geometry;
pub mod hex_section;
pub mod hex_stock;
pub mod holding;
pub mod intended_contact;
pub mod intermediate;
pub mod inventory_tools;
pub mod iso_tooling;
pub mod issue_geometry;
#[cfg(feature = "native-runtime")]
pub mod job_api;
pub mod job_checkpoint;
pub mod job_execution;
#[cfg(feature = "native-runtime")]
pub mod job_store;
pub mod job_verifier;
#[cfg(feature = "native-runtime")]
pub mod jobs;
pub mod knurl_features;
pub mod knurl_strategy;
pub mod machine;
pub mod machine_capabilities;
pub mod machine_kinematics;
pub mod machine_layout;
pub mod machining_compare;
pub mod manufacturing_job;
pub mod material_classes;
pub mod material_conservation;
pub mod material_regions;
pub mod meridian_replay;
pub mod meridian_section;
pub mod milling_features;
pub mod milling_strategies;
pub mod milling_sweep;
pub mod modeled_features;
pub mod modeled_threads;
pub mod models;
pub mod motion_contracts;
pub mod nc_dialects;
pub mod nc_equivalence;
pub mod nc_interpreter;
pub mod nc_thread;
pub mod nc_timing;
pub mod nc_verify;
pub mod offsets;
pub mod part_grooves;
pub mod physical_setup;
pub mod pipeline;
pub mod plan_optimizer;
pub mod planning;
pub mod plate_blank;
pub mod post;
pub mod post_syntec;
pub mod preparation;
pub mod preparation_boolean_guard;
pub mod preparation_nc;
pub mod preparation_replay;
pub mod process_graph;
pub mod process_planner;
pub mod procurable_tools;
pub mod production_threads;
pub mod profile;
pub mod region_replay;
pub mod replay_journal;
pub mod resource_adapters;
pub mod result_presentation;
pub mod result_v1;
pub mod retained_components;
pub mod sawn_blank;
pub mod second_setup;
pub mod section_boolean;
pub mod section_profile;
pub mod section_target;
pub mod setup_model;
pub mod setup_planner;
pub mod setup_transition;
pub mod status_scopes;
pub mod step_machining_compare;
pub mod stock_artifacts;
pub mod stock_backend;
pub mod stock_boolean;
pub mod stock_model;
pub mod tailstock;
pub mod taper_features;
pub mod tapping;
pub mod teaching_program;
pub mod teaching_replay;
pub mod teaching_setup;
pub mod thread_blank;
pub mod thread_blank_nc;
pub mod thread_configuration;
pub mod thread_cycle;
pub mod thread_execution;
pub mod thread_extraction;
pub mod thread_geometry;
pub mod thread_motion;
pub mod thread_nc;
pub mod thread_pose;
pub mod thread_spec;
pub mod thread_stages;
pub mod thread_strategies;
pub mod thread_sweep;
pub mod thread_tools;
pub mod tool_availability;
pub mod tool_configuration;
pub mod tool_conventions;
pub mod tool_inventory;
pub mod tool_tip;
pub mod tooling;
pub mod toolpath;
pub mod turning_arcs;
pub mod turning_axis;
pub mod turning_features;
pub mod turning_solid_replay;
pub mod turning_strategies;
pub mod uploaded_turning;
pub mod v1_engine;
#[cfg(feature = "native-runtime")]
pub mod v1_provisional_worker;
#[cfg(feature = "native-runtime")]
pub mod v1_worker;
pub mod verification_evidence;
pub mod verification_policy;
pub mod verification_timeout;
pub mod verify;
pub mod view2d;
pub mod volume_check;
pub mod work_dir;
#[cfg(feature = "native-runtime")]
pub mod worker;
pub mod worm;

/// Canonical default Engine C version string (shared with `feasibility` and `job_api`).
pub const DEFAULT_ENGINE_VERSION: &str = "engine-c/v1.24.4";

// Functions and exports from lathe_cam/__init__.py

pub use feasibility::{check_from_solidcore_brep, check_with_mfg_model};
pub use models::{FeasibilityStatus, ProfileSchemaVersion};
pub use pipeline::{run_lathe_pipeline, run_lathe_pipeline_from_solidcore_brep, LathePipelineOptions};
pub use v1_engine::{run_v1_job_from_solidcore_brep, run_v1_job_with_mfg_model};

/// Return sorted, deduplicated canonical Layer 1 `FaceId`s belonging to the primary
/// [`d2cnc_mfg_model::CoaxialAtlas`] turning axis and any [`d2cnc_mfg_model::MfgFeatureKind::TurnedProfileSegment`]
/// features in [`d2cnc_mfg_model::FeatureGraph`], giving Milling and Turning one canonical turned-face truth.
pub fn turned_face_ids_from_mfg_model(model: &d2cnc_mfg_model::MfgPartModel) -> Vec<u32> {
    let mut ids = std::collections::BTreeSet::<u32>::new();
    if let Some(primary) = model.coaxial_atlas().primary_turning_axis() {
        for &fid in &primary.member_faces {
            ids.insert(fid.0);
        }
    }
    let graph = model.feature_graph();
    for feat in &graph.features {
        if matches!(feat.kind, d2cnc_mfg_model::MfgFeatureKind::TurnedProfileSegment(_)) {
            for &fid in &feat.face_ids {
                ids.insert(fid.0);
            }
        }
    }
    ids.into_iter().collect()
}

pub const __ALL__: [&str; 3] = [
    "FeasibilityStatus",
    "ProfileSchemaVersion",
    "run_lathe_pipeline",
];

pub type RunLathePipelineFn = fn(
    &d2cnc_classifier::models::StepGeometry,
    &pipeline::LathePipelineOptions,
    Option<&mut dyn FnMut(&str)>,
) -> sc_py::ScResult<sc_py::JsonMap<String, sc_py::Value>>;

// py: lathe_cam/__init__.py::__getattr__ @ 32225baf408d
pub fn __getattr__(name: &str) -> sc_py::ScResult<RunLathePipelineFn> {
    if name == "run_lathe_pipeline" {
        let func: RunLathePipelineFn = pipeline::run_lathe_pipeline;
        return Ok(func);
    }
    Err(sc_py::ScError::AttributeError(name.to_string()))
}

// ---------------------------------------------------------------------------
// Runtime hook and d2cnc_classifier::LatheCamBridge wiring
// ---------------------------------------------------------------------------

struct ScLatheCamBridge;

impl d2cnc_classifier::LatheCamBridge for ScLatheCamBridge {
    fn thread_extraction_groups(
        &self,
        threads: &[sc_py::JsonMap<String, sc_py::Value>],
    ) -> Vec<Vec<sc_py::JsonMap<String, sc_py::Value>>> {
        thread_extraction::_groups(threads)
    }

    fn extract_thread_configuration(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
        threads: &[sc_py::JsonMap<String, sc_py::Value>],
    ) -> sc_py::JsonMap<String, sc_py::Value> {
        thread_extraction::extract_thread_configuration(geometry, Some(threads), None)
            .unwrap_or_default()
    }

    fn intermediate_outline_evidence(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
        origin: (f64, f64, f64),
        direction: (f64, f64, f64),
    ) -> Vec<sc_py::JsonMap<String, sc_py::Value>> {
        intermediate::outline_evidence(
            geometry,
            &[origin.0, origin.1, origin.2],
            &[direction.0, direction.1, direction.2],
        )
        .unwrap_or_default()
    }

    fn detect_modeled_threads(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
    ) -> Vec<sc_py::JsonMap<String, sc_py::Value>> {
        thread_geometry::detect_modeled_threads(geometry, false).unwrap_or_default()
    }

    fn thread_termination_faces(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
        threads: &[sc_py::JsonMap<String, sc_py::Value>],
    ) -> Vec<i64> {
        modeled_features::thread_termination_faces(geometry, threads)
    }

    fn recognize_flats_slots_pockets(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
        spindle_origin: (f64, f64, f64),
        spindle_axis: (f64, f64, f64),
        exclude_face_ids: &std::collections::BTreeSet<i64>,
    ) -> Vec<sc_py::JsonMap<String, sc_py::Value>> {
        milling_features::recognize_flats_slots_pockets(
            geometry,
            spindle_axis,
            spindle_origin,
            exclude_face_ids,
        )
        .unwrap_or_default()
    }

    fn resolve_turning_axis(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
        spin_test: Option<&sc_py::JsonMap<String, sc_py::Value>>,
    ) -> Option<((f64, f64, f64), (f64, f64, f64))> {
        profile::_resolve_axis(geometry, spin_test)
    }

    fn extract_turning_section(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
        origin: (f64, f64, f64),
        direction: (f64, f64, f64),
    ) -> d2cnc_classifier::TurnedSectionModel {
        match material_regions::extract_section_loops(geometry, origin, direction, None, None) {
            Ok(model) => {
                let has_loops = !model.loops.is_empty();
                let same_shape_as_geometry = match (&model.shape, geometry.shape_ref()) {
                    (Some(ms), Some(gs)) => ms.IsSame(gs),
                    _ => false,
                };
                let classified_edges = if has_loops {
                    material_regions::classify_material_regions(&model)
                } else {
                    Vec::new()
                };
                let recognized_rows = if has_loops {
                    let mut rows = turning_features::recognize_bores(&model);
                    rows.extend(turning_features::recognize_recesses(&model));
                    rows.extend(turning_features::recognize_profile_features(&model));
                    rows
                } else {
                    Vec::new()
                };
                d2cnc_classifier::TurnedSectionModel {
                    origin: model.origin,
                    axis: model.axis,
                    radial: model.radial,
                    has_loops,
                    issues: model.issues,
                    same_shape_as_geometry,
                    classified_edges,
                    recognized_rows,
                }
            }
            Err(err) => {
                let mut issue = sc_py::JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    sc_py::Value::String("section_extraction_failed".to_string()),
                );
                issue.insert("detail".to_string(), sc_py::Value::String(err.to_string()));
                d2cnc_classifier::TurnedSectionModel {
                    origin,
                    axis: direction,
                    radial: (1.0, 0.0, 0.0),
                    has_loops: false,
                    issues: vec![issue],
                    same_shape_as_geometry: false,
                    classified_edges: Vec::new(),
                    recognized_rows: Vec::new(),
                }
            }
        }
    }

    fn taper_standard(
        &self,
        major_diameter_mm: f64,
        minor_diameter_mm: f64,
        length_mm: f64,
    ) -> Option<sc_py::JsonMap<String, sc_py::Value>> {
        taper_features::taper_standard(major_diameter_mm, minor_diameter_mm, length_mm)
    }

    fn link_section_edges(
        &self,
        geometry: &d2cnc_classifier::models::StepGeometry,
        origin: (f64, f64, f64),
        axis: (f64, f64, f64),
        radial: (f64, f64, f64),
        edges: &std::collections::BTreeMap<String, sc_py::JsonMap<String, sc_py::Value>>,
    ) -> std::collections::BTreeMap<String, Vec<i64>> {
        let idx_edges: sc_py::IndexMap<String, sc_py::JsonMap<String, sc_py::Value>> =
            edges.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
        match meridian_section::link_section_edges(
            geometry,
            origin,
            axis,
            radial,
            &idx_edges,
            meridian_section::ON_FACE_TOL_MM,
        ) {
            Ok(links) => links.into_iter().collect(),
            Err(_) => std::collections::BTreeMap::new(),
        }
    }
}

static LATHE_CAM_BRIDGE: ScLatheCamBridge = ScLatheCamBridge;
static RUNTIME_HOOKS_INIT: std::sync::Once = std::sync::Once::new();

fn json_map_to_selection(
    selection: &sc_py::JsonMap<String, sc_py::Value>,
) -> sc_py::IndexMap<String, sc_py::JsonMap<String, sc_py::Value>> {
    selection
        .iter()
        .filter_map(|(k, v)| v.as_object().map(|m| (k.clone(), m.clone())))
        .collect()
}

fn selection_to_json_map(
    selection: sc_py::IndexMap<String, sc_py::JsonMap<String, sc_py::Value>>,
) -> sc_py::JsonMap<String, sc_py::Value> {
    selection
        .into_iter()
        .map(|(k, v)| (k, sc_py::Value::Object(v)))
        .collect()
}

fn map_tapping_hook_err(err: tapping::TappingError) -> production_threads::TappingHookError {
    production_threads::TappingHookError {
        code: err.code,
        message: err.message,
        values: err.values,
    }
}

/// Wire all `sc-lathe` runtime `OnceLock` hooks and register `d2cnc_classifier::LatheCamBridge`.
/// Safe to call multiple times; executes registration exactly once.
pub fn init_runtime_hooks() {
    RUNTIME_HOOKS_INIT.call_once(|| {
        // 1. sc-classifier <-> sc-lathe bridge
        d2cnc_classifier::register_lathe_cam_bridge(&LATHE_CAM_BRIDGE);

        // 2. geometry_service -> meridian_replay
        #[cfg(feature = "full-3d-sim")]
        {
            geometry_service::register_meridian_compare(meridian_replay::compare);
            geometry_service::register_meridian_compare_fallback(
                meridian_replay::compare_verified_revolutions,
            );
        }

        // 3. stock_backend -> helical_replay
        #[cfg(feature = "full-3d-sim")]
        helical_replay::register_with_stock_backend();

        // 4. worm -> thread_cycle
        worm::register_machine_spindle_max_rpm(thread_cycle::machine_spindle_max_rpm);

        // 5-7. fast_check -> corner_deviations, production_threads, tapping
        fast_check::register_corner_tool_body(|spec, poly| {
            Ok(corner_deviations::_tool_body(spec, poly))
        });
        fast_check::register_thread_zone_bounds(production_threads::thread_zone_bounds);
        fast_check::register_tapping_motion(|stream, tools| {
            let (idx, cycle, start_z, end_z) = tapping::tapping_motion(stream, tools)?;
            let ev = stream.events.get(idx).cloned().ok_or_else(|| {
                sc_py::ScError::IndexError("tapping event index out of range".to_string())
            })?;
            Ok((ev, cycle, start_z, end_z))
        });

        // 8. post_syntec -> tapping
        post_syntec::register_plan_tapping(|thread, hole, tool, holder, machine, material| {
            tapping::plan_tapping(
                thread,
                hole,
                &thread_cycle::ToolOrRow::Contract(tool),
                holder,
                machine,
                material,
            )
            .map_err(|e| sc_py::ScError::ValueError(e.message))
        });

        // 9-11. production_threads -> axial_holes, tapping, uploaded_turning
        production_threads::register_access_radius(axial_holes::_access_radius);
        production_threads::register_tapping_hooks(production_threads::TappingHooks {
            below_thread_bar_limit: |thread, config, rows| {
                tapping::below_thread_bar_limit(thread, config, rows).unwrap_or(false)
            },
            select_tap: |spec, topology, rows, material| {
                tapping::select_tap(
                    &thread_cycle::SpecOrStr::Spec(spec),
                    topology,
                    rows,
                    material,
                )
                .map_err(map_tapping_hook_err)
            },
            hole_limits: |thread, features| {
                tapping::hole_limits(thread, features).map_err(map_tapping_hook_err)
            },
            plan_tapping: |thread, hole, tool, holder, machine, material| {
                tapping::plan_tapping(
                    thread,
                    hole,
                    &thread_cycle::ToolOrRow::Contract(tool),
                    holder,
                    machine,
                    material,
                )
                .map_err(map_tapping_hook_err)
            },
        });
        production_threads::register_uploaded_turning_thread_hooks(
            production_threads::UploadedTurningThreadHooks {
                quantity: uploaded_turning::_quantity,
                tool_from_configuration: |tool, row, material| {
                    uploaded_turning::tool_from_configuration(tool, row, material, false)
                },
                cutting_polygon: |tool, role| {
                    Ok(uploaded_turning::_cutting_polygon(tool, role)?
                        .into_iter()
                        .map(|[z, r]| (z, r))
                        .collect())
                },
            },
        );

        // 12. corner_deviations -> uploaded_turning
        corner_deviations::register_uploaded_turning_corner_hooks(
            corner_deviations::UploadedTurningCornerHooks {
                concave_joins: uploaded_turning::concave_joins,
                sharp_external_corners: uploaded_turning::_sharp_external_corners,
                groove_owned_features: uploaded_turning::groove_owned_features,
            },
        );

        // 13. knurl_strategy -> uploaded_turning
        knurl_strategy::register_uploaded_turning_knurl_hooks(
            knurl_strategy::UploadedTurningKnurlHooks {
                attach_exchange: uploaded_turning::_attach_exchange,
                materials_match: uploaded_turning::_materials_match,
                quantity: uploaded_turning::_quantity,
            },
        );

        // 14. second_setup -> uploaded_turning
        second_setup::register_uploaded_turning_quantity(uploaded_turning::_quantity);

        // 15. sawn_blank -> uploaded_turning
        sawn_blank::register_sawn_uploaded_turning_hooks(sawn_blank::SawnUploadedTurningHooks {
            candidates: uploaded_turning::_candidates,
            quantity: uploaded_turning::_quantity,
            parting_depth: uploaded_turning::parting_depth,
        });

        // 16. tapping -> axial_holes
        tapping::register_axial_holes_hooks(tapping::TappingAxialHolesHooks {
            drill_reaches: |tool, row, depth| {
                axial_holes::_drill_reaches(
                    tool,
                    row,
                    depth,
                    &["reach_mm", "max_depth_mm", "flute_length_mm"],
                )
            },
            pilot_fits_envelope: axial_holes::pilot_fits_envelope,
            spot_tools: |config, machine, material, pilot| {
                axial_holes::_spot_tools(config, machine, material, pilot)
            },
            flat_bottom_operations: |features, selection, hole, initial_z, cutting| {
                let sel = json_map_to_selection(selection);
                axial_holes::flat_bottom_operations(features, &sel, hole, initial_z, cutting)
            },
        });

        // 17. part_grooves -> axial_holes
        part_grooves::register_axial_holes_hooks(part_grooves::PartGroovesAxialHolesHooks {
            centre_seat_deviation_mm: axial_holes::centre_seat_deviation_mm,
            reamer_tip_z: axial_holes::reamer_tip_z,
        });

        // 18-19. uploaded_turning -> axial_holes, general_pipeline
        uploaded_turning::register_axial_holes_hooks(
            uploaded_turning::UploadedTurningAxialHolesHooks {
                axial_profile_blockers: axial_holes::axial_profile_blockers,
                second_setup_blocker: |feature_ids, values| {
                    axial_holes::_second_setup_blocker(feature_ids, values.cloned())
                },
                internal_walls: axial_holes::internal_walls,
                select_hole_tools: |features,
                                    config,
                                    machine,
                                    material,
                                    pilot,
                                    tolerance_grade,
                                    hole_preferences,
                                    general_tolerance,
                                    stock_front_z| {
                    let (sel, blockers, hole) = axial_holes::select_hole_tools(
                        features,
                        config,
                        machine,
                        material,
                        pilot,
                        tolerance_grade,
                        hole_preferences,
                        general_tolerance,
                        stock_front_z,
                    )?;
                    Ok((selection_to_json_map(sel), blockers, hole))
                },
                step_corner_specs: |features, selection, hole, machine, allowance, strict| {
                    let sel = json_map_to_selection(selection);
                    axial_holes::step_corner_specs(features, &sel, hole, machine, allowance, strict)
                },
                hole_operations: |features, selection, hole, stock, cutting| {
                    let sel = json_map_to_selection(selection);
                    axial_holes::hole_operations(features, &sel, hole, stock, cutting).map_err(
                        |err| match err {
                            axial_holes::HoleOperationsError::Planning(hp) => {
                                uploaded_turning::HoleOpsError::HolePlanning(hp.blockers)
                            }
                            axial_holes::HoleOperationsError::Other(e) => {
                                uploaded_turning::HoleOpsError::Other(e)
                            }
                        },
                    )
                },
                reamer_cutting_polygon: |tool| {
                    Ok(axial_holes::reamer_cutting_polygon(tool)?
                        .into_iter()
                        .map(|(z, r)| [z, r])
                        .collect())
                },
                taper_reamer_polygon: |row| {
                    Ok(axial_holes::taper_reamer_polygon(row)?
                        .into_iter()
                        .map(|(z, r)| [z, r])
                        .collect())
                },
            },
        );
        #[cfg(feature = "full-3d-sim")]
        uploaded_turning::register_run_common_pipeline(|geometry, request, emit_nc| {
            general_pipeline::run_common_pipeline(geometry, request, emit_nc, None, false, None)
        });

        // 20. axial_holes -> uploaded_turning
        axial_holes::register_uploaded_turning_hole_hooks(axial_holes::UploadedTurningHoleHooks {
            // Python passes the request material (a name or a D2O material object) as it is.
            candidates: uploaded_turning::_candidates,
            quantity: uploaded_turning::_quantity,
            groove_owned: uploaded_turning::_groove_owned,
            cutting_polygon: |tool, role| {
                Ok(uploaded_turning::_cutting_polygon(tool, role)?
                    .into_iter()
                    .map(|[z, r]| (z, r))
                    .collect())
            },
        });

        // 21. feasibility_api -> feasibility
        #[cfg(feature = "native-runtime")]
        feasibility_api::register_feasibility_check(std::sync::Arc::new(|step_path, request| {
            Ok(feasibility::check(
                step_path,
                &sc_py::Value::Object(request.clone()),
            ))
        }));

        // 22. job_api -> v1_engine capabilities
        #[cfg(feature = "native-runtime")]
        job_api::register_engine_capabilities(std::sync::Arc::new(v1_engine::capabilities));

        // 23. feasibility -> v1_engine hooks
        #[cfg(feature = "full-3d-sim")]
        feasibility::register_v1_engine_hooks(feasibility::FeasibilityV1EngineHooks {
            engine_version: || v1_engine::ENGINE_VERSION,
            block: |result, code, message, feature_ids, reason, values, tool_role| {
                let _ = v1_engine::_block(
                    result,
                    code,
                    message,
                    feature_ids,
                    reason,
                    values,
                    tool_role,
                );
            },
            cover_features: |result, planned, feature_map, inherited_ids, aliases, work, split| {
                let _ = v1_engine::_cover_features(
                    result,
                    planned,
                    feature_map,
                    inherited_ids,
                    aliases,
                    work,
                    split,
                );
            },
            run_once: |step_path, request, result, max_tier, cache, reverse, handoff| {
                let handoff_vec: Vec<sc_py::JsonMap<String, sc_py::Value>> = handoff
                    .and_then(sc_py::Value::as_array)
                    .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
                    .unwrap_or_default();
                let mut side = v1_engine::RunSideState::default();
                let v1_cache_arc = cache.map(|sc| {
                    let entry = sc.entry("v1_cache".to_string()).or_insert_with(|| {
                        std::sync::Arc::new(std::sync::Mutex::new(v1_engine::V1Cache::default()))
                    });
                    entry
                        .clone()
                        .downcast::<std::sync::Mutex<v1_engine::V1Cache>>()
                        .unwrap_or_else(|_| {
                            std::sync::Arc::new(
                                std::sync::Mutex::new(v1_engine::V1Cache::default()),
                            )
                        })
                });
                let run_with_cache = |c: Option<&mut v1_engine::V1Cache>| {
                    let mut opts = v1_engine::RunOptions {
                        max_tier,
                        cache: c,
                        second: None,
                        handoff: handoff_vec,
                        reverse,
                        jaw_clearance: 0.0,
                        deadline: None,
                    };
                    match v1_engine::_run_once(
                        step_path, request, result, &mut side, None, None, None, &mut opts,
                    ) {
                        Ok(())
                        | Err(v1_engine::V1ControlError::Decided)
                        | Err(v1_engine::V1ControlError::PlanOnlyDone) => Ok(()),
                        Err(v1_engine::V1ControlError::Timeout(msg)) => {
                            Err(sc_py::ScError::TimeoutError(msg))
                        }
                        Err(v1_engine::V1ControlError::Error(e)) => Err(e),
                    }
                };
                let res = if let Some(arc) = v1_cache_arc {
                    let mut guard = arc.lock().unwrap_or_else(|e| e.into_inner());
                    run_with_cache(Some(&mut *guard))
                } else {
                    run_with_cache(None)
                };
                // Python keeps the milling hand-offs in result["_handoffs"] (v1_engine._planning_blockers);
                // feasibility._job pops them for the hand-off retry (step-classifier#281).
                v1_engine::put_handoffs(result, &side.handoffs);
                res
            },
            run_second_setup: |step_path,
                               request,
                               result,
                               split,
                               carry_shape,
                               max_tier,
                               cache,
                               regions| {
                let mut side = v1_engine::RunSideState::default();
                let mut final_faces: Option<sc_py::IndexMap<String, Vec<i64>>> = None;
                let carry_owned: sc_occ::TopoDS::TopoDS_Shape = match carry_shape {
                    Some(sh) => sh.clone(),
                    None => {
                        // A SectionTarget forwards `shape` to its 3D geometry.
                        let g3d = crate::section_target::geometry_3d(&split.geometry)?;
                        v1_engine::extract_shape(&g3d)?.clone()
                    }
                };
                let v1_cache_arc = cache.map(|sc| {
                    let entry = sc.entry("v1_cache".to_string()).or_insert_with(|| {
                        std::sync::Arc::new(std::sync::Mutex::new(v1_engine::V1Cache::default()))
                    });
                    entry
                        .clone()
                        .downcast::<std::sync::Mutex<v1_engine::V1Cache>>()
                        .unwrap_or_else(|_| {
                            std::sync::Arc::new(
                                std::sync::Mutex::new(v1_engine::V1Cache::default()),
                            )
                        })
                });
                let mut local_cache = v1_engine::V1Cache::default();
                let res = if let Some(arc) = v1_cache_arc {
                    let mut guard = arc.lock().unwrap_or_else(|e| e.into_inner());
                    v1_engine::_run_second_setup(
                        step_path,
                        request,
                        result,
                        &mut side,
                        None,
                        None,
                        split,
                        &carry_owned,
                        max_tier,
                        &mut *guard,
                        regions,
                        &[],
                        None,
                        None,
                        &[],
                        &mut final_faces,
                    )
                } else {
                    v1_engine::_run_second_setup(
                        step_path,
                        request,
                        result,
                        &mut side,
                        None,
                        None,
                        split,
                        &carry_owned,
                        max_tier,
                        &mut local_cache,
                        regions,
                        &[],
                        None,
                        None,
                        &[],
                        &mut final_faces,
                    )
                };
                match res {
                    Ok(_)
                    | Err(v1_engine::V1ControlError::Decided)
                    | Err(v1_engine::V1ControlError::PlanOnlyDone) => Ok(()),
                    Err(v1_engine::V1ControlError::Timeout(msg)) => {
                        Err(sc_py::ScError::TimeoutError(msg))
                    }
                    Err(v1_engine::V1ControlError::Error(e)) => Err(e),
                }
            },
            hands_off: v1_engine::_hands_off,
            holding_blockers: v1_engine::_holding_blockers,
            tool_change_seconds: v1_engine::_tool_change_seconds,
            tailstock_stop_s: v1_engine::_tailstock_stop_s,
        });
    });
}

