//! Read-only adapters for existing native IRs. No path generation or posting.
//! Ported 1:1 from `lathe_cam/motion_contracts.py`.

use sc_py::{IndexMap, JsonMap, ScResult, Value};

use crate::cam_resources::{
    declared, finite, DeclaredValue, FeedContract, MotionEvent, MotionPoint, MotionStream,
    SourceRecord, SpindleSynchronization,
};
use crate::frame_contracts::radius_from_diameter;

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

// py: lathe_cam/motion_contracts.py::number @ 1cbead817bda
pub fn number(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    if finite(v) {
        v.as_f64()
    } else {
        None
    }
}

// py: lathe_cam/motion_contracts.py::point_zr @ 3cba1e0b79a3
pub fn point_zr(value: Option<&Value>, frame_id: &str, phase: bool) -> Option<MotionPoint> {
    let arr = value?.as_array()?;
    let min_len = if phase { 3 } else { 2 };
    if arr.len() < min_len {
        return None;
    }
    let mut linear_mm = IndexMap::new();
    linear_mm.insert("Z".to_string(), number(Some(&arr[0])));
    linear_mm.insert("R".to_string(), number(Some(&arr[1])));
    Some(MotionPoint {
        frame_id: frame_id.to_string(),
        linear_mm,
        rotary_deg: IndexMap::new(),
        spindle_phase_deg: if phase { number(Some(&arr[2])) } else { None },
    })
}

// py: lathe_cam/motion_contracts.py::adapt_turning_motion @ 1caafa5ce84f
pub fn adapt_turning_motion(
    ir: &Value,
    tools_by_operation: &IndexMap<String, String>,
    requirements_by_operation: &IndexMap<String, Vec<String>>,
) -> ScResult<MotionStream> {
    let source = SourceRecord::capture(ir, "toolpath_ir");
    let mut stream = MotionStream {
        stream_id: "turning:motion".to_string(),
        events: Vec::new(),
        source,
        native_convention: "legacy_X_diameter_Z_mm".to_string(),
        initial_position: None,
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    let empty = JsonMap::new();
    let ir_map = ir.as_object().unwrap_or(&empty);
    let schema_ok = match ir_map.get("schema_version") {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) if s == "lathe-toolpath-ir/v1" => true,
        _ => false,
    };
    if !schema_ok
        || ir_map.get("units").and_then(Value::as_str) != Some("mm")
        || ir_map.get("x_mode").and_then(Value::as_str) != Some("diameter")
    {
        stream.limitations.push(
            "Native units/X mode unavailable or unsupported; original IR retained without conversion."
                .to_string(),
        );
        stream.seal()?;
        return Ok(stream);
    }

    let make_point = |row: Option<&Value>| -> ScResult<Option<MotionPoint>> {
        let Some(map) = row.and_then(Value::as_object) else {
            return Ok(None);
        };
        let x = map.get("x_mm");
        let r = match x.filter(|v| finite(v)).and_then(Value::as_f64) {
            Some(xv) => Some(radius_from_diameter(xv)?),
            None => None,
        };
        let mut linear_mm = IndexMap::new();
        linear_mm.insert("R".to_string(), r);
        linear_mm.insert("Z".to_string(), number(map.get("z_mm")));
        Ok(Some(MotionPoint {
            frame_id: "turning_spindle".to_string(),
            linear_mm,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        }))
    };

    let mut previous = make_point(ir_map.get("initial_position"))?;
    stream.initial_position = previous.clone();

    let mut groups: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(pgs) = ir_map.get("pass_groups").and_then(Value::as_array) {
        for g in pgs {
            if let Some(gm) = g.as_object() {
                if let Some(oid) = gm.get("op_id") {
                    groups.insert(val_to_str(Some(oid)), gm);
                }
            }
        }
    }

    if let Some(moves) = ir_map.get("moves").and_then(Value::as_array) {
        for (i, mv_val) in moves.iter().enumerate() {
            let mv = mv_val.as_object().unwrap_or(&empty);
            let raw_op_id = mv.get("op_id");
            let op_key = match raw_op_id {
                Some(v) => val_to_str(Some(v)),
                None => "unresolved".to_string(),
            };
            let op_id = format!("turning:{op_key}");
            let group = raw_op_id
                .and_then(|v| groups.get(&val_to_str(Some(v))).copied())
                .unwrap_or(&empty);
            let comp_val = group
                .get("compensation")
                .filter(|v| v.is_object())
                .cloned()
                .unwrap_or_else(|| Value::Object(JsonMap::new()));
            let comp_map = comp_val.as_object().unwrap_or(&empty);
            let native_kind = mv
                .get("move_type")
                .and_then(Value::as_str)
                .map(ToString::to_string);
            let kind: &'static str = match native_kind.as_deref() {
                Some("rapid") => "rapid",
                Some("linear") => "linear",
                Some("arc_cw") => "arc_cw",
                Some("arc_ccw") => "arc_ccw",
                Some("g71" | "g70") => "native_cycle",
                _ => "unmapped",
            };
            let endpoint = make_point(Some(mv_val))?;
            let reference = if mv.get("coordinate_frame").and_then(Value::as_str) == Some("contour")
            {
                "contour".to_string()
            } else {
                comp_map
                    .get("tool_reference")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .unwrap_or("unresolved")
                    .to_string()
            };
            let mut params: IndexMap<String, DeclaredValue> = IndexMap::new();
            for k in ["g71", "g70", "tool_id", "coordinate_frame", "phase"] {
                if let Some(v) = mv.get(k) {
                    params.insert(
                        k.to_string(),
                        declared(
                            Some(v.clone()),
                            None,
                            None,
                            Some(&format!("toolpath_ir.moves[{i}].{k}")),
                            None,
                        ),
                    );
                }
            }
            let arc_center = if matches!(native_kind.as_deref(), Some("arc_cw" | "arc_ccw")) {
                let mut m = IndexMap::new();
                m.insert("R".to_string(), number(mv.get("i_mm")));
                m.insert("Z".to_string(), number(mv.get("k_mm")));
                m
            } else {
                IndexMap::new()
            };
            let req_ids = requirements_by_operation
                .get(&op_id)
                .cloned()
                .unwrap_or_default();
            stream.events.push(MotionEvent {
                event_id: format!("turning:motion:{i}"),
                kind: kind.to_string(),
                operation_id: Some(op_id.clone()),
                tool_id: tools_by_operation.get(&op_id).cloned(),
                setup_id: Some("turning:setup".to_string()),
                start: previous.clone(),
                end: endpoint.clone(),
                feed: FeedContract {
                    mode: "per_revolution".to_string(),
                    value: number(mv.get("feed_mm_rev")),
                    unit: Some("mm/rev".to_string()),
                },
                spindle_rpm: number(mv.get("spindle_rpm")),
                synchronization: None,
                reference_point: reference,
                compensation: declared(
                    Some(comp_val),
                    None,
                    None,
                    Some("toolpath_ir.pass_groups.compensation"),
                    None,
                ),
                arc_center_offset_mm: arc_center,
                plane: Some("ZR".to_string()),
                requirement_ids: req_ids,
                source_path: format!("toolpath_ir.moves[{i}]"),
                native_kind,
                parameters: params,
            });
            // A cycle endpoint is not inferred from its nominal move record.
            previous = if matches!(kind, "rapid" | "linear" | "arc_cw" | "arc_ccw") {
                endpoint
            } else {
                None
            };
        }
    }

    stream.limitations.extend([
        "Offsets remain unapplied; legacy post/offline placement owns their application."
            .to_string(),
        "Native cycles remain opaque; no cycle expansion or additional transition is inferred."
            .to_string(),
        "Tool/spindle/coolant changes absent from the native IR are not invented.".to_string(),
    ]);
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/motion_contracts.py::adapt_preparation_motion @ 4a793eeca59d
pub fn adapt_preparation_motion(
    ir: &Value,
    tools_by_token: &IndexMap<String, String>,
    references_by_token: &IndexMap<String, String>,
) -> ScResult<MotionStream> {
    let mut stream = MotionStream {
        stream_id: "preparation:motion".to_string(),
        events: Vec::new(),
        source: SourceRecord::capture(ir, "preparation_execution.ir"),
        native_convention: "legacy_ZR_radius_mm_original_spindle; feed_mm_min".to_string(),
        initial_position: None,
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    let empty = JsonMap::new();
    let ir_map = ir.as_object().unwrap_or(&empty);
    let schema_ok = match ir_map.get("schema_version") {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) if s == "preparation-ir/v1" => true,
        _ => false,
    };
    if !schema_ok {
        stream.limitations.push(
            "Unsupported native preparation schema; original IR retained without interpretation."
                .to_string(),
        );
        stream.seal()?;
        return Ok(stream);
    }
    let mut comp_obj = JsonMap::new();
    comp_obj.insert("owner".to_string(), Value::String("engine".to_string()));
    comp_obj.insert("posted_mode".to_string(), Value::String("G40".to_string()));
    let comp_val = Value::Object(comp_obj);

    if let Some(moves) = ir_map.get("moves").and_then(Value::as_array) {
        for (i, mv_val) in moves.iter().enumerate() {
            let mv = mv_val.as_object().unwrap_or(&empty);
            let sid = mv.get("setup").filter(|v| !v.is_null());
            let setup_id = sid.map(|s| format!("preparation:setup:{}", val_to_str(Some(s))));
            let start = point_zr(mv.get("start"), "original_spindle", false);
            let end = point_zr(mv.get("end"), "original_spindle", false);
            let mode = mv.get("mode").and_then(Value::as_str);
            let kind = match mode {
                Some("rapid") => "rapid",
                Some("feed") => "linear",
                _ => "unmapped",
            };
            let tool_tok = mv.get("tool").and_then(Value::as_str);
            let tool_id = tool_tok.and_then(|t| tools_by_token.get(t).cloned());
            let ref_pt = tool_tok
                .and_then(|t| references_by_token.get(t).cloned())
                .unwrap_or_else(|| "unresolved".to_string());
            stream.events.push(MotionEvent {
                event_id: format!("preparation:motion:{i}"),
                kind: kind.to_string(),
                operation_id: Some("preparation".to_string()),
                tool_id,
                setup_id,
                start,
                end,
                feed: FeedContract {
                    mode: "per_minute".to_string(),
                    value: number(mv.get("feed_mm_min")),
                    unit: Some("mm/min".to_string()),
                },
                spindle_rpm: number(mv.get("rpm")),
                synchronization: None,
                reference_point: ref_pt,
                compensation: declared(
                    Some(comp_val.clone()),
                    None,
                    Some("preparation_native_contract"),
                    None,
                    None,
                ),
                arc_center_offset_mm: IndexMap::new(),
                plane: Some("ZR".to_string()),
                requirement_ids: Vec::new(),
                source_path: format!("preparation_execution.ir.moves[{i}]"),
                native_kind: mode.map(ToString::to_string),
                parameters: IndexMap::new(),
            });
        }
    }
    stream.initial_position = stream.events.first().and_then(|e| e.start.clone());
    stream.limitations.push(
        "Motion stays in original spindle coordinates; setup-local posting transforms are separate."
            .to_string(),
    );
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/motion_contracts.py::adapt_local_preparation_motion @ e736212691a6
pub fn adapt_local_preparation_motion(
    blank: &Value,
    operation_id: &str,
    tool_id: Option<&str>,
    setup_id: Option<&str>,
    source_path: &str,
    requirements: &[String],
) -> ScResult<MotionStream> {
    let stream_id = format!("{operation_id}:motion");
    let mut stream = MotionStream {
        stream_id: stream_id.clone(),
        events: Vec::new(),
        source: SourceRecord::capture(blank, source_path),
        native_convention: "legacy_local_blank_ZR_radius_mm".to_string(),
        initial_position: None,
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    let empty = JsonMap::new();
    let blank_map = blank.as_object().unwrap_or(&empty);
    let mut comp_obj = JsonMap::new();
    comp_obj.insert("owner".to_string(), Value::String("engine".to_string()));
    comp_obj.insert("posted_mode".to_string(), Value::String("G40".to_string()));
    let comp_val = Value::Object(comp_obj);

    if let Some(history) = blank_map.get("history").and_then(Value::as_array) {
        for (i, mv_val) in history.iter().enumerate() {
            let mv = mv_val.as_object().unwrap_or(&empty);
            let mode = mv.get("mode").and_then(Value::as_str);
            let kind = match mode {
                Some("rapid") => "rapid",
                Some("feed") => "linear",
                _ => "unmapped",
            };
            stream.events.push(MotionEvent {
                event_id: format!("{stream_id}:{i}"),
                kind: kind.to_string(),
                operation_id: Some(operation_id.to_string()),
                tool_id: tool_id.map(ToString::to_string),
                setup_id: setup_id.map(ToString::to_string),
                start: point_zr(mv.get("start"), "original_spindle", false),
                end: point_zr(mv.get("end"), "original_spindle", false),
                feed: FeedContract::default(),
                spindle_rpm: None,
                synchronization: None,
                reference_point: "nose_centre".to_string(),
                compensation: declared(
                    Some(comp_val.clone()),
                    None,
                    Some("local_blank_native_contract"),
                    None,
                    None,
                ),
                arc_center_offset_mm: IndexMap::new(),
                plane: Some("ZR".to_string()),
                requirement_ids: requirements.to_vec(),
                source_path: format!("{source_path}.history[{i}]"),
                native_kind: mode.map(ToString::to_string),
                parameters: IndexMap::new(),
            });
        }
    }
    stream.initial_position = stream.events.first().and_then(|e| e.start.clone());
    stream.limitations.push(
        "Native local-blank history omits feed mode/RPM; these remain unknown, not inferred from F0.1."
            .to_string(),
    );
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/motion_contracts.py::adapt_thread_motion @ 81eafe40e1f8
pub fn adapt_thread_motion(
    ir: &Value,
    operation_id: &str,
    tool_id: Option<&str>,
    setup_id: Option<&str>,
    source_path: &str,
    requirements: &[String],
) -> ScResult<MotionStream> {
    let stream_id = format!("{operation_id}:motion");
    let mut stream = MotionStream {
        stream_id: stream_id.clone(),
        events: Vec::new(),
        source: SourceRecord::capture(ir, source_path),
        native_convention: "legacy_ZR_radius_mm_unwrapped_spindle_phase_deg".to_string(),
        initial_position: None,
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    let empty = JsonMap::new();
    let ir_map = ir.as_object().unwrap_or(&empty);
    let schema_ok = match ir_map.get("schema_version") {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) if s == "synchronized-thread-ir/v1" => true,
        _ => false,
    };
    if !schema_ok {
        stream.limitations.push(
            "Unsupported native thread schema; original IR retained without interpretation."
                .to_string(),
        );
        stream.seal()?;
        return Ok(stream);
    }
    let mut comp_obj = JsonMap::new();
    comp_obj.insert("owner".to_string(), Value::String("engine".to_string()));
    comp_obj.insert("posted_mode".to_string(), Value::String("G40".to_string()));
    let comp_val = Value::Object(comp_obj);
    let seg_names = ["entry", "cut", "pullout", "return"];

    if let Some(passes) = ir_map.get("passes").and_then(Value::as_array) {
        for (i, row_val) in passes.iter().enumerate() {
            let row = row_val.as_object().unwrap_or(&empty);
            let points = row.get("points").and_then(Value::as_array);
            let Some(pts) = points.filter(|p| p.len() == 4) else {
                stream.limitations.push(format!(
                    "Pass {i} has no complete four-point native definition."
                ));
                continue;
            };
            let sync = SpindleSynchronization {
                spindle_id: "main".to_string(),
                lead_mm: number(row.get("lead_mm")),
                signed_lead_mm: number(row.get("signed_lead_mm")),
                start_index: row.get("start_index").and_then(Value::as_i64),
                pass_index: row.get("pass_index").and_then(Value::as_i64),
            };
            let mut poses: Vec<Option<MotionPoint>> = pts
                .iter()
                .map(|p| point_zr(Some(p), "original_spindle", true))
                .collect();
            poses.push(point_zr(row.get("return_point"), "original_spindle", true));
            let entry_kind =
                if row.get("entry_mode").and_then(Value::as_str) == Some("synchronized") {
                    "synchronized_linear"
                } else {
                    "rapid"
                };
            let kinds = [
                entry_kind,
                "synchronized_linear",
                "synchronized_linear",
                "rapid",
            ];
            for (j, kind) in kinds.iter().enumerate() {
                let synchronized = *kind == "synchronized_linear";
                let mut params = IndexMap::new();
                params.insert(
                    "segment".to_string(),
                    declared(
                        Some(Value::String(seg_names[j].to_string())),
                        None,
                        None,
                        None,
                        None,
                    ),
                );
                params.insert(
                    "pass_index".to_string(),
                    declared(row.get("pass_index").cloned(), None, None, None, None),
                );
                params.insert(
                    "start_index".to_string(),
                    declared(row.get("start_index").cloned(), None, None, None, None),
                );
                stream.events.push(MotionEvent {
                    event_id: format!("{stream_id}:{i}:{j}"),
                    kind: (*kind).to_string(),
                    operation_id: Some(operation_id.to_string()),
                    tool_id: tool_id.map(ToString::to_string),
                    setup_id: setup_id.map(ToString::to_string),
                    start: poses[j].clone(),
                    end: poses[j + 1].clone(),
                    feed: if synchronized {
                        FeedContract {
                            mode: "synchronized_lead".to_string(),
                            value: sync.lead_mm,
                            unit: Some("mm/rev".to_string()),
                        }
                    } else {
                        FeedContract::default()
                    },
                    spindle_rpm: None,
                    synchronization: if synchronized {
                        Some(sync.clone())
                    } else {
                        None
                    },
                    reference_point: "thread_tip".to_string(),
                    compensation: declared(
                        Some(comp_val.clone()),
                        None,
                        Some("thread_native_contract"),
                        None,
                        None,
                    ),
                    arc_center_offset_mm: IndexMap::new(),
                    plane: Some("ZR".to_string()),
                    requirement_ids: requirements.to_vec(),
                    source_path: format!("{source_path}.passes[{i}]"),
                    native_kind: Some("thread_pass_segment".to_string()),
                    parameters: params,
                });
            }
        }
    }

    stream.initial_position = stream.events.first().and_then(|e| e.start.clone());
    stream.limitations.extend([
        "Unwrapped spindle phase is not a commanded machine C axis.".to_string(),
        "Only native pass segments are represented; initial/inter-pass positioning proof is not invented."
            .to_string(),
        "Native thread IR omits RPM and controller approval; post-specific teaching settings remain in the legacy post."
            .to_string(),
    ]);
    stream.seal()?;
    Ok(stream)
}
