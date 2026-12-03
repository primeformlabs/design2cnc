//! Synchronized 3D replay of a declared cutter on a cylindrical helix.

use sc_occ::BRepExtrema::BRepExtrema_DistShapeShape;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{
    finite_f64, DeclaredValue, FeedContract, MotionEvent, MotionPoint, MotionStream, SourceRecord,
    SpindleSynchronization, ToolContract,
};
use crate::helical_contact::{cutter_motion_bound, partition_cutter_motion};
use crate::helical_sweep::{helical_pipe_intervals, holder_separation, HelicalSweepBound};
use crate::milling_sweep::{boolean, volume};
use crate::stock_backend::{register_helical_replay, StockMotionResult};
use crate::thread_pose::interpolant_cell;
use crate::thread_strategies::plan_common_thread_passes;
use crate::tooling::known;
use crate::turning_strategies::cutting_polygon;
use crate::volume_check::ACCEPTANCE_MM3;

pub struct HelicalReplayResult {
    pub report: JsonMap<String, Value>,
    pub shape: TopoDS_Shape,
}

fn stock_backend_adapter(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
) -> StockMotionResult {
    let owned_fixtures: Vec<TopoDS_Shape> = fixtures.iter().map(|s| (*s).clone()).collect();
    let res = replay(
        stream,
        stock,
        tools,
        protected,
        &owned_fixtures,
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        (1.0, 0.0, 0.0),
    );
    StockMotionResult {
        report: res.report,
        shape: res.shape,
    }
}

/// Wire `helical_replay::replay` into `stock_backend`'s `OnceLock` hook.
pub fn register_with_stock_backend() {
    register_helical_replay(stock_backend_adapter);
}

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    let v = v.ok_or_else(|| ScError::KeyError("missing float".to_string()))?;
    if v.is_boolean() {
        return Err(ScError::TypeError("expected number, got bool".to_string()));
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn parse_poly_pairs(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected polygon sequence".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for pt in arr {
        let p = pt
            .as_array()
            .ok_or_else(|| ScError::TypeError("expected 2-element point".to_string()))?;
        if p.len() != 2 {
            return Err(ScError::ValueError("expected 2-element point".to_string()));
        }
        out.push((val_f64(p.first())?, val_f64(p.get(1))?));
    }
    Ok(out)
}

fn make_zr_point(frame_id: &str, z: f64, r: f64, phase: f64) -> MotionPoint {
    let mut linear_mm = IndexMap::new();
    linear_mm.insert("Z".to_string(), Some(z));
    linear_mm.insert("R".to_string(), Some(r));
    MotionPoint {
        frame_id: frame_id.to_string(),
        linear_mm,
        rotary_deg: IndexMap::new(),
        spindle_phase_deg: Some(phase),
    }
}

fn default_declared() -> DeclaredValue {
    DeclaredValue {
        value: Value::Null,
        unit: None,
        state: "unknown".to_string(),
        basis: "unavailable".to_string(),
        source_path: String::new(),
    }
}

fn make_sync_event(
    event_id: String,
    operation: &str,
    tool_id: &str,
    setup_id: &str,
    start: MotionPoint,
    end: MotionPoint,
    feed: FeedContract,
    rpm: f64,
    sync: SpindleSynchronization,
) -> MotionEvent {
    MotionEvent {
        event_id,
        kind: "synchronized".to_string(),
        operation_id: Some(operation.to_string()),
        tool_id: Some(tool_id.to_string()),
        setup_id: Some(setup_id.to_string()),
        start: Some(start),
        end: Some(end),
        feed,
        spindle_rpm: Some(rpm),
        synchronization: Some(sync),
        reference_point: "unresolved".to_string(),
        compensation: default_declared(),
        arc_center_offset_mm: IndexMap::new(),
        plane: None,
        requirement_ids: Vec::new(),
        source_path: String::new(),
        native_kind: None,
        parameters: IndexMap::new(),
    }
}

// py: lathe_cam/helical_replay.py::_point @ a42af9cef744
pub fn _point(event: &MotionEvent, which: &str) -> ScResult<[f64; 3]> {
    let point = match which {
        "start" => event.start.as_ref(),
        "end" => event.end.as_ref(),
        _ => None,
    };
    let Some(point) = point else {
        return Err(ScError::ValueError(
            "synchronized point requires Z, R and spindle phase".to_string(),
        ));
    };
    let has_zr = point.linear_mm.len() == 2
        && point.linear_mm.contains_key("Z")
        && point.linear_mm.contains_key("R");
    let (Some(phase), true) = (point.spindle_phase_deg, has_zr) else {
        return Err(ScError::ValueError(
            "synchronized point requires Z, R and spindle phase".to_string(),
        ));
    };
    let z = point
        .linear_mm
        .get("Z")
        .copied()
        .flatten()
        .ok_or_else(|| ScError::ValueError("nonfinite synchronized position".to_string()))?;
    let r = point
        .linear_mm
        .get("R")
        .copied()
        .flatten()
        .ok_or_else(|| ScError::ValueError("nonfinite synchronized position".to_string()))?;
    let values = [z, r, phase];
    if !values.iter().all(|&v| finite_f64(v)) {
        return Err(ScError::ValueError(
            "nonfinite synchronized position".to_string(),
        ));
    }
    Ok(values)
}

// py: lathe_cam/helical_replay.py::synchronized_stream @ c26a44ca8b16
pub fn synchronized_stream(
    feature: &JsonMap<String, Value>,
    tool: &ToolContract,
    task: &JsonMap<String, Value>,
    frame_id: &str,
) -> ScResult<MotionStream> {
    let Some(lead) = opt_f64(feature.get("signed_lead_mm")).filter(|&v| v.is_finite() && v != 0.0)
    else {
        return Err(ScError::ValueError("helical_lead_unresolved".to_string()));
    };
    let z0 = val_f64(feature.get("z_min_mm"))?;
    let z1 = val_f64(feature.get("z_max_mm"))?;
    let radius = val_f64(task.get("clearance_radius_mm"))?;
    let phase0 = 0.0_f64;
    let phase1 = 360.0 * (z1 - z0) / lead;
    let polygon = cutting_polygon(tool)?;
    let pieces = _declared_pieces(&polygon, [z0, radius, phase0], [z1, radius, phase1])?;
    let total_vol: f64 = pieces
        .iter()
        .map(|p| opt_f64(p.get("possible_volume_mm3")).unwrap_or(0.0))
        .sum();
    if total_vol > ACCEPTANCE_MM3 {
        return Err(ScError::ValueError(
            "continuous_helical_error_volume_exceeds_acceptance".to_string(),
        ));
    }
    let feed = FeedContract {
        mode: "synchronized_lead".to_string(),
        value: Some(lead.abs()),
        unit: Some("mm/rev".to_string()),
    };
    let sync = SpindleSynchronization {
        spindle_id: "main".to_string(),
        lead_mm: Some(lead.abs()),
        signed_lead_mm: Some(lead),
        start_index: None,
        pass_index: None,
    };
    let mut points = vec![make_zr_point(frame_id, z0, radius, phase0)];
    for piece in &pieces {
        let pz = val_f64(
            piece
                .get("z_mm")
                .and_then(Value::as_array)
                .and_then(|a| a.get(1)),
        )?;
        let pr = val_f64(
            piece
                .get("radius_mm")
                .and_then(Value::as_array)
                .and_then(|a| a.get(1)),
        )?;
        let pph = val_f64(
            piece
                .get("phase_deg")
                .and_then(Value::as_array)
                .and_then(|a| a.get(1)),
        )?;
        points.push(make_zr_point(frame_id, pz, pr, pph));
    }
    let operation = task
        .get("operation_id")
        .and_then(Value::as_str)
        .unwrap_or("thread");
    let setup_id = task
        .get("setup_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("setup_id".to_string()))?;
    let rpm = val_f64(
        task.get("cutting")
            .and_then(Value::as_object)
            .and_then(|c| c.get("rpm")),
    )?;
    let events: Vec<MotionEvent> = (0..points.len() - 1)
        .map(|index| {
            make_sync_event(
                format!("thread:{index}"),
                operation,
                &tool.tool_id,
                setup_id,
                points[index].clone(),
                points[index + 1].clone(),
                feed.clone(),
                rpm,
                sync.clone(),
            )
        })
        .collect();
    let mut src_val = JsonMap::new();
    src_val.insert(
        "feature".to_string(),
        feature
            .get("feature_id")
            .cloned()
            .ok_or_else(|| ScError::KeyError("feature_id".to_string()))?,
    );
    let mut stream = MotionStream {
        stream_id: "thread:motion".to_string(),
        events,
        source: SourceRecord::capture(&Value::Object(src_val), "helical_replay"),
        native_convention: "stepsorter_turning_v2".to_string(),
        initial_position: Some(points[0].clone()),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/helical_replay.py::measured_thread_stream @ deddc07f9667
pub fn measured_thread_stream(
    feature: &JsonMap<String, Value>,
    tool: &ToolContract,
    task: &JsonMap<String, Value>,
    frame_id: &str,
) -> ScResult<MotionStream> {
    let cutting = task
        .get("cutting")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("cutting".to_string()))?;
    let acc = task
        .get("accessible_z_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("accessible_z_mm".to_string()))?;
    if acc.len() != 2 {
        return Err(ScError::ValueError(
            "accessible_z_mm must have 2 elements".to_string(),
        ));
    }
    let accessible_z = (val_f64(acc.first())?, val_f64(acc.get(1))?);
    let plan = plan_common_thread_passes(
        feature,
        tool,
        val_f64(task.get("start_radius_mm"))?,
        accessible_z,
        val_f64(cutting.get("radial_step_mm"))?,
        val_f64(cutting.get("minimum_chip_mm"))?,
        val_f64(cutting.get("clearance_mm"))?,
        cutting
            .get("infeed")
            .and_then(Value::as_str)
            .unwrap_or("radial"),
        cutting
            .get("spring_passes")
            .and_then(Value::as_i64)
            .unwrap_or(0),
        task.get("axial_direction")
            .and_then(Value::as_i64)
            .unwrap_or(1),
        task.get("runout_style")
            .and_then(Value::as_str)
            .unwrap_or("full_modeled_extent"),
    )?;
    let chains = plan
        .get("chains")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("chains".to_string()))?;
    if chains.len() != 1 {
        return Err(ScError::ValueError(
            "multi_start_phase_index_unresolved".to_string(),
        ));
    }
    let points_arr = chains[0]
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected chain points".to_string()))?;
    if points_arr.len() < 2 {
        return Err(ScError::ValueError(
            "thread pass motion unresolved".to_string(),
        ));
    }
    let mut points: Vec<[f64; 3]> = Vec::with_capacity(points_arr.len());
    for pt in points_arr {
        let a = pt
            .as_array()
            .ok_or_else(|| ScError::TypeError("expected 3-element point".to_string()))?;
        if a.len() != 3 {
            return Err(ScError::ValueError("expected 3-element point".to_string()));
        }
        points.push([val_f64(a.first())?, val_f64(a.get(1))?, val_f64(a.get(2))?]);
    }
    let polygon = cutting_polygon(tool)?;
    let mut pieces: Vec<JsonMap<String, Value>> = Vec::new();
    for w in points.windows(2) {
        pieces.extend(_declared_pieces(&polygon, w[0], w[1])?);
    }
    let total_vol: f64 = pieces
        .iter()
        .map(|p| opt_f64(p.get("possible_volume_mm3")).unwrap_or(0.0))
        .sum();
    if total_vol > ACCEPTANCE_MM3 {
        return Err(ScError::ValueError(
            "continuous_helical_error_volume_exceeds_acceptance".to_string(),
        ));
    }

    let lead = val_f64(feature.get("signed_lead_mm"))?;
    let mut chain = vec![make_zr_point(
        frame_id,
        points[0][0],
        points[0][1],
        points[0][2],
    )];
    for piece in &pieces {
        let previous = chain.last().unwrap();
        let z0 = val_f64(
            piece
                .get("z_mm")
                .and_then(Value::as_array)
                .and_then(|a| a.first()),
        )?;
        let z1 = val_f64(
            piece
                .get("z_mm")
                .and_then(Value::as_array)
                .and_then(|a| a.get(1)),
        )?;
        let r0 = val_f64(
            piece
                .get("radius_mm")
                .and_then(Value::as_array)
                .and_then(|a| a.first()),
        )?;
        let r1 = val_f64(
            piece
                .get("radius_mm")
                .and_then(Value::as_array)
                .and_then(|a| a.get(1)),
        )?;
        let ph0 = val_f64(
            piece
                .get("phase_deg")
                .and_then(Value::as_array)
                .and_then(|a| a.first()),
        )?;
        let ph1 = val_f64(
            piece
                .get("phase_deg")
                .and_then(Value::as_array)
                .and_then(|a| a.get(1)),
        )?;
        let prev_z = previous
            .linear_mm
            .get("Z")
            .copied()
            .flatten()
            .unwrap_or(0.0);
        let prev_r = previous
            .linear_mm
            .get("R")
            .copied()
            .flatten()
            .unwrap_or(0.0);
        let prev_ph = previous.spindle_phase_deg.unwrap_or(0.0);
        if (prev_z - z0).abs() > 1e-7 || (prev_r - r0).abs() > 1e-7 || (prev_ph - ph0).abs() > 1e-6
        {
            return Err(ScError::ValueError(
                "thread pass phase is not chronological".to_string(),
            ));
        }
        chain.push(make_zr_point(frame_id, z1, r1, ph1));
    }

    let feed = FeedContract {
        mode: "synchronized_lead".to_string(),
        value: Some(lead.abs()),
        unit: Some("mm/rev".to_string()),
    };
    let sync = SpindleSynchronization {
        spindle_id: "main".to_string(),
        lead_mm: Some(lead.abs()),
        signed_lead_mm: Some(lead),
        start_index: None,
        pass_index: None,
    };
    let operation = task
        .get("operation_id")
        .and_then(Value::as_str)
        .unwrap_or("thread");
    let setup_id = task
        .get("setup_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("setup_id".to_string()))?;
    let rpm = val_f64(cutting.get("rpm"))?;
    let events: Vec<MotionEvent> = (0..chain.len() - 1)
        .map(|index| {
            make_sync_event(
                format!("thread:{index}"),
                operation,
                &tool.tool_id,
                setup_id,
                chain[index].clone(),
                chain[index + 1].clone(),
                feed.clone(),
                rpm,
                sync.clone(),
            )
        })
        .collect();
    let pass_roles: Vec<Value> = plan
        .get("passes")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|item| item.as_object()?.get("role").cloned())
        .collect();
    let mut src_val = JsonMap::new();
    src_val.insert(
        "feature".to_string(),
        feature.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    src_val.insert("passes".to_string(), Value::Array(pass_roles));
    let mut stream = MotionStream {
        stream_id: "thread:motion".to_string(),
        events,
        source: SourceRecord::capture(&Value::Object(src_val), "helical_replay"),
        native_convention: "stepsorter_turning_v2".to_string(),
        initial_position: Some(chain[0].clone()),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/helical_replay.py::_declared_pieces @ 983edff557e2
pub fn _declared_pieces(
    polygon: &[(f64, f64)],
    start: [f64; 3],
    end: [f64; 3],
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if (start[1] - end[1]).abs() <= 1e-9 {
        let intervals = helical_pipe_intervals(polygon, &start, &end, 1e-7);
        if intervals
            .iter()
            .any(|item| item.shape.is_none() || !item.within_volume_gate())
        {
            let reason = intervals
                .first()
                .and_then(|i| i.data.get("reason"))
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or("continuous_helical_error_bound_unknown");
            return Err(ScError::ValueError(reason.to_string()));
        }
        let total_vol: f64 = intervals
            .iter()
            .map(|item| item.possible_volume_mm3().unwrap_or(0.0))
            .sum();
        if total_vol > ACCEPTANCE_MM3 {
            return Err(ScError::ValueError(
                "continuous_helical_error_volume_exceeds_acceptance".to_string(),
            ));
        }
        return Ok(intervals
            .into_iter()
            .map(|item| {
                let mut m = JsonMap::new();
                m.insert(
                    "z_mm".to_string(),
                    item.data.get("z_mm").cloned().unwrap_or(Value::Null),
                );
                m.insert(
                    "radius_mm".to_string(),
                    item.data.get("radius_mm").cloned().unwrap_or(Value::Null),
                );
                m.insert(
                    "phase_deg".to_string(),
                    item.data.get("phase_deg").cloned().unwrap_or(Value::Null),
                );
                m.insert(
                    "possible_volume_mm3".to_string(),
                    item.data
                        .get("possible_volume_mm3")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                m
            })
            .collect());
    }
    let bound = partition_cutter_motion(polygon, start, end);
    let err_none = matches!(
        bound.get("continuous_error_bound_mm"),
        None | Some(Value::Null)
    );
    let within = bound
        .get("within_volume_gate")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    if err_none || !within {
        let reason = bound
            .get("reason")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("continuous_helical_error_bound_unknown");
        return Err(ScError::ValueError(reason.to_string()));
    }
    let windows = bound
        .get("windows")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("windows".to_string()))?;
    Ok(windows
        .iter()
        .filter_map(|v| v.as_object().cloned())
        .collect())
}

// py: lathe_cam/helical_replay.py::_shape_gap @ 3a2da11c4c73
pub fn _shape_gap(shape: &TopoDS_Shape, obstacle: &TopoDS_Shape) -> ScResult<f64> {
    let mut measure = BRepExtrema_DistShapeShape::new(shape, obstacle)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    measure
        .Perform()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !measure.IsDone() {
        return Err(ScError::ValueError(
            "thread holder clearance unresolved".to_string(),
        ));
    }
    let val = measure
        .Value()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !val.is_finite() {
        return Err(ScError::ValueError(
            "thread holder clearance unresolved".to_string(),
        ));
    }
    Ok(val)
}

// py: lathe_cam/helical_replay.py::_require_holder_clearance @ 96c11e40ed59
pub fn _require_holder_clearance(
    polygon: &[(f64, f64)],
    start: [f64; 3],
    end: [f64; 3],
    obstacles: &[&TopoDS_Shape],
) -> ScResult<f64> {
    let clearance = holder_separation(polygon, &start, &end, 1e-7);
    let sep = opt_f64(clearance.data.get("separation_mm"));
    let (Some(shape), Some(sep_mm)) = (clearance.shape.as_ref(), sep) else {
        let reason = clearance
            .data
            .get("reason")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("thread holder clearance unresolved");
        return Err(ScError::ValueError(reason.to_string()));
    };
    for obstacle in obstacles {
        if _shape_gap(shape, obstacle)? <= sep_mm {
            return Err(ScError::ValueError(
                "thread holder intersects stock or fixture".to_string(),
            ));
        }
    }
    Ok(sep_mm)
}

// py: lathe_cam/helical_replay.py::_sweep_contact @ 45e003daaaa9
pub fn _sweep_contact(intervals: &[HelicalSweepBound]) -> JsonMap<String, Value> {
    let pieces: Vec<JsonMap<String, Value>> = intervals
        .iter()
        .map(|item| {
            let mut m = JsonMap::new();
            for (k, v) in &item.data {
                if k != "shape" {
                    m.insert(k.clone(), v.clone());
                }
            }
            m
        })
        .collect();
    let known_vols: Vec<f64> = pieces
        .iter()
        .filter_map(|item| opt_f64(item.get("possible_volume_mm3")))
        .collect();
    let volume = if known_vols.is_empty() {
        None
    } else {
        Some(known_vols.iter().sum::<f64>())
    };
    let within = !known_vols.is_empty()
        && pieces
            .iter()
            .all(|item| item.get("within_volume_gate").and_then(Value::as_bool) == Some(true))
        && volume.is_some_and(|v| v <= ACCEPTANCE_MM3);

    let mut out = JsonMap::new();
    out.insert(
        "possible_volume_mm3".to_string(),
        volume.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert("exact_contact".to_string(), Value::Bool(false));
    out.insert("within_volume_gate".to_string(), Value::Bool(within));
    out.insert(
        "interval_count".to_string(),
        Value::from(pieces.len() as i64),
    );
    let first_reason = pieces
        .first()
        .and_then(|p| p.get("reason"))
        .cloned()
        .unwrap_or(Value::Null);
    out.insert(
        "intervals".to_string(),
        Value::Array(pieces.into_iter().map(Value::Object).collect()),
    );
    out.insert("reason".to_string(), first_reason);
    out
}

// py: lathe_cam/helical_replay.py::_occupied_solid @ 375e4fa077ef
pub fn _occupied_solid(
    polygon: &[(f64, f64)],
    start: [f64; 3],
    end: [f64; 3],
) -> ScResult<HelicalSweepBound> {
    let bound = cutter_motion_bound(polygon, start, end);
    if bound.get("within_volume_gate").and_then(Value::as_bool) != Some(true) {
        return Ok(HelicalSweepBound {
            data: bound,
            shape: None,
        });
    }
    let shape = interpolant_cell(polygon, start, end)?;
    Ok(HelicalSweepBound {
        data: bound,
        shape: Some(shape),
    })
}

// py: lathe_cam/helical_replay.py::replay @ 7ca8caf591a2
#[allow(clippy::too_many_arguments)]
pub fn replay(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[TopoDS_Shape],
    _origin: (f64, f64, f64),
    _axis: (f64, f64, f64),
    _radial: (f64, f64, f64),
) -> HelicalReplayResult {
    let mut current = stock.clone();
    let mut position = stream.initial_position.clone();
    let mut history: Vec<Value> = Vec::new();
    let mut evidence: Vec<Value> = Vec::new();

    let run =
        (|| -> ScResult<()> {
            if stream.current_identity()? != stream.content_sha256 {
                return Err(ScError::ValueError("motion identity changed".to_string()));
            }
            if !stream.events.iter().any(|e| e.synchronization.is_some()) {
                return Err(ScError::ValueError(
                    "synchronized helical motion required".to_string(),
                ));
            }
            for event in &stream.events {
                if event.start != position
                    || event.end.is_none()
                    || event.start.as_ref().map(|p| p.frame_id.as_str())
                        != event.end.as_ref().map(|p| p.frame_id.as_str())
                {
                    return Err(ScError::ValueError(
                        "synchronized motion is discontinuous".to_string(),
                    ));
                }
                let Some(ref sync) = event.synchronization else {
                    return Err(ScError::ValueError(
                        "synchronized helical motion required".to_string(),
                    ));
                };
                let Some(lead) = sync.signed_lead_mm.filter(|&l| l.is_finite() && l != 0.0) else {
                    return Err(ScError::ValueError(
                        "NC synchronization lead is unresolved".to_string(),
                    ));
                };
                if sync.lead_mm != Some(lead.abs()) {
                    return Err(ScError::ValueError(
                        "NC synchronization lead is unresolved".to_string(),
                    ));
                }
                let start = _point(event, "start")?;
                let end = _point(event, "end")?;
                let dz = end[0] - start[0];
                let predicted = lead * (end[2] - start[2]) / 360.0;
                if (dz - predicted).abs() > 1e-7 {
                    return Err(ScError::ValueError(
                        "synchronized lead/phase/direction disagree".to_string(),
                    ));
                }
                let Some(feed_val) = event.feed.value.filter(|&v| {
                    event.feed.mode == "synchronized_lead" && v.is_finite() && v > 0.0
                }) else {
                    return Err(ScError::ValueError(
                        "synchronized feed unresolved".to_string(),
                    ));
                };
                if (feed_val - lead.abs()).abs() > 1e-7 {
                    return Err(ScError::ValueError(
                        "synchronized feed is not the signed lead".to_string(),
                    ));
                }
                let tool_id = event
                    .tool_id
                    .as_deref()
                    .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
                let tool = tools
                    .get(tool_id)
                    .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;
                let polygon = cutting_polygon(tool)?;
                let holder = tool.noncutting.parameters.get("holder_zr_mm");
                if !known(holder) {
                    return Err(ScError::ValueError(
                        "thread holder geometry is unresolved".to_string(),
                    ));
                }
                let holder_poly = parse_poly_pairs(&holder.unwrap().value)?;
                let uncertainty = tool.cutting.parameters.get("measurement_uncertainty_mm");
                if !matches!(event.kind.as_str(), "synchronized" | "synchronized_linear") {
                    return Err(ScError::ValueError(
                        "synchronized helical motion required".to_string(),
                    ));
                }
                let sweeps = if (start[1] - end[1]).abs() <= 1e-9 {
                    helical_pipe_intervals(&polygon, &start, &end, 1e-7)
                } else {
                    vec![_occupied_solid(&polygon, start, end)?]
                };
                let mut contact = _sweep_contact(&sweeps);
                contact.insert(
                    "measurement_uncertainty_mm".to_string(),
                    if known(uncertainty) {
                        uncertainty.unwrap().value.clone()
                    } else {
                        Value::Null
                    },
                );
                let mut ev_row = JsonMap::new();
                ev_row.insert(
                    "event_id".to_string(),
                    Value::String(event.event_id.clone()),
                );
                ev_row.insert("contact".to_string(), Value::Object(contact.clone()));
                ev_row.insert("lead_mm".to_string(), Value::from(lead.abs()));
                ev_row.insert("signed_lead_mm".to_string(), Value::from(lead));
                ev_row.insert("phase_start_deg".to_string(), Value::from(start[2]));
                ev_row.insert("phase_end_deg".to_string(), Value::from(end[2]));
                evidence.push(Value::Object(ev_row));

                if sweeps
                    .iter()
                    .any(|item| item.shape.is_none() || !item.within_volume_gate())
                {
                    let reason = sweeps
                        .first()
                        .and_then(|s| s.data.get("reason"))
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or("continuous_helical_error_bound_unknown");
                    return Err(ScError::ValueError(reason.to_string()));
                }
                let possible_vol = val_f64(contact.get("possible_volume_mm3"))?;
                if possible_vol > ACCEPTANCE_MM3 {
                    return Err(ScError::ValueError(
                        "continuous_helical_error_volume_exceeds_acceptance".to_string(),
                    ));
                }

                if (start[1] - end[1]).abs() <= 1e-9 {
                    let mut obs: Vec<&TopoDS_Shape> = Vec::with_capacity(1 + fixtures.len());
                    obs.push(&current);
                    for f in fixtures {
                        obs.push(f);
                    }
                    _require_holder_clearance(&holder_poly, start, end, &obs)?;
                } else {
                    let holder_sweeps = vec![_occupied_solid(&holder_poly, start, end)?];
                    if holder_sweeps
                        .iter()
                        .any(|item| item.shape.is_none() || !item.within_volume_gate())
                    {
                        let reason = holder_sweeps
                            .first()
                            .and_then(|s| s.data.get("reason"))
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                            .unwrap_or("continuous_helical_error_bound_unknown");
                        return Err(ScError::ValueError(reason.to_string()));
                    }
                    let holder_budget: f64 = holder_sweeps
                        .iter()
                        .map(|item| item.possible_volume_mm3().unwrap_or(0.0))
                        .sum();
                    if holder_budget > ACCEPTANCE_MM3 {
                        return Err(ScError::ValueError(
                            "continuous_helical_error_volume_exceeds_acceptance".to_string(),
                        ));
                    }
                    for holder_sweep in &holder_sweeps {
                        let h_shape = holder_sweep.shape.as_ref().unwrap();
                        let h_vol = holder_sweep.possible_volume_mm3().unwrap_or(0.0);
                        let mut obs: Vec<&TopoDS_Shape> = Vec::with_capacity(1 + fixtures.len());
                        obs.push(&current);
                        for f in fixtures {
                            obs.push(f);
                        }
                        for obstacle in obs {
                            let (nominal, error) = volume(&boolean("common", h_shape, obstacle)?)?;
                            if nominal + error + h_vol > ACCEPTANCE_MM3 {
                                return Err(ScError::ValueError(
                                    "thread holder intersects stock or fixture".to_string(),
                                ));
                            }
                        }
                    }
                }

                for sweep in &sweeps {
                    let s_shape = sweep.shape.as_ref().unwrap();
                    let s_vol = sweep.possible_volume_mm3().unwrap_or(0.0);
                    for obstacle in fixtures {
                        let (nominal, error) = volume(&boolean("common", s_shape, obstacle)?)?;
                        if nominal + error + s_vol > ACCEPTANCE_MM3 {
                            return Err(ScError::ValueError(
                                "thread cutter intersects fixture".to_string(),
                            ));
                        }
                    }
                    if let Some(prot) = protected {
                        let (nominal, error) = volume(&boolean("common", s_shape, prot)?)?;
                        if nominal + error + s_vol > ACCEPTANCE_MM3 {
                            return Err(ScError::ValueError(
                                "thread cutter gouges original STEP".to_string(),
                            ));
                        }
                    }
                    current = boolean("cut", &current, s_shape)?;
                }

                let mut hist = JsonMap::new();
                hist.insert(
                    "event_id".to_string(),
                    Value::String(event.event_id.clone()),
                );
                hist.insert("status".to_string(), Value::String("passed".to_string()));
                history.push(Value::Object(hist));
                position = event.end.clone();
            }
            Ok(())
        })();

    match run {
        Err(exc) => {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("helical_replay_unresolved".to_string()),
            );
            issue.insert(
                "detail".to_string(),
                Value::String(exc.message().to_string()),
            );
            let mut report = JsonMap::new();
            report.insert("ok".to_string(), Value::Bool(false));
            report.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            report.insert("events".to_string(), Value::Array(history));
            report.insert("contact_evidence".to_string(), Value::Array(evidence));
            report.insert("physical_machine_ready".to_string(), Value::Bool(false));
            report.insert(
                "issues".to_string(),
                Value::Array(vec![Value::Object(issue)]),
            );
            HelicalReplayResult {
                report,
                shape: stock.clone(),
            }
        }
        Ok(()) => {
            let mut report = JsonMap::new();
            report.insert("ok".to_string(), Value::Bool(true));
            report.insert("status".to_string(), Value::String("passed".to_string()));
            report.insert("events".to_string(), Value::Array(history));
            report.insert("contact_evidence".to_string(), Value::Array(evidence));
            report.insert("issues".to_string(), Value::Array(Vec::new()));
            report.insert("physical_machine_ready".to_string(), Value::Bool(false));
            report.insert(
                "scope".to_string(),
                Value::String("declared_cutter_synchronized_helix_on_actual_3d_stock".to_string()),
            );
            HelicalReplayResult {
                report,
                shape: current,
            }
        }
    }
}
