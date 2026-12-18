//! Offline transfer and turret index proof from stock and declared sweep envelopes.

use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::BRepTools::breptools;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_contracts::StockRef;
use crate::cam_resources::{identity, MotionPoint, MotionStream, ToolContract};
use crate::cutter_geometry::{build_cutting_body, build_noncutting_bodies};
use crate::material_regions::revolve_section;
use crate::meridian_replay;
use crate::milling_sweep::{boolean, volume};
use crate::region_replay::sweep_polygon;
use crate::stock_artifacts::StockArtifacts;
use crate::tooling::known;
use crate::turning_solid_replay::{holder_occupancy, holder_section};
use crate::turning_strategies::cutting_polygon;

pub type SpindleFrame = ((f64, f64, f64), (f64, f64, f64), (f64, f64, f64));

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

fn motion_point_as_value(pt: &MotionPoint) -> Value {
    serde_json::to_value(pt).unwrap_or(Value::Null)
}

// py: lathe_cam/setup_transition.py::endpoint_bodies @ 243e4b15c480
pub fn endpoint_bodies(
    point: &MotionPoint,
    tool: &ToolContract,
    axis: Option<[f64; 3]>,
    spindle: Option<SpindleFrame>,
) -> ScResult<Vec<TopoDS_Shape>> {
    let keys: Vec<&str> = point.linear_mm.keys().map(String::as_str).collect();
    if keys.len() == 2 && point.linear_mm.contains_key("R") && point.linear_mm.contains_key("Z") {
        let pz = point
            .linear_mm
            .get("Z")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::ValueError("missing Z coordinate".to_string()))?;
        let pr = point
            .linear_mm
            .get("R")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::ValueError("missing R coordinate".to_string()))?;
        let p = (pz, pr);
        let holder = tool.noncutting.parameters.get("holder_zr_mm");
        let Some((origin, sp_axis, radial)) = spindle else {
            return Err(ScError::ValueError(
                "parked turning assembly/frame unknown".to_string(),
            ));
        };
        if !known(holder) {
            return Err(ScError::ValueError(
                "parked turning assembly/frame unknown".to_string(),
            ));
        }
        let polygon = cutting_polygon(tool)?;
        let crosses_axis = polygon
            .iter()
            .map(|&(_z, r)| r + p.1)
            .fold(f64::INFINITY, f64::min)
            < 0.0;
        let role = tool.role.as_deref().unwrap_or("");
        let cutter = if matches!(role, "bore" | "groove_internal") && crosses_axis {
            holder_occupancy(&polygon, p, p, origin, sp_axis, radial)?
        } else {
            let swept = sweep_polygon(&polygon, p, p, None)?;
            revolve_section(&swept, origin, sp_axis, radial)?
        };
        let holder_poly = parse_poly_pairs(&holder.unwrap().value)?;
        let holder_body = holder_occupancy(&holder_poly, p, p, origin, sp_axis, radial)?;
        return Ok(vec![cutter, holder_body]);
    }

    let has_xyz = keys.len() == 3
        && point.linear_mm.contains_key("X")
        && point.linear_mm.contains_key("Y")
        && point.linear_mm.contains_key("Z");
    let Some(axis) = axis.filter(|_| has_xyz) else {
        return Err(ScError::ValueError("parked tool axis unknown".to_string()));
    };
    let p = [
        point
            .linear_mm
            .get("X")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::ValueError("missing X coordinate".to_string()))?,
        point
            .linear_mm
            .get("Y")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::ValueError("missing Y coordinate".to_string()))?,
        point
            .linear_mm
            .get("Z")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::ValueError("missing Z coordinate".to_string()))?,
    ];
    let mut shapes = vec![build_cutting_body(tool, p, axis)?];
    let dir =
        gp_Dir::new(axis[0], axis[1], axis[2]).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    for b in build_noncutting_bodies(tool)? {
        let offset = val_f64(b.get("offset_mm"))?;
        let radius = val_f64(b.get("radius_mm"))?;
        let length = val_f64(b.get("length_mm"))?;
        let base = [
            p[0] + offset * axis[0],
            p[1] + offset * axis[1],
            p[2] + offset * axis[2],
        ];
        let ax2 = gp_Ax2::new(&gp_Pnt::new(base[0], base[1], base[2]), &dir)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut cyl = BRepPrimAPI_MakeCylinder::new(&ax2, radius, length)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        shapes.push(
            cyl.Shape()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?,
        );
    }
    Ok(shapes)
}

fn endpoint_sections(
    point: &MotionPoint,
    tool: &ToolContract,
    spindle: Option<SpindleFrame>,
) -> ScResult<Option<Vec<TopoDS_Shape>>> {
    let keys: Vec<&str> = point.linear_mm.keys().map(String::as_str).collect();
    if !(keys.len() == 2 && point.linear_mm.contains_key("R") && point.linear_mm.contains_key("Z")) {
        return Ok(None);
    }
    if spindle.is_none() {
        return Ok(None);
    }
    let Some(pz) = point.linear_mm.get("Z").copied().flatten() else {
        return Ok(None);
    };
    let Some(pr) = point.linear_mm.get("R").copied().flatten() else {
        return Ok(None);
    };
    let p = (pz, pr);
    let holder = tool.noncutting.parameters.get("holder_zr_mm");
    if !known(holder) {
        return Ok(None);
    }
    let polygon = cutting_polygon(tool)?;
    let crosses_axis = polygon
        .iter()
        .map(|&(_z, r)| r + p.1)
        .fold(f64::INFINITY, f64::min)
        < 0.0;
    let role = tool.role.as_deref().unwrap_or("");
    let cutter_sec = if matches!(role, "bore" | "groove_internal") && crosses_axis {
        holder_section(&polygon, p, p)?
    } else {
        sweep_polygon(&polygon, p, p, None)?
    };
    let holder_poly = parse_poly_pairs(&holder.unwrap().value)?;
    let holder_sec = holder_section(&holder_poly, p, p)?;
    Ok(Some(vec![cutter_sec, holder_sec]))
}

// py: lathe_cam/setup_transition.py::verify_manual_transition @ fd1c8fb416d5
#[allow(clippy::too_many_arguments)]
pub fn verify_manual_transition(
    stock_ref: &StockRef,
    artifacts: &StockArtifacts,
    previous: &MotionStream,
    following: &MotionStream,
    tools: &IndexMap<String, ToolContract>,
    declaration: &JsonMap<String, Value>,
    enclosure: &TopoDS_Shape,
    fixtures: &[TopoDS_Shape],
    spindle: Option<SpindleFrame>,
    axes: Option<&IndexMap<String, [f64; 3]>>,
    grip: Option<&TopoDS_Shape>,
    exchange_position: Option<&MotionPoint>,
) -> JsonMap<String, Value> {
    let mut result = JsonMap::new();
    result.insert("ok".to_string(), Value::Bool(false));
    result.insert("physical_machine_ready".to_string(), Value::Bool(false));
    result.insert("issues".to_string(), Value::Array(Vec::new()));
    result.insert(
        "stock_sha256".to_string(),
        stock_ref
            .identity_sha256
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    result.insert(
        "from_motion".to_string(),
        Value::String(previous.content_sha256.clone()),
    );
    result.insert(
        "to_motion".to_string(),
        Value::String(following.content_sha256.clone()),
    );
    result.insert(
        "from_operation".to_string(),
        previous
            .events
            .first()
            .and_then(|e| e.operation_id.clone())
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    result.insert(
        "to_operation".to_string(),
        following
            .events
            .first()
            .and_then(|e| e.operation_id.clone())
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    result.insert(
        "declaration_sha256".to_string(),
        Value::String(identity(&Value::Object(declaration.clone()))),
    );
    result.insert(
        "scope".to_string(),
        Value::String("declared_offline_manual_transition".to_string()),
    );

    let run = (|| -> ScResult<()> {
        let kind = declaration.get("kind").and_then(Value::as_str);
        let automatic = kind == Some("automatic_tool_change");
        if !matches!(
            kind,
            Some("manual_stage_boundary" | "automatic_tool_change")
        ) || declaration.get("spindles_stopped").and_then(Value::as_bool) != Some(true)
        {
            return Err(ScError::ValueError(
                "explicit stopped stage boundary required".to_string(),
            ));
        }
        let prev_last = previous
            .events
            .last()
            .ok_or_else(|| ScError::IndexError("previous stream has no events".to_string()))?;
        let next_first = following
            .events
            .first()
            .ok_or_else(|| ScError::IndexError("following stream has no events".to_string()))?;
        if automatic && prev_last.setup_id != next_first.setup_id {
            return Err(ScError::ValueError(
                "automatic tool change requires the same setup".to_string(),
            ));
        }
        if exchange_position.is_some() && !automatic {
            return Err(ScError::ValueError(
                "home exchange requires an automatic tool change".to_string(),
            ));
        }
        if declaration.get("enclosure_basis").and_then(Value::as_str)
            != Some("declared_complete_tool_exchange_sweep")
        {
            return Err(ScError::ValueError(
                "complete tool exchange swept envelope unknown".to_string(),
            ));
        }
        if previous.current_identity()? != previous.content_sha256
            || following.current_identity()? != following.content_sha256
        {
            return Err(ScError::ValueError("transition motion stale".to_string()));
        }

        let mut stock = artifacts.get(stock_ref)?;
        if stock_ref.representation == "rz_brep" {
            let Some((origin, sp_axis, radial)) = spindle else {
                return Err(ScError::ValueError("stock frame unknown".to_string()));
            };
            stock = revolve_section(&stock, origin, sp_axis, radial)?;
        }

        let end = previous
            .events
            .iter()
            .rev()
            .find_map(|e| e.end.as_ref())
            .or(previous.initial_position.as_ref())
            .ok_or_else(|| ScError::ValueError("previous end position missing".to_string()))?;
        let start = following
            .initial_position
            .as_ref()
            .ok_or_else(|| ScError::ValueError("following initial position missing".to_string()))?;
        let end_val = motion_point_as_value(end);
        let start_val = motion_point_as_value(start);
        if declaration.get("from_position") != Some(&end_val)
            || declaration.get("to_position") != Some(&start_val)
        {
            return Err(ScError::ValueError(
                "manual boundary position differs from declaration".to_string(),
            ));
        }

        let negligible = |shape: &TopoDS_Shape| -> ScResult<bool> {
            let (v, e) = volume(shape)?;
            Ok(v + e <= 1e-6)
        };
        let contained = |body: &TopoDS_Shape, container: &TopoDS_Shape| -> ScResult<bool> {
            let (v, e) = volume(body)?;
            match boolean("common", body, container) {
                Ok(common) => {
                    let (inside, uncertainty) = volume(&common)?;
                    Ok((v - inside).abs() + e + uncertainty <= 1e-6)
                }
                Err(common_err) if common_err.message().contains("brepcheck_invalid") => {
                    // Exact equivalent 3D BRep containment proof when coaxial revolved
                    // bodies (e.g. a 72-face revolved nose insert strictly inside a stepped
                    // cylinder exchange enclosure) trigger a BRepCheck flag on `common`:
                    // `body ⊆ container` iff `body \ container` has zero volume.
                    let outside = boolean("cut", body, container)?;
                    let (out_v, out_e) = volume(&outside)?;
                    Ok(out_v + out_e <= 1e-6)
                }
                Err(err) => Err(err),
            }
        };

        let meridian_enc = if meridian_replay::enabled() {
            spindle.and_then(|(origin, sp_axis, _)| {
                meridian_replay::section_of(Some(enclosure), origin, sp_axis)
                    .map(|sec| (sec, origin, sp_axis))
            })
        } else {
            None
        };
        let meridian_stock = meridian_enc
            .as_ref()
            .and_then(|(_, origin, sp_axis)| meridian_replay::section_of(Some(&stock), *origin, *sp_axis));

        let enc_nonempty_2d = meridian_enc
            .as_ref()
            .and_then(|(sec, _, _)| meridian_replay::revolved_volume(sec).ok())
            .is_some_and(|v| v > 1e-6);
        if !enc_nonempty_2d && volume(enclosure)?.0 <= 1e-6 {
            return Err(ScError::ValueError("empty transfer enclosure".to_string()));
        }
        let enc_stock_disjoint_2d = meridian_enc
            .as_ref()
            .zip(meridian_stock.as_ref())
            .is_some_and(|((enc_sec, _, _), stock_sec)| {
                meridian_replay::section_disjoint(enc_sec, stock_sec)
            });
        if !enc_stock_disjoint_2d && !negligible(&boolean("common", enclosure, &stock)?)? {
            return Err(ScError::ValueError(
                "transfer envelope intersects stock or fixture".to_string(),
            ));
        }
        for obstacle in fixtures {
            let disjoint_2d = meridian_enc
                .as_ref()
                .and_then(|(enc_sec, origin, sp_axis)| {
                    meridian_replay::section_of(Some(obstacle), *origin, *sp_axis)
                        .map(|obs_sec| meridian_replay::section_disjoint(enc_sec, &obs_sec))
                })
                .unwrap_or(false);
            if !disjoint_2d && !negligible(&boolean("common", enclosure, obstacle)?)? {
                return Err(ScError::ValueError(
                    "transfer envelope intersects stock or fixture".to_string(),
                ));
            }
        }

        for (raw_point, event) in [(end, prev_last), (start, next_first)] {
            let pt = exchange_position.unwrap_or(raw_point);
            let tool_id = event
                .tool_id
                .as_deref()
                .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
            let tool = tools
                .get(tool_id)
                .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;
            if let Some((ref enc_sec, _, _)) = meridian_enc {
                if let Ok(Some(secs)) = endpoint_sections(pt, tool, spindle) {
                    if !secs.is_empty()
                        && secs
                            .iter()
                            .all(|s| meridian_replay::section_contained(s, enc_sec))
                    {
                        continue;
                    }
                }
            }
            let tool_axis = axes.and_then(|m| m.get(tool_id).copied());
            for body in endpoint_bodies(pt, tool, tool_axis, spindle)? {
                if !contained(&body, enclosure)? {
                    return Err(ScError::ValueError(
                        "transfer envelope omits parked assembly".to_string(),
                    ));
                }
            }
        }

        if prev_last.setup_id != next_first.setup_id {
            let Some(grip_shape) = grip.filter(|_| {
                declaration.get("stock_transfer").and_then(Value::as_str)
                    == Some("manual_external_unobstructed")
            }) else {
                return Err(ScError::ValueError(
                    "manual regrip and retained-material grip region required".to_string(),
                ));
            };
            if volume(grip_shape)?.0 <= 1e-6 || !contained(grip_shape, &stock)? {
                return Err(ScError::ValueError(
                    "actual stock cannot provide declared grip region".to_string(),
                ));
            }
            for fixture in fixtures {
                if !negligible(&boolean("common", fixture, &stock)?)? {
                    return Err(ScError::ValueError(
                        "regrip fixture intersects actual stock".to_string(),
                    ));
                }
            }
            let grip_text = breptools::WriteToString(grip_shape)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            result.insert(
                "actual_stock_grip_sha256".to_string(),
                Value::String(identity(&Value::String(grip_text))),
            );
        }

        let enc_text = breptools::WriteToString(enclosure)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        result.insert("ok".to_string(), Value::Bool(true));
        result.insert(
            "enclosure_sha256".to_string(),
            Value::String(identity(&Value::String(enc_text))),
        );
        result.insert("from_position".to_string(), end_val);
        result.insert("to_position".to_string(), start_val);
        result.insert("manual_stage_boundary".to_string(), Value::Bool(!automatic));
        result.insert(
            "scope".to_string(),
            Value::String(
                if automatic {
                    "declared_offline_automatic_tool_exchange"
                } else {
                    "declared_offline_manual_transition"
                }
                .to_string(),
            ),
        );
        result.insert(
            "instruction".to_string(),
            Value::String(
                if automatic {
                    "Index the turret at the declared home position."
                } else {
                    "Stop spindles; perform declared external manual transfer and tool exchange; establish next setup before restarting."
                }
                .to_string(),
            ),
        );
        if let Some(ex) = exchange_position {
            result.insert(
                "machine_home_position".to_string(),
                motion_point_as_value(ex),
            );
        }
        Ok(())
    })();

    if let Err(exc) = run {
        if let Some(issues) = result.get_mut("issues").and_then(Value::as_array_mut) {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("manual_transition_unverified".to_string()),
            );
            issue.insert(
                "detail".to_string(),
                Value::String(exc.message().to_string()),
            );
            issues.push(Value::Object(issue));
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam_resources::{FeedContract, MotionEvent, SourceRecord};
    use crate::iso_tooling::nominal_tool_geometry;
    use crate::resource_adapters::adapt_tool;
    use crate::general_pipeline::_initial_stock as initial_stock;
    use crate::v1_engine::temp_dir_guard;
    use serde_json::json;

    fn make_zr_point(z: f64, r: f64) -> MotionPoint {
        let mut linear_mm = IndexMap::new();
        linear_mm.insert("Z".to_string(), Some(z));
        linear_mm.insert("R".to_string(), Some(r));
        MotionPoint {
            frame_id: "original_spindle".to_string(),
            linear_mm,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        }
    }

    fn make_parked_stream(stream_id: &str, op_id: &str, tool_id: &str, z: f64, r: f64) -> MotionStream {
        let pt = make_zr_point(z, r);
        let mut s = MotionStream {
            stream_id: stream_id.to_string(),
            events: vec![MotionEvent {
                event_id: format!("{op_id}:0"),
                kind: "rapid".to_string(),
                operation_id: Some(op_id.to_string()),
                tool_id: Some(tool_id.to_string()),
                setup_id: Some("turning".to_string()),
                start: Some(pt.clone()),
                end: Some(pt.clone()),
                feed: FeedContract::default(),
                spindle_rpm: Some(1000.0),
                synchronization: None,
                reference_point: "nose_centre".to_string(),
                compensation: Default::default(),
                arc_center_offset_mm: IndexMap::new(),
                plane: None,
                requirement_ids: Vec::new(),
                source_path: String::new(),
                native_kind: None,
                parameters: IndexMap::new(),
            }],
            source: SourceRecord::capture(&json!({"stream": stream_id}), "test"),
            native_convention: "canonical_radius_z".to_string(),
            initial_position: Some(pt),
            offset_applications: 0,
            limitations: Vec::new(),
            content_sha256: String::new(),
        };
        s.seal().unwrap();
        s
    }

    #[test]
    fn pt010098_verify_manual_transition_accepts_contained_revolved_vbmt_and_rejects_protruding() {
        // Reproduces PT-010098: 72-face revolved VBMT160404 insert parked at (Z=12, R=38.5)
        // inside a coaxial stepped_cylinder exchange enclosure.
        let mut row: JsonMap<String, Value> = serde_json::from_value(json!({
            "assembly_id": "od_finish_vbmt",
            "role": "od_finish",
            "holder_sku": "SVUBR-2525M-16",
            "insert_code": "VBMT160404",
            "insert_grade": "carbide",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4,
            "kind": "nose"
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        row.insert("reference_point".to_string(), json!("nose_centre"));
        row.insert(
            "holder_zr_mm".to_string(),
            json!([[0.0, 2.0], [25.0, 2.0], [25.0, 27.0], [0.0, 27.0]]),
        );
        let tool = adapt_tool(&row, "test", "iso_nominal", None, None);
        let tid = tool.tool_id.clone();
        let mut tools = IndexMap::new();
        tools.insert(tid.clone(), tool);

        let home = make_zr_point(12.0, 38.5);
        let prev = make_parked_stream("s1", "op1", &tid, 12.0, 38.5);
        let next = make_parked_stream("s2", "op2", &tid, 12.0, 38.5);
        let decl: JsonMap<String, Value> = serde_json::from_value(json!({
            "kind": "automatic_tool_change",
            "spindles_stopped": true,
            "enclosure_basis": "declared_complete_tool_exchange_sweep",
            "from_position": serde_json::to_value(&home).unwrap(),
            "to_position": serde_json::to_value(&home).unwrap(),
        }))
        .unwrap();

        let stock_spec: JsonMap<String, Value> = serde_json::from_value(json!({
            "kind": "cylinder",
            "radius_mm": 32.5,
            "z_min_mm": -120.0,
            "z_max_mm": 0.0,
        }))
        .unwrap();
        let (stock_shape, _) = initial_stock(&stock_spec).unwrap();
        let _tmp = temp_dir_guard("setup-tr-test-").unwrap();
        let store = StockArtifacts::__init__(_tmp.path()).unwrap();
        let stock_ref = store
            .put(
                Some(&stock_shape),
                "stock",
                "brep_3d",
                "original_step",
                None,
                "retained",
            )
            .unwrap();

        let enc_ok_spec: JsonMap<String, Value> = serde_json::from_value(json!({
            "kind": "stepped_cylinder",
            "radius_mm": 198.5,
            "z_min_mm": -20.1,
            "z_max_mm": 145.0,
            "z_step_mm": 4.0,
            "inner_radius_mm": 37.599878,
        }))
        .unwrap();
        let (enc_ok, _) = initial_stock(&enc_ok_spec).unwrap();
        let frame: SpindleFrame = ((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0));
        let res_ok = verify_manual_transition(
            &stock_ref,
            &store,
            &prev,
            &next,
            &tools,
            &decl,
            &enc_ok,
            &[],
            Some(frame),
            None,
            None,
            Some(&home),
        );
        assert_eq!(
            res_ok.get("ok").and_then(Value::as_bool),
            Some(true),
            "contained revolved VBMT insert must pass verify_manual_transition, got: {res_ok:?}"
        );

        // Negative guard: shrinking the enclosure so the parked insert protrudes must still fail.
        let enc_small_spec: JsonMap<String, Value> = serde_json::from_value(json!({
            "kind": "stepped_cylinder",
            "radius_mm": 42.0,
            "z_min_mm": -20.1,
            "z_max_mm": 145.0,
            "z_step_mm": 4.0,
            "inner_radius_mm": 37.6,
        }))
        .unwrap();
        let (enc_small, _) = initial_stock(&enc_small_spec).unwrap();
        let res_bad = verify_manual_transition(
            &stock_ref,
            &store,
            &prev,
            &next,
            &tools,
            &decl,
            &enc_small,
            &[],
            Some(frame),
            None,
            None,
            Some(&home),
        );
        assert_eq!(
            res_bad.get("ok").and_then(Value::as_bool),
            Some(false),
            "protruding parked insert must fail verify_manual_transition"
        );
        let issues_str = serde_json::to_string(res_bad.get("issues").unwrap()).unwrap();
        assert!(
            issues_str.contains("transfer envelope omits parked assembly"),
            "expected omission error, got: {issues_str}"
        );
    }
}
