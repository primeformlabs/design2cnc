//! Independent OCC RZ cutter sweep replay. Consumes moves, never planner paths.
//!
//! Finite nose polygons have <= 0.001 mm sagitta. No target-driven removal solids,
//! discarded chips, ideal half planes, or modeled-thread cutting are used.
//!
//! Native Boolean failures run in a child process. If that child dies, replay
//! returns an unresolved result and does not report a successful cut.

use std::env;
use std::f64::consts::PI;
use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;
use std::sync::Mutex;

use sc_occ::gp::gp_Trsf;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Fuse;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::GProp::GProp_GProps;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_json_dumps, JsonMap, ScError, ScResult, Value};

use crate::preparation_boolean_guard::{isolate, trace};
use crate::teaching_replay::{
    boundaries, capsule, face, hull, overlap_area, rectangle, subtract as _direct_subtract,
};

static _MOVE_INDEX: Mutex<Option<i64>> = Mutex::new(None);

pub const AREA_TOL: f64 = 1e-7;
pub const VOLUME_TOL: f64 = 1e-4;

fn current_move_index() -> Option<i64> {
    _MOVE_INDEX.lock().ok().and_then(|g| *g)
}

fn set_move_index(idx: Option<i64>) {
    if let Ok(mut g) = _MOVE_INDEX.lock() {
        *g = idx;
    }
}

fn as_f64(v: &Value) -> ScResult<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected float, got {v}")))
}

fn as_i64(v: &Value) -> ScResult<i64> {
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
        .ok_or_else(|| ScError::TypeError(format!("expected int, got {v}")))
}

fn parse_pair(v: &Value) -> ScResult<(f64, f64)> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected 2-element sequence".to_string()))?;
    if arr.len() != 2 {
        return Err(ScError::ValueError(
            "expected 2-element sequence".to_string(),
        ));
    }
    Ok((as_f64(&arr[0])?, as_f64(&arr[1])?))
}

fn parse_poly(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected polygon sequence".to_string()))?;
    arr.iter().map(parse_pair).collect()
}

fn poly_to_val(poly: &[(f64, f64)]) -> Value {
    Value::Array(
        poly.iter()
            .map(|&(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
            .collect(),
    )
}

fn pair_to_val(p: (f64, f64)) -> Value {
    Value::Array(vec![Value::from(p.0), Value::from(p.1)])
}

fn boundaries_to_val(regions: &[Vec<Vec<(f64, f64)>>]) -> Value {
    Value::Array(
        regions
            .iter()
            .map(|loops| Value::Array(loops.iter().map(|lp| poly_to_val(lp)).collect()))
            .collect(),
    )
}

// py: lathe_cam/preparation_replay.py::volume @ d92759cca037
pub fn volume(shape: &TopoDS_Shape) -> ScResult<f64> {
    let mut p = GProp_GProps::new();
    brepgprop::SurfaceProperties(shape, &mut p)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let com = p
        .CentreOfMass()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok((p.Mass() * com.Y() * 2.0 * PI).abs())
}

// py: lathe_cam/preparation_replay.py::sweep @ f5df65a1fbf7
pub fn sweep(
    poly: &[(f64, f64)],
    start: (f64, f64),
    end: (f64, f64),
    sign: f64,
) -> ScResult<TopoDS_Shape> {
    let mut pts: Vec<(f64, f64)> = Vec::with_capacity(poly.len() * 2);
    for p in [start, end] {
        for &(z, r) in poly {
            pts.push((p.0 + sign * z, p.1 + r));
        }
    }
    let h = hull(&pts);
    face(&h)
}

// py: lathe_cam/preparation_replay.py::body_sweep @ a7e423f9c15f
pub fn body_sweep(
    poly: &[(f64, f64)],
    start: (f64, f64),
    end: (f64, f64),
    sign: f64,
) -> ScResult<TopoDS_Shape> {
    let mut operands = JsonMap::new();
    operands.insert("polygon".to_string(), poly_to_val(poly));
    operands.insert("start".to_string(), pair_to_val(start));
    operands.insert("end".to_string(), pair_to_val(end));
    operands.insert("sign".to_string(), Value::from(sign));
    let op_val = Value::Object(operands);
    trace(
        "holder_face",
        "BRepBuilderAPI_MakeFace.Build",
        current_move_index(),
        &op_val,
    );
    let mut shape = sweep(poly, start, end, sign)?;
    // An offset boring bar may cross the spindle axis. Negative radial space
    // sweeps the opposite side of the rotating stock; it must not disappear.
    let min_r = [start, end]
        .iter()
        .flat_map(|p| poly.iter().map(move |&(_z, r)| p.1 + r))
        .fold(f64::INFINITY, f64::min);
    if min_r < 0.0 {
        // Axial mirror about gp_Ax1(gp_Pnt(0,0,0), gp_Dir(1,0,0)) is exact diag(1, -1, -1).
        let mut tr = gp_Trsf::new();
        tr.SetValues(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        trace(
            "holder_mirror",
            "BRepBuilderAPI_Transform.Build",
            current_move_index(),
            &op_val,
        );
        let mut tf = BRepBuilderAPI_Transform::new(&shape, &tr, true)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mirrored = tf
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        trace(
            "holder_mirror_fuse",
            "BRepAlgoAPI_Fuse.Build",
            current_move_index(),
            &op_val,
        );
        let mut op = BRepAlgoAPI_Fuse::new(&shape, &mirrored)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        op.Build()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !op.IsDone() {
            return Err(ScError::ValueError(
                "Tool radial-envelope Boolean failed".to_string(),
            ));
        }
        let fused = op
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let valid = BRepCheck_Analyzer::new(&fused)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .IsValid();
        if !valid {
            return Err(ScError::ValueError(
                "Tool radial-envelope Boolean failed".to_string(),
            ));
        }
        shape = fused;
    }
    Ok(shape)
}

// py: lathe_cam/preparation_replay.py::cutter @ 343c6073ced2
pub fn cutter(
    tool: &JsonMap<String, Value>,
    start: (f64, f64),
    end: (f64, f64),
    sign: f64,
) -> ScResult<TopoDS_Shape> {
    let kind = tool
        .get("kind")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("kind".to_string()))?;
    if kind == "nose" {
        let radius = as_f64(
            tool.get("radius_mm")
                .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?,
        )?;
        return capsule(start, end, radius);
    }
    if kind == "drill" {
        let poly = parse_poly(
            tool.get("cutting_polygon")
                .ok_or_else(|| ScError::KeyError("cutting_polygon".to_string()))?,
        )?;
        return sweep(&poly, start, end, sign);
    }
    Err(ScError::ValueError(
        "Unsupported preparation cutter".to_string(),
    ))
}

// py: lathe_cam/preparation_replay.py::_replay_moves @ 33e94ac42941
pub fn _replay_moves(
    ir: &JsonMap<String, Value>,
    contract: &JsonMap<String, Value>,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    let stock = contract
        .get("stock")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("stock".to_string()))?;
    let (low, high) = parse_pair(
        stock
            .get("axial_extent_mm")
            .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?,
    )?;
    let radius = as_f64(
        stock
            .get("diameter_mm")
            .ok_or_else(|| ScError::KeyError("diameter_mm".to_string()))?,
    )? / 2.0;
    let mut shape = rectangle(low, high, 0.0, radius)?;
    let t = contract
        .get("target")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("target".to_string()))?;
    let (t_lo, t_hi) = parse_pair(
        t.get("axial_extent_mm")
            .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?,
    )?;
    let t_bore = as_f64(
        t.get("bore_radius_mm")
            .ok_or_else(|| ScError::KeyError("bore_radius_mm".to_string()))?,
    )?;
    let t_outer = as_f64(
        t.get("outer_radius_mm")
            .ok_or_else(|| ScError::KeyError("outer_radius_mm".to_string()))?,
    )?;
    let target = rectangle(t_lo, t_hi, t_bore, t_outer)?;
    let initial_volume = volume(&shape)?;
    let mut history: Vec<JsonMap<String, Value>> = Vec::new();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();

    if ir.get("tools") != contract.get("tools") {
        let mut iss = JsonMap::new();
        iss.insert(
            "message".to_string(),
            Value::from("Replay tooling differs from the validated inventory/envelope contract"),
        );
        issues.push(iss);
    }

    let setups = contract
        .get("setups")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
    let moves = ir
        .get("moves")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("moves".to_string()))?;
    let ir_tools = ir
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    let clearance = as_f64(
        contract
            .get("clearance_mm")
            .ok_or_else(|| ScError::KeyError("clearance_mm".to_string()))?,
    )?;
    let max_radius = as_f64(
        contract
            .get("max_radius_mm")
            .ok_or_else(|| ScError::KeyError("max_radius_mm".to_string()))?,
    )?;

    let mut active: Option<usize> = None;
    let mut position: Option<(f64, f64)> = None;
    let mut tool_id: Option<String> = None;
    let mut protected: Option<TopoDS_Shape> = None;
    let mut jaw: Option<TopoDS_Shape> = None;
    let mut fixtures: Vec<TopoDS_Shape> = Vec::new();

    if issues.is_empty() {
        for (index, move_val) in moves.iter().enumerate() {
            let step_res: ScResult<()> = (|| {
                set_move_index(Some(index as i64));
                if index % 10 == 0 {
                    if let Some(cb) = progress.as_deref_mut() {
                        cb(&format!(
                            "Ordered cutter replay: move {}/{}",
                            index + 1,
                            moves.len()
                        ));
                    }
                }
                let mv = move_val
                    .as_object()
                    .ok_or_else(|| ScError::TypeError("move must be dict".to_string()))?;
                let sid_i64 = as_i64(
                    mv.get("setup")
                        .ok_or_else(|| ScError::KeyError("setup".to_string()))?,
                )?;
                let sid = usize::try_from(sid_i64)
                    .map_err(|_| ScError::ValueError("Setup order is invalid".to_string()))?;
                let setup = setups
                    .get(sid)
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::ValueError("Setup order is invalid".to_string()))?;
                let sign = as_f64(
                    setup
                        .get("sign")
                        .ok_or_else(|| ScError::KeyError("sign".to_string()))?,
                )?;
                let setup_park = parse_pair(
                    setup
                        .get("park")
                        .ok_or_else(|| ScError::KeyError("park".to_string()))?,
                )?;
                if active != Some(sid) {
                    let expected_sid = match active {
                        None => 0,
                        Some(a) => a + 1,
                    };
                    if sid != expected_sid {
                        return Err(ScError::ValueError("Setup order is invalid".to_string()));
                    }
                    if let Some(prev_a) = active {
                        let prev_park = parse_pair(
                            setups[prev_a]
                                .as_object()
                                .and_then(|s| s.get("park"))
                                .ok_or_else(|| ScError::KeyError("park".to_string()))?,
                        )?;
                        if position != Some(prev_park) {
                            return Err(ScError::ValueError(
                                "Regrip requires a verified park".to_string(),
                            ));
                        }
                    }
                    active = Some(sid);
                    position = Some(setup_park);
                    tool_id = None;
                    let g = setup
                        .get("grip")
                        .and_then(Value::as_object)
                        .ok_or_else(|| ScError::KeyError("grip".to_string()))?;
                    let (gz0, gz1) = parse_pair(
                        g.get("z_mm")
                            .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
                    )?;
                    let g_in = as_f64(
                        g.get("inner_radius_mm")
                            .ok_or_else(|| ScError::KeyError("inner_radius_mm".to_string()))?,
                    )?;
                    let g_con = as_f64(
                        g.get("contact_radius_mm")
                            .ok_or_else(|| ScError::KeyError("contact_radius_mm".to_string()))?,
                    )?;
                    let g_out = as_f64(
                        g.get("outer_radius_mm")
                            .ok_or_else(|| ScError::KeyError("outer_radius_mm".to_string()))?,
                    )?;
                    let prot = rectangle(gz0, gz1, g_in, g_con)?;
                    let mut op_t = JsonMap::new();
                    op_t.insert("setup".to_string(), Value::from(sid as i64));
                    op_t.insert("sign".to_string(), Value::from(sign));
                    trace(
                        "setup_grip",
                        "BRepAlgoAPI_Cut.Build",
                        Some(index as i64),
                        &Value::Object(op_t),
                    );
                    if volume(&_direct_subtract(&prot, &shape)?)? > VOLUME_TOL {
                        return Err(ScError::ValueError(
                            "Insufficient retained material for grip".to_string(),
                        ));
                    }
                    protected = Some(prot);
                    jaw = Some(rectangle(
                        gz0 - clearance,
                        gz1 + clearance,
                        g_con - clearance,
                        g_out + clearance,
                    )?);
                    fixtures.clear();
                    if let Some(fix_arr) = setup
                        .get("fixture_polygons_zr_mm")
                        .and_then(Value::as_array)
                    {
                        for poly_val in fix_arr {
                            let poly = parse_poly(poly_val)?;
                            let mut expanded = Vec::with_capacity(poly.len() * 4);
                            for (z, r) in poly {
                                for dz in [-clearance, clearance] {
                                    for dr in [-clearance, clearance] {
                                        expanded.push((z + dz, r + dr));
                                    }
                                }
                            }
                            fixtures.push(face(&hull(&expanded))?);
                        }
                    }
                }
                let mv_tool = mv
                    .get("tool")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ScError::KeyError("tool".to_string()))?;
                if !ir_tools.contains_key(mv_tool) {
                    return Err(ScError::ValueError("Unknown tool".to_string()));
                }
                if tool_id.as_deref() != Some(mv_tool) {
                    if position != Some(setup_park) {
                        return Err(ScError::ValueError(
                            "Tool change away from park".to_string(),
                        ));
                    }
                    tool_id = Some(mv_tool.to_string());
                }
                let tool = ir_tools[mv_tool]
                    .as_object()
                    .ok_or_else(|| ScError::TypeError("tool must be dict".to_string()))?;
                let start = parse_pair(
                    mv.get("start")
                        .ok_or_else(|| ScError::KeyError("start".to_string()))?,
                )?;
                let end_val = mv
                    .get("end")
                    .ok_or_else(|| ScError::KeyError("end".to_string()))?;
                let end = parse_pair(end_val).map_err(|_| {
                    ScError::ValueError("Discontinuous or nonfinite motion".to_string())
                })?;
                if Some(start) != position || !end.0.is_finite() || !end.1.is_finite() {
                    return Err(ScError::ValueError(
                        "Discontinuous or nonfinite motion".to_string(),
                    ));
                }
                let mode = mv
                    .get("mode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ScError::KeyError("mode".to_string()))?;
                if !matches!(mode, "rapid" | "feed") {
                    return Err(ScError::ValueError(
                        "Unsupported preparation motion".to_string(),
                    ));
                }
                if mode == "feed" {
                    let feed = as_f64(
                        mv.get("feed_mm_min")
                            .ok_or_else(|| ScError::KeyError("feed_mm_min".to_string()))?,
                    )?;
                    let rpm = as_f64(
                        mv.get("rpm")
                            .ok_or_else(|| ScError::KeyError("rpm".to_string()))?,
                    )?;
                    if feed <= 0.0 || rpm <= 0.0 {
                        return Err(ScError::ValueError(
                            "Invalid feed/spindle state".to_string(),
                        ));
                    }
                }
                let (az0, az1) = parse_pair(
                    setup
                        .get("access_z_mm")
                        .ok_or_else(|| ScError::KeyError("access_z_mm".to_string()))?,
                )?;
                if ![start, end]
                    .iter()
                    .all(|&(pz, pr)| az0 <= pz && pz <= az1 && 0.0 <= pr && pr <= max_radius)
                {
                    return Err(ScError::ValueError(
                        "Tool travel outside declared access or machine envelope".to_string(),
                    ));
                }
                let mut tr_c = JsonMap::new();
                tr_c.insert("tool".to_string(), Value::from(mv_tool));
                tr_c.insert(
                    "kind".to_string(),
                    tool.get("kind").cloned().unwrap_or(Value::Null),
                );
                tr_c.insert("mode".to_string(), Value::from(mode));
                tr_c.insert("start".to_string(), pair_to_val(start));
                tr_c.insert("end".to_string(), pair_to_val(end));
                tr_c.insert("sign".to_string(), Value::from(sign));
                tr_c.insert(
                    "radius_mm".to_string(),
                    tool.get("radius_mm").cloned().unwrap_or(Value::Null),
                );
                tr_c.insert(
                    "cutting_polygon".to_string(),
                    tool.get("cutting_polygon").cloned().unwrap_or(Value::Null),
                );
                trace(
                    "cutter_construction",
                    "BRepBuilderAPI_MakeFace.Build",
                    Some(index as i64),
                    &Value::Object(tr_c),
                );
                let cut = cutter(tool, start, end, sign)?;
                let mut tr_cl = JsonMap::new();
                tr_cl.insert("tool".to_string(), Value::from(mv_tool));
                tr_cl.insert("mode".to_string(), Value::from(mode));
                tr_cl.insert("start".to_string(), pair_to_val(start));
                tr_cl.insert("end".to_string(), pair_to_val(end));
                tr_cl.insert("sign".to_string(), Value::from(sign));
                trace(
                    "cutter_clearance",
                    "BRepAlgoAPI_Common.Build",
                    Some(index as i64),
                    &Value::Object(tr_cl),
                );
                let jaw_ref = jaw.as_ref().unwrap();
                let prot_ref = protected.as_ref().unwrap();
                let mut interferes = overlap_area(&cut, jaw_ref)? > AREA_TOL
                    || overlap_area(&cut, prot_ref)? > AREA_TOL;
                if !interferes {
                    for fx in &fixtures {
                        if overlap_area(&cut, fx)? > AREA_TOL {
                            interferes = true;
                            break;
                        }
                    }
                }
                if interferes {
                    return Err(ScError::ValueError(
                        "Cutter interferes with jaw clearance or retained grip".to_string(),
                    ));
                }
                let before = volume(&shape)?;
                let after = if mode == "rapid" {
                    let mut tr_r = JsonMap::new();
                    tr_r.insert("tool".to_string(), Value::from(mv_tool));
                    tr_r.insert("mode".to_string(), Value::from("rapid"));
                    tr_r.insert("start".to_string(), pair_to_val(start));
                    tr_r.insert("end".to_string(), pair_to_val(end));
                    tr_r.insert("sign".to_string(), Value::from(sign));
                    trace(
                        "rapid_stock",
                        "BRepAlgoAPI_Common.Build",
                        Some(index as i64),
                        &Value::Object(tr_r),
                    );
                    if overlap_area(&shape, &cut)? > AREA_TOL {
                        return Err(ScError::ValueError(
                            "Rapid cutter intersects remaining stock".to_string(),
                        ));
                    }
                    shape.clone()
                } else {
                    // Only axial in-feed and radial nose cuts are supported. The
                    // supplied noncutting polygons must trail the cutting reference.
                    let dz = sign * (end.0 - start.0);
                    let dr = end.1 - start.1;
                    if dz > 1e-8 || (dz.abs() > 1e-8 && dr.abs() > 1e-8) {
                        return Err(ScError::ValueError(
                            "Unsupported feed direction".to_string(),
                        ));
                    }
                    let mut tr_f = JsonMap::new();
                    tr_f.insert("tool".to_string(), Value::from(mv_tool));
                    tr_f.insert(
                        "kind".to_string(),
                        tool.get("kind").cloned().unwrap_or(Value::Null),
                    );
                    tr_f.insert("mode".to_string(), Value::from("feed"));
                    tr_f.insert("start".to_string(), pair_to_val(start));
                    tr_f.insert("end".to_string(), pair_to_val(end));
                    tr_f.insert("sign".to_string(), Value::from(sign));
                    tr_f.insert(
                        "radius_mm".to_string(),
                        tool.get("radius_mm").cloned().unwrap_or(Value::Null),
                    );
                    tr_f.insert(
                        "cutting_polygon".to_string(),
                        tool.get("cutting_polygon").cloned().unwrap_or(Value::Null),
                    );
                    tr_f.insert(
                        "bodies".to_string(),
                        tool.get("bodies").cloned().unwrap_or(Value::Null),
                    );
                    trace(
                        "feed_stock_cut",
                        "BRepAlgoAPI_Cut.Build",
                        Some(index as i64),
                        &Value::Object(tr_f),
                    );
                    let after_sh = _direct_subtract(&shape, &cut)?;
                    let mut tr_g = JsonMap::new();
                    tr_g.insert("tool".to_string(), Value::from(mv_tool));
                    tr_g.insert("mode".to_string(), Value::from("feed"));
                    tr_g.insert("start".to_string(), pair_to_val(start));
                    tr_g.insert("end".to_string(), pair_to_val(end));
                    tr_g.insert("sign".to_string(), Value::from(sign));
                    trace(
                        "target_gouge",
                        "BRepAlgoAPI_Cut.Build",
                        Some(index as i64),
                        &Value::Object(tr_g),
                    );
                    if volume(&_direct_subtract(&target, &after_sh)?)? > VOLUME_TOL {
                        return Err(ScError::ValueError(
                            "Preparation gouges protected target / original thread material"
                                .to_string(),
                        ));
                    }
                    after_sh
                };

                let bodies = tool
                    .get("bodies")
                    .and_then(Value::as_array)
                    .ok_or_else(|| ScError::KeyError("bodies".to_string()))?;
                for poly_val in bodies {
                    let poly = parse_poly(poly_val)?;
                    let body = body_sweep(&poly, start, end, sign)?;
                    let mut tr_h = JsonMap::new();
                    tr_h.insert("tool".to_string(), Value::from(mv_tool));
                    tr_h.insert("mode".to_string(), Value::from(mode));
                    tr_h.insert("start".to_string(), pair_to_val(start));
                    tr_h.insert("end".to_string(), pair_to_val(end));
                    tr_h.insert("polygon".to_string(), poly_val.clone());
                    tr_h.insert("sign".to_string(), Value::from(sign));
                    trace(
                        "holder_clearance",
                        "BRepAlgoAPI_Common.Build",
                        Some(index as i64),
                        &Value::Object(tr_h),
                    );
                    let mut hit = overlap_area(&body, &after)? > AREA_TOL
                        || overlap_area(&body, jaw_ref)? > AREA_TOL;
                    if !hit {
                        for fx in &fixtures {
                            if overlap_area(&body, fx)? > AREA_TOL {
                                hit = true;
                                break;
                            }
                        }
                    }
                    if hit {
                        return Err(ScError::ValueError(
                            "Noncutting tool envelope interferes with stock or fixture".to_string(),
                        ));
                    }
                }
                let mut tr_rg = JsonMap::new();
                tr_rg.insert("setup".to_string(), Value::from(sid as i64));
                tr_rg.insert("tool".to_string(), Value::from(mv_tool));
                tr_rg.insert("mode".to_string(), Value::from(mode));
                trace(
                    "retained_grip",
                    "BRepAlgoAPI_Cut.Build",
                    Some(index as i64),
                    &Value::Object(tr_rg),
                );
                if volume(&_direct_subtract(prot_ref, &after)?)? > VOLUME_TOL {
                    return Err(ScError::ValueError("Retained grip was removed".to_string()));
                }
                shape = after;
                position = Some(end);
                let vol_now = volume(&shape)?;
                let bnds = boundaries(&shape)?;
                let mut h = JsonMap::new();
                h.insert("move".to_string(), Value::from(index as i64));
                h.insert("setup".to_string(), Value::from(sid as i64));
                h.insert("mode".to_string(), Value::from(mode));
                h.insert(
                    "removed_volume_mm3".to_string(),
                    Value::from(before - vol_now),
                );
                h.insert("stock_volume_mm3".to_string(), Value::from(vol_now));
                h.insert("rz_regions".to_string(), boundaries_to_val(&bnds));
                history.push(h);
                Ok(())
            })();
            if let Err(exc) = step_res {
                let msg = match exc {
                    ScError::ValueError(m)
                    | ScError::RuntimeError(m)
                    | ScError::KeyError(m)
                    | ScError::TypeError(m) => m,
                    other => other.to_string(),
                };
                let mut iss = JsonMap::new();
                iss.insert("move".to_string(), Value::from(index as i64));
                iss.insert("message".to_string(), Value::from(msg));
                issues.push(iss);
                break;
            }
        }
    }

    if issues.is_empty() {
        let incomplete = match active {
            None => true,
            Some(a) => {
                if a != setups.len() - 1 {
                    true
                } else {
                    let final_park = setups[a]
                        .as_object()
                        .and_then(|s| s.get("park"))
                        .and_then(|p| parse_pair(p).ok());
                    position != final_park
                }
            }
        };
        if incomplete {
            let mut iss = JsonMap::new();
            iss.insert(
                "message".to_string(),
                Value::from("Incomplete setup sequence or final park"),
            );
            issues.push(iss);
        }
    }

    set_move_index(None);
    let mut fm_op = JsonMap::new();
    fm_op.insert("comparison".to_string(), Value::from("target_minus_stock"));
    trace(
        "final_missing",
        "BRepAlgoAPI_Cut.Build",
        None,
        &Value::Object(fm_op),
    );
    let missing = volume(&_direct_subtract(&target, &shape)?)?;
    let mut fe_op = JsonMap::new();
    fe_op.insert("comparison".to_string(), Value::from("stock_minus_target"));
    trace(
        "final_excess",
        "BRepAlgoAPI_Cut.Build",
        None,
        &Value::Object(fe_op),
    );
    let excess = volume(&_direct_subtract(&shape, &target)?)?;
    if issues.is_empty() && (missing > VOLUME_TOL || excess > VOLUME_TOL) {
        let mut iss = JsonMap::new();
        iss.insert(
            "message".to_string(),
            Value::from("Replayed stock differs from preparation target"),
        );
        iss.insert("missing_mm3".to_string(), Value::from(missing));
        iss.insert("excess_mm3".to_string(), Value::from(excess));
        iss.insert("limit_mm3".to_string(), Value::from(VOLUME_TOL));
        issues.push(iss);
    }
    let ok =
        !history.is_empty() && issues.is_empty() && missing <= VOLUME_TOL && excess <= VOLUME_TOL;
    let final_vol = volume(&shape)?;
    let final_regions = boundaries(&shape)?;
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::from(ok));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "history".to_string(),
        Value::Array(history.into_iter().map(Value::Object).collect()),
    );
    out.insert("target_missing_mm3".to_string(), Value::from(missing));
    out.insert("target_excess_mm3".to_string(), Value::from(excess));
    out.insert(
        "initial_volume_mm3".to_string(),
        Value::from(initial_volume),
    );
    out.insert("final_volume_mm3".to_string(), Value::from(final_vol));
    out.insert(
        "removed_volume_mm3".to_string(),
        Value::from(initial_volume - final_vol),
    );
    out.insert(
        "final_regions".to_string(),
        boundaries_to_val(&final_regions),
    );
    out.insert("sagitta_mm".to_string(), Value::from(0.001));
    out.insert(
        "scope".to_string(),
        Value::from(
            "Ordered finite cutter sweeps and supplied tool/fixture envelopes in RZ; no thread cutting.",
        ),
    );
    Ok(out)
}

// py: lathe_cam/preparation_replay.py::_child_progress @ ff7c0a07ad96
pub fn _child_progress(stage: &str) {
    println!("@@STAGE@@{stage}");
    let _ = io::stdout().flush();
}

// py: lathe_cam/preparation_replay.py::replay @ d8c8bd9b9684
pub fn replay(
    ir: &JsonMap<String, Value>,
    contract: &JsonMap<String, Value>,
    progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    if env::var("LATHE_CAM_PREPARATION_REPLAY_CHILD").as_deref() == Ok("1") {
        return _replay_moves(ir, contract, progress);
    }
    Ok(isolate(
        |i, c, p| _replay_moves(i, c, p).unwrap_or_default(),
        ir,
        contract,
        progress,
    ))
}

// py: lathe_cam/preparation_replay.py::main @ 97743a537b19
pub fn main(argv: Option<&[String]>) -> ScResult<i32> {
    let args: Vec<String> = match argv {
        Some(a) => a.to_vec(),
        None => env::args().skip(1).collect(),
    };
    if args.len() < 2 || args[0] != "--child" {
        return Err(ScError::RuntimeError(
            "preparation replay child expected".to_string(),
        ));
    }
    let directory = PathBuf::from(&args[1]);
    let raw = fs::read_to_string(directory.join("input.json"))
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let payload: JsonMap<String, Value> = match serde_json::from_str::<Value>(&raw)? {
        Value::Object(m) => m,
        _ => {
            return Err(ScError::ValueError(
                "invalid child replay payload".to_string(),
            ))
        }
    };
    let ir = payload
        .get("ir")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let contract = payload
        .get("contract")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let mut cb = |stage: &str| _child_progress(stage);
    let result = match _replay_moves(&ir, &contract, Some(&mut cb)) {
        Ok(res) => res,
        Err(exc) => {
            let mut iss = JsonMap::new();
            iss.insert("message".to_string(), Value::from(exc.to_string()));
            iss.insert("status".to_string(), Value::from("unresolved"));
            iss.insert("category".to_string(), Value::from("replay_exception"));
            let mut nf = JsonMap::new();
            nf.insert("category".to_string(), Value::from("replay_exception"));
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::from(false));
            out.insert("status".to_string(), Value::from("unresolved"));
            out.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
            out.insert("history".to_string(), Value::Array(Vec::new()));
            out.insert("final_regions".to_string(), Value::Array(Vec::new()));
            out.insert("native_failure".to_string(), Value::Object(nf));
            out
        }
    };
    let dumped = py_json_dumps(&Value::Object(result), false, None, true);
    fs::write(directory.join("result.json"), dumped.as_bytes())
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok(0)
}
