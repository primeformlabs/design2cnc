//! Independent ordered RZ cutter subtraction for a declared teaching contract.
//! Ported 1:1 from `lathe_cam/teaching_replay.py`.

use std::f64::consts::PI;

use sc_occ::gp::gp_Pnt;
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Common, BRepAlgoAPI_Cut};
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepTools::BRepTools_WireExplorer;
use sc_occ::GProp::GProp_GProps;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_WIRE};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Shape};
use sc_py::{
    py_ceil, py_sort_by_key, BTreeSet, IndexMap, IndexSet, JsonMap, PyFloat, ScError, ScResult,
    Value,
};

use crate::tool_conventions::{blade_cutting_width, blade_edges};

pub const DIALECT: &str = "stepsorter_g71_axial_v1";
pub const SAGITTA: f64 = 0.001;

fn val_to_f64(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|e| ScError::ValueError(format!("could not convert string to float: {e}"))),
        _ => Err(ScError::TypeError(
            "float() argument must be numeric".to_string(),
        )),
    }
}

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

// py: lathe_cam/teaching_replay.py::point_segment_enters @ 732a3f75c096
pub fn point_segment_enters(
    start: (f64, f64),
    end: (f64, f64),
    regions: &[Vec<Vec<(f64, f64)>>],
) -> bool {
    if start.0 * end.0 < 0.0 {
        let t = -start.0 / (end.0 - start.0);
        let axis = (0.0, start.1 + t * (end.1 - start.1));
        return point_segment_enters(start, axis, regions)
            || point_segment_enters(axis, end, regions);
    }
    let p = (start.1, start.0.abs() / 2.0);
    let q = (end.1, end.0.abs() / 2.0);
    let d = (q.0 - p.0, q.1 - p.1);
    let cross = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;

    let mut edges: Vec<((f64, f64), (f64, f64))> = Vec::new();
    for loops in regions {
        for lp in loops {
            let n = lp.len();
            for i in 0..n {
                edges.push((lp[i], lp[(i + 1) % n]));
            }
        }
    }
    let mut ts: BTreeSet<PyFloat> = BTreeSet::new();
    ts.insert(PyFloat(0.0));
    ts.insert(PyFloat(1.0));
    for &(a, b) in &edges {
        let e = (b.0 - a.0, b.1 - a.1);
        let ap = (a.0 - p.0, a.1 - p.1);
        let den = cross(d, e);
        if den.abs() > 1e-12 {
            let t = cross(ap, e) / den;
            let u = cross(ap, d) / den;
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                ts.insert(PyFloat(t));
            }
        }
    }

    let inside = |pt: (f64, f64), lp: &[(f64, f64)]| -> bool {
        let (x, y) = pt;
        let mut hit = false;
        let n = lp.len();
        for i in 0..n {
            let a = lp[i];
            let b = lp[(i + 1) % n];
            let e = (b.0 - a.0, b.1 - a.1);
            if cross((x - a.0, y - a.1), e).abs() < 1e-8
                && a.0.min(b.0) - 1e-8 <= x
                && x <= a.0.max(b.0) + 1e-8
                && a.1.min(b.1) - 1e-8 <= y
                && y <= a.1.max(b.1) + 1e-8
            {
                return false;
            }
            if (a.1 > y) != (b.1 > y) && x < (b.0 - a.0) * (y - a.1) / (b.1 - a.1) + a.0 {
                hit = !hit;
            }
        }
        hit
    };

    let ordered: Vec<f64> = ts.into_iter().map(|v| v.0).collect();
    for pair in ordered.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if b - a < 1e-10 {
            continue;
        }
        let t = (a + b) / 2.0;
        let mut pt = (p.0 + t * d.0, p.1 + t * d.1);
        // The axis is material in a solid of revolution, despite being a 2D edge.
        if pt.1 < 1e-9 {
            pt = (pt.0, 1e-7);
        }
        if regions.iter().any(|loops| {
            let count = loops.iter().filter(|lp| inside(pt, lp)).count();
            count % 2 == 1
        }) {
            return true;
        }
    }
    false
}

// py: lathe_cam/teaching_replay.py::face @ 6cbd401c8a53
pub fn face(points: &[(f64, f64)]) -> ScResult<TopoDS_Shape> {
    let mut polygon = BRepBuilderAPI_MakePolygon::new();
    for &(z, r) in points {
        polygon
            .Add(&gp_Pnt::new(z, r, 0.0))
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    }
    polygon
        .Close()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let wire = polygon
        .Wire()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let mut maker = BRepBuilderAPI_MakeFace::from_wire(&wire, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !maker.IsDone() {
        return Err(ScError::ValueError("invalid cutter polygon".to_string()));
    }
    maker
        .Face()
        .map_err(|e| ScError::custom("OccError", e.to_string()))
}

// py: lathe_cam/teaching_replay.py::rectangle @ 6084725cc4ab
pub fn rectangle(a: f64, b: f64, lo: f64, hi: f64) -> ScResult<TopoDS_Shape> {
    face(&[(a, lo), (b, lo), (b, hi), (a, hi)])
}

// py: lathe_cam/teaching_replay.py::subtract @ 69226f4b7bbd
pub fn subtract(stock: &TopoDS_Shape, cutter: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    let mut cut = BRepAlgoAPI_Cut::new(stock, cutter)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    cut.Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !cut.IsDone() {
        return Err(ScError::ValueError("RZ cutting Boolean failed".to_string()));
    }
    let res = cut
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !BRepCheck_Analyzer::new(&res)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .IsValid()
    {
        return Err(ScError::ValueError("RZ cutting Boolean failed".to_string()));
    }
    Ok(res)
}

// py: lathe_cam/teaching_replay.py::overlap_area @ 633d759c6f31
pub fn overlap_area(stock: &TopoDS_Shape, cutter: &TopoDS_Shape) -> ScResult<f64> {
    let mut common = BRepAlgoAPI_Common::new(stock, cutter)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    common
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !common.IsDone() {
        return Err(ScError::ValueError(
            "rapid cutter intersection unresolved".to_string(),
        ));
    }
    let sh = common
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let mut props = GProp_GProps::new();
    brepgprop::SurfaceProperties(&sh, &mut props)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    Ok(props.Mass().abs())
}

// py: lathe_cam/teaching_replay.py::hull @ 6a7caa70de73
pub fn hull(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut unique: BTreeSet<(PyFloat, PyFloat)> = BTreeSet::new();
    for &(x, y) in points {
        unique.insert((PyFloat(x), PyFloat(y)));
    }
    let sorted_pts: Vec<(f64, f64)> = unique.into_iter().map(|(x, y)| (x.0, y.0)).collect();
    let cross = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let build_half = |seq: &[(f64, f64)]| -> Vec<(f64, f64)> {
        let mut half: Vec<(f64, f64)> = Vec::new();
        for &p in seq {
            while half.len() > 1 && cross(half[half.len() - 2], half[half.len() - 1], p) <= 0.0 {
                half.pop();
            }
            half.push(p);
        }
        if !half.is_empty() {
            half.pop();
        }
        half
    };
    let mut rev_pts = sorted_pts.clone();
    rev_pts.reverse();
    let mut out = build_half(&sorted_pts);
    out.extend(build_half(&rev_pts));
    out
}

// py: lathe_cam/teaching_replay.py::capsule @ cf4ff181515d
pub fn capsule(start: (f64, f64), end: (f64, f64), radius: f64) -> ScResult<TopoDS_Shape> {
    if !radius.is_finite() || radius <= 0.0 {
        return Err(ScError::ValueError(
            "nose radius missing or invalid".to_string(),
        ));
    }
    let n0 = py_ceil(PI / (1.0 - (SAGITTA / radius).min(0.5)).acos())?.max(32);
    let n = 4 * py_ceil((n0 as f64) / 4.0)?;
    let mut pts = Vec::with_capacity((2 * n) as usize);
    for (z, r) in [start, end] {
        for i in 0..n {
            let ang = (i as f64) * 2.0 * PI / (n as f64);
            pts.push((z + radius * ang.cos(), r + radius * ang.sin()));
        }
    }
    face(&hull(&pts))
}

// py: lathe_cam/teaching_replay.py::boundaries @ e8b94355fd1b
pub fn boundaries(shape: &TopoDS_Shape) -> ScResult<Vec<Vec<Vec<(f64, f64)>>>> {
    let mut result = Vec::new();
    let mut faces = TopExp_Explorer::new(shape, TopAbs_FACE)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    while faces.More() {
        let f_sh = faces
            .Current()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut wires = TopExp_Explorer::new(&f_sh, TopAbs_WIRE)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut loops = Vec::new();
        while wires.More() {
            let w_sh = wires
                .Current()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let wire =
                topods::Wire(&w_sh).map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let mut walk = BRepTools_WireExplorer::new(&wire, None)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let mut points = Vec::new();
            while walk.More() {
                let v = walk
                    .CurrentVertex()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let p =
                    BRep_Tool::Pnt(&v).map_err(|e| ScError::custom("OccError", e.to_string()))?;
                points.push((p.X(), p.Y().max(0.0)));
                walk.Next();
            }
            loops.push(points);
            wires.Next();
        }
        result.push(loops);
        faces.Next();
    }
    Ok(result)
}

// py: lathe_cam/teaching_replay.py::state @ d45d612d99bb
pub fn state(shape: &TopoDS_Shape, sid: &str, known: bool) -> ScResult<JsonMap<String, Value>> {
    let regions = boundaries(shape)?;
    let mut intervals: Vec<JsonMap<String, Value>> = Vec::new();
    for loops in &regions {
        let mut edges: Vec<((f64, f64), (f64, f64))> = Vec::new();
        let mut knot_set: BTreeSet<PyFloat> = BTreeSet::new();
        for lp in loops {
            let n = lp.len();
            for i in 0..n {
                edges.push((lp[i], lp[(i + 1) % n]));
                knot_set.insert(PyFloat(lp[i].0));
            }
        }
        let knots: Vec<f64> = knot_set.into_iter().map(|v| v.0).collect();
        for pair in knots.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if b - a < 1e-8 {
                continue;
            }
            let mid = (a + b) / 2.0;
            let mut hits: Vec<(f64, f64, f64)> = Vec::new();
            for &(p, q) in &edges {
                if p.0.min(q.0) < mid && mid < p.0.max(q.0) {
                    let at = |z: f64| p.1 + (q.1 - p.1) * (z - p.0) / (q.0 - p.0);
                    hits.push((at(mid), at(a), at(b)));
                }
            }
            py_sort_by_key(
                &mut hits,
                |&(h0, h1, h2)| (PyFloat(h0), PyFloat(h1), PyFloat(h2)),
                false,
            );
            if hits.len() % 2 != 0 {
                return Err(ScError::ValueError(format!(
                    "unsupported multiply connected radial stock at {mid}: {hits:?}"
                )));
            }
            for chunk in hits.chunks_exact(2) {
                let (lo, hi) = (chunk[0], chunk[1]);
                let count = py_ceil((hi.2 - hi.1).abs().max((lo.2 - lo.1).abs()) / 0.01)?.max(1);
                for i in 0..count {
                    let t = (i as f64 + 0.5) / (count as f64);
                    let mut iv = JsonMap::new();
                    iv.insert(
                        "z0_mm".to_string(),
                        Value::from(a + (b - a) * (i as f64) / (count as f64)),
                    );
                    iv.insert(
                        "z1_mm".to_string(),
                        Value::from(a + (b - a) * ((i + 1) as f64) / (count as f64)),
                    );
                    iv.insert(
                        "od_radius_mm".to_string(),
                        Value::from(hi.1 + t * (hi.2 - hi.1)),
                    );
                    iv.insert(
                        "id_radius_mm".to_string(),
                        Value::from(lo.1 + t * (lo.2 - lo.1)),
                    );
                    intervals.push(iv);
                }
            }
        }
    }
    py_sort_by_key(
        &mut intervals,
        |iv| PyFloat(iv["z0_mm"].as_f64().unwrap_or(0.0)),
        false,
    );
    let regions_val: Vec<Value> = regions
        .into_iter()
        .map(|loops| {
            Value::Array(
                loops
                    .into_iter()
                    .map(|lp| {
                        Value::Array(
                            lp.into_iter()
                                .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                                .collect(),
                        )
                    })
                    .collect(),
            )
        })
        .collect();
    let mut out = JsonMap::new();
    out.insert("stock_id".to_string(), Value::String(sid.to_string()));
    out.insert(
        "kind".to_string(),
        Value::String("revolved_intervals".to_string()),
    );
    out.insert(
        "intervals".to_string(),
        Value::Array(intervals.into_iter().map(Value::Object).collect()),
    );
    out.insert("rz_regions".to_string(), Value::Array(regions_val));
    out.insert(
        "verification_status".to_string(),
        Value::String(if known { "known" } else { "unresolved" }.to_string()),
    );
    Ok(out)
}

// py: lathe_cam/teaching_replay.py::g71_passes @ ec7b33c616d5
pub fn g71_passes(
    cfg: &JsonMap<String, Value>,
    _start: (f64, f64),
    stock_radius: f64,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if cfg.get("dialect").and_then(Value::as_str) != Some(DIALECT) {
        return Err(ScError::ValueError(
            "G71 teaching dialect not declared".to_string(),
        ));
    }
    let doc = val_to_f64(
        cfg.get("doc_mm")
            .ok_or_else(|| ScError::KeyError("doc_mm".to_string()))?,
    )?;
    let u = val_to_f64(
        cfg.get("u_allow_mm")
            .ok_or_else(|| ScError::KeyError("u_allow_mm".to_string()))?,
    )?;
    let w = val_to_f64(
        cfg.get("w_allow_mm")
            .ok_or_else(|| ScError::KeyError("w_allow_mm".to_string()))?,
    )?;
    let profile = cfg
        .get("profile")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("profile".to_string()))?;
    let mut pts: Vec<(f64, f64)> = Vec::with_capacity(profile.len());
    for pv in profile {
        let pm = pv
            .as_object()
            .ok_or_else(|| ScError::TypeError("profile point must be object".to_string()))?;
        let z = val_to_f64(
            pm.get("z_mm")
                .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
        )? + w;
        let r = val_to_f64(
            pm.get("x_mm")
                .ok_or_else(|| ScError::KeyError("x_mm".to_string()))?,
        )? / 2.0
            + u / 2.0;
        pts.push((z, r));
    }
    let bad_pts = !doc.is_finite()
        || !u.is_finite()
        || !w.is_finite()
        || !pts.iter().all(|(z, r)| z.is_finite() && r.is_finite())
        || doc <= 0.0
        || u < 0.0
        || pts.len() < 2
        || pts.windows(2).any(|pair| pair[1].0 > pair[0].0 + 1e-9)
        || pts.iter().map(|&(_, r)| r).fold(f64::INFINITY, f64::min) < 0.0;
    if bad_pts {
        return Err(ScError::ValueError(
            "unsupported G71 contour or parameters".to_string(),
        ));
    }
    let bottom = pts.iter().map(|&(_, r)| r).fold(f64::INFINITY, f64::min);
    let count = py_ceil((stock_radius - bottom).max(0.0) / doc)?;
    if count > 1000 {
        return Err(ScError::ValueError("G71 pass limit exceeded".to_string()));
    }
    let mut cuts: Vec<JsonMap<String, Value>> = Vec::new();
    for i in 1..=count {
        let r = bottom.max(stock_radius - (i as f64) * doc);
        for pair in pts.windows(2) {
            let ((za, ra), (zb, rb)) = (pair[0], pair[1]);
            if (za - zb).abs() <= 1e-9 {
                let (lo, hi) = if ra <= rb { (ra, rb) } else { (rb, ra) };
                if lo - 1e-9 <= r && r <= hi + 1e-9 && hi - lo > 1e-9 {
                    let mut c = JsonMap::new();
                    c.insert("x_mm".to_string(), Value::from(2.0 * ra.max(r)));
                    c.insert("x_end_mm".to_string(), Value::from(2.0 * r));
                    c.insert("z_start_mm".to_string(), Value::from(za));
                    c.insert("z_end_mm".to_string(), Value::from(zb));
                    c.insert(
                        "kind".to_string(),
                        Value::String("radial_shoulder".to_string()),
                    );
                    cuts.push(c);
                }
                continue;
            }
            if ra.min(rb) > r + 1e-9 {
                continue;
            }
            let mut a = za;
            let mut b = zb;
            if ra > r {
                a = za + (zb - za) * (r - ra) / (rb - ra);
            }
            if rb > r {
                b = za + (zb - za) * (r - ra) / (rb - ra);
            }
            if a - b > 1e-8 {
                let mut c = JsonMap::new();
                c.insert("x_mm".to_string(), Value::from(2.0 * r));
                c.insert("x_end_mm".to_string(), Value::from(2.0 * r));
                c.insert("z_start_mm".to_string(), Value::from(a));
                c.insert("z_end_mm".to_string(), Value::from(b));
                cuts.push(c);
            }
        }
    }
    for pair in pts.windows(2) {
        let ((za, ra), (zb, rb)) = (pair[0], pair[1]);
        if (za - zb).abs() <= 1e-9 && (ra - rb).abs() <= 1e-9 {
            continue;
        }
        let mut c = JsonMap::new();
        c.insert("x_mm".to_string(), Value::from(2.0 * ra));
        c.insert("x_end_mm".to_string(), Value::from(2.0 * rb));
        c.insert("z_start_mm".to_string(), Value::from(za));
        c.insert("z_end_mm".to_string(), Value::from(zb));
        c.insert(
            "kind".to_string(),
            Value::String("rough_allowance_contour".to_string()),
        );
        cuts.push(c);
    }
    Ok(cuts)
}

// py: lathe_cam/teaching_replay.py::replay @ c235859c73ee
pub fn replay(
    ir: &mut JsonMap<String, Value>,
    plan: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let blank = plan
        .get("stock")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("stock".to_string()))?;
    let a = val_to_f64(&blank["z_blank_min_mm"])?;
    let b = val_to_f64(&blank["z_blank_max_mm"])?;
    let radius = val_to_f64(&blank["diameter_mm"])? / 2.0;
    let mut shape = rectangle(a, b, 0.0, radius)?;
    let mut current = state(&shape, "S0", true)?;
    let mut states = JsonMap::new();
    states.insert("S0".to_string(), Value::Object(current.clone()));
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();

    let mut previous = match ir.get("initial_position").and_then(Value::as_object) {
        Some(init) if !init.is_empty() => {
            Some((val_to_f64(&init["z_mm"])?, val_to_f64(&init["x_mm"])? / 2.0))
        }
        _ => None,
    };

    let mut ops: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(op_arr) = plan.get("operations").and_then(Value::as_array) {
        for ov in op_arr {
            if let Some(om) = ov.as_object() {
                if let Some(oid) = om.get("op_id").and_then(Value::as_str) {
                    ops.insert(oid.to_string(), om);
                }
            }
        }
    }

    let mut groups_vec: Vec<JsonMap<String, Value>> = ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut group_idx: IndexMap<String, usize> = IndexMap::new();
    for (idx, g) in groups_vec.iter_mut().enumerate() {
        for k in [
            "stock_before_id",
            "stock_after_id",
            "_stock_before_obj",
            "_stock_after_obj",
        ] {
            g.shift_remove(k);
        }
        if let Some(oid) = g.get("op_id").and_then(Value::as_str) {
            group_idx.insert(oid.to_string(), idx);
        }
    }

    let mut moves_vec: Vec<JsonMap<String, Value>> = ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut seen: IndexSet<String> = IndexSet::new();

    for (i, m) in moves_vec.iter_mut().enumerate() {
        let move_id = format!("M{}", i + 1);
        m.insert("move_id".to_string(), Value::String(move_id.clone()));
        for k in [
            "stock_sweep",
            "expanded_passes",
            "expanded_moves",
            "cycle_return",
        ] {
            m.shift_remove(k);
        }
        let cur_sid = current["stock_id"].as_str().unwrap_or("").to_string();
        m.insert(
            "stock_before_id".to_string(),
            Value::String(cur_sid.clone()),
        );
        let opid = m
            .get("op_id")
            .and_then(Value::as_str)
            .map(ToString::to_string);
        let g_pos = opid.as_deref().and_then(|id| group_idx.get(id).copied());
        if let (Some(idx), Some(ref oid)) = (g_pos, &opid) {
            if !seen.contains(oid) {
                groups_vec[idx].insert("stock_before_id".to_string(), Value::String(cur_sid));
                seen.insert(oid.clone());
            }
        }

        let step_res: ScResult<Option<(f64, f64)>> = (|| {
            let mut end = (
                val_to_f64(
                    m.get("z_mm")
                        .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
                )?,
                val_to_f64(
                    m.get("x_mm")
                        .ok_or_else(|| ScError::KeyError("x_mm".to_string()))?,
                )? / 2.0,
            );
            if !end.0.is_finite() || !end.1.is_finite() {
                return Err(ScError::ValueError("non-finite motion".to_string()));
            }
            let op_row = opid
                .as_deref()
                .and_then(|id| ops.get(id).copied())
                .ok_or_else(|| ScError::KeyError("op_id".to_string()))?;
            let asm = op_row
                .get("assembly")
                .and_then(Value::as_object)
                .filter(|a| !a.is_empty());
            if g_pos.is_none() || asm.is_none() {
                return Err(ScError::ValueError(
                    "missing operation/tool identity".to_string(),
                ));
            }
            let asm = asm.unwrap();
            let role = asm
                .get("role")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("role".to_string()))?;
            let mut ref_str = asm
                .get("ir_reference")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or_else(|| {
                    asm.get("z_program_reference")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                });
            if matches!(role, "partoff" | "groove_external") {
                ref_str = asm
                    .get("z_program_reference")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .or_else(|| {
                        asm.get("ir_reference")
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                    });
            }
            let move_type = m
                .get("move_type")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("move_type".to_string()))?;
            if move_type == "rapid" {
                if let Some(prev) = previous {
                    if ref_str == Some("nose_centre") {
                        let nr = val_to_f64(
                            asm.get("nose_radius_mm")
                                .ok_or_else(|| ScError::KeyError("nose_radius_mm".to_string()))?,
                        )?;
                        let area = overlap_area(&shape, &capsule(prev, end, nr)?)?;
                        if area > 1e-6 {
                            let mut issue = JsonMap::new();
                            issue.insert(
                                "code".to_string(),
                                Value::String("rapid_tool_through_remaining_stock".to_string()),
                            );
                            issue
                                .insert("severity".to_string(), Value::String("error".to_string()));
                            issue.insert(
                                "operation".to_string(),
                                opid.clone().map(Value::String).unwrap_or(Value::Null),
                            );
                            issue.insert("move_id".to_string(), Value::String(move_id.clone()));
                            issue.insert(
                                "explanation".to_string(),
                                Value::String(
                                    "Swept nose intersects chronological stock.".to_string(),
                                ),
                            );
                            issue.insert("intersection_area_mm2".to_string(), Value::from(area));
                            issues.push(issue);
                        }
                    }
                }
            } else {
                let prev =
                    previous.ok_or_else(|| ScError::ValueError("cut start unknown".to_string()))?;
                let ref_s = ref_str.ok_or_else(|| {
                    ScError::ValueError("tool reference not explicitly declared".to_string())
                })?;
                if asm.get("reference_assumed").is_some_and(value_is_truthy)
                    && asm.get("reference_basis").and_then(Value::as_str)
                        != Some("declared_teaching_assumption")
                {
                    return Err(ScError::ValueError(
                        "assumed tool reference lacks a declared teaching basis".to_string(),
                    ));
                }
                if asm.get("geometry_assumed").is_some_and(value_is_truthy) {
                    return Err(ScError::ValueError(
                        "physical cutter geometry is unspecified".to_string(),
                    ));
                }
                if move_type == "g71" && role == "od_rough" && ref_s == "contour" {
                    let ivs = current["intervals"]
                        .as_array()
                        .ok_or_else(|| ScError::ValueError("no intervals".to_string()))?;
                    let remaining_radius = ivs
                        .iter()
                        .map(|iv| iv["od_radius_mm"].as_f64().unwrap_or(f64::NEG_INFINITY))
                        .fold(f64::NEG_INFINITY, f64::max);
                    let remaining_front = ivs
                        .iter()
                        .map(|iv| iv["z1_mm"].as_f64().unwrap_or(f64::NEG_INFINITY))
                        .fold(f64::NEG_INFINITY, f64::max);
                    let g71_cfg = m
                        .get("g71")
                        .and_then(Value::as_object)
                        .ok_or_else(|| ScError::KeyError("g71".to_string()))?;
                    let passes = g71_passes(g71_cfg, prev, remaining_radius)?;
                    let retract = val_to_f64(
                        g71_cfg
                            .get("retract_mm")
                            .ok_or_else(|| ScError::KeyError("retract_mm".to_string()))?,
                    )?;
                    if !retract.is_finite()
                        || retract <= 0.0
                        || prev.1 < remaining_radius
                        || prev.0 <= remaining_front
                    {
                        return Err(ScError::ValueError(
                            "G71 entry or retract not clear of blank".to_string(),
                        ));
                    }
                    let clear = radius.max(prev.1) + retract;
                    let mut expanded: Vec<JsonMap<String, Value>> = Vec::new();
                    for (j, p) in passes.iter().enumerate() {
                        let cur_id = current["stock_id"].as_str().unwrap_or("").to_string();
                        let prev_z = if j == 0 {
                            prev.0
                        } else {
                            passes[j - 1]["z_end_mm"].as_f64().unwrap_or(0.0)
                        };
                        let za = p["z_start_mm"].as_f64().unwrap_or(0.0);
                        let zb = p["z_end_mm"].as_f64().unwrap_or(0.0);
                        let ra = p["x_mm"].as_f64().unwrap_or(0.0) / 2.0;
                        let rb = p["x_end_mm"].as_f64().unwrap_or(0.0) / 2.0;
                        let mk = |mt: &str, x: f64, z: f64, sb: &str| {
                            let mut mv = JsonMap::new();
                            mv.insert("move_type".to_string(), Value::String(mt.to_string()));
                            mv.insert("x_mm".to_string(), Value::from(x));
                            mv.insert("z_mm".to_string(), Value::from(z));
                            mv.insert("stock_before_id".to_string(), Value::String(sb.to_string()));
                            mv
                        };
                        let m0 = mk("rapid", 2.0 * clear, prev_z, &cur_id);
                        let m1 = mk("rapid", 2.0 * clear, za, &cur_id);
                        let mut m2 = mk("linear", p["x_mm"].as_f64().unwrap_or(0.0), za, &cur_id);
                        let mut m3 =
                            mk("linear", p["x_end_mm"].as_f64().unwrap_or(0.0), zb, &cur_id);
                        let poly_pts = if (za - zb).abs() > 1e-9 {
                            vec![(zb, rb), (za, ra), (za, radius + 10.0), (zb, radius + 10.0)]
                        } else {
                            Vec::new()
                        };
                        let pts_to_val = |pts: &[(f64, f64)]| {
                            Value::Array(
                                pts.iter()
                                    .map(|&(z, r)| {
                                        Value::Array(vec![Value::from(z), Value::from(r)])
                                    })
                                    .collect(),
                            )
                        };
                        let mut rg2 = JsonMap::new();
                        rg2.insert(
                            "model".to_string(),
                            Value::String("ideal_contour".to_string()),
                        );
                        rg2.insert(
                            "boundary_rz".to_string(),
                            pts_to_val(&[(za, clear), (za, ra)]),
                        );
                        rg2.insert("sweep_rz".to_string(), Value::Array(Vec::new()));
                        m2.insert("replay_geometry".to_string(), Value::Object(rg2));

                        let mut rg3 = JsonMap::new();
                        rg3.insert(
                            "model".to_string(),
                            Value::String("ideal_contour".to_string()),
                        );
                        rg3.insert("boundary_rz".to_string(), pts_to_val(&[(za, ra), (zb, rb)]));
                        rg3.insert("sweep_rz".to_string(), pts_to_val(&poly_pts));
                        m3.insert("replay_geometry".to_string(), Value::Object(rg3));

                        if (za - zb).abs() > 1e-9 {
                            shape = subtract(&shape, &face(&poly_pts)?)?;
                        }
                        current =
                            state(&shape, &format!("S{}_P{}", i + 1, j + 1), issues.is_empty())?;
                        let after_id = current["stock_id"].as_str().unwrap_or("").to_string();
                        states.insert(after_id.clone(), Value::Object(current.clone()));
                        m3.insert("stock_after_id".to_string(), Value::String(after_id));
                        expanded.push(m0);
                        expanded.push(m1);
                        expanded.push(m2);
                        expanded.push(m3);
                    }
                    if let Some(last_pass) = passes.last() {
                        let cur_id = current["stock_id"].as_str().unwrap_or("").to_string();
                        let last_z = last_pass["z_end_mm"].as_f64().unwrap_or(0.0);
                        for (x, z) in [
                            (2.0 * clear, last_z),
                            (2.0 * clear, prev.0),
                            (prev.1 * 2.0, prev.0),
                        ] {
                            let mut mv = JsonMap::new();
                            mv.insert("move_type".to_string(), Value::String("rapid".to_string()));
                            mv.insert("x_mm".to_string(), Value::from(x));
                            mv.insert("z_mm".to_string(), Value::from(z));
                            mv.insert("stock_before_id".to_string(), Value::String(cur_id.clone()));
                            expanded.push(mv);
                        }
                    }
                    m.insert(
                        "expanded_passes".to_string(),
                        Value::Array(passes.into_iter().map(Value::Object).collect()),
                    );
                    m.insert(
                        "expanded_moves".to_string(),
                        Value::Array(expanded.into_iter().map(Value::Object).collect()),
                    );
                    let mut ret = JsonMap::new();
                    ret.insert("x_mm".to_string(), Value::from(prev.1 * 2.0));
                    ret.insert("z_mm".to_string(), Value::from(prev.0));
                    m.insert("cycle_return".to_string(), Value::Object(ret));
                    end = prev;
                } else if move_type != "linear" {
                    return Err(ScError::ValueError("unsupported move/cycle".to_string()));
                } else if role == "face" && ref_s == "contour" {
                    if (prev.0 - end.0).abs() > 1e-8
                        || prev.1.max(end.1) < radius
                        || prev.1.min(end.1) > 0.0
                    {
                        return Err(ScError::ValueError(
                            "full constant-Z facing sweep not established".to_string(),
                        ));
                    }
                    shape = subtract(&shape, &rectangle(end.0, b + 10.0, 0.0, radius + 10.0)?)?;
                } else if matches!(role, "od_profile" | "od_finish") && ref_s == "nose_centre" {
                    let nr = val_to_f64(
                        asm.get("nose_radius_mm")
                            .ok_or_else(|| ScError::KeyError("nose_radius_mm".to_string()))?,
                    )?;
                    shape = subtract(&shape, &capsule(prev, end, nr)?)?;
                } else if role == "drill"
                    && matches!(ref_s, "centerline" | "drill_axis" | "tool_axis_tip")
                {
                    let dia = asm
                        .get("drill_dia_mm")
                        .filter(|v| value_is_truthy(v))
                        .map(val_to_f64)
                        .transpose()?
                        .unwrap_or(0.0);
                    if dia <= 0.0 || prev.1.abs() > 1e-6 || end.1.abs() > 1e-6 {
                        return Err(ScError::ValueError(
                            "drill diameter or axial trajectory is invalid".to_string(),
                        ));
                    }
                    let (z_lo, z_hi) = if prev.0 <= end.0 {
                        (prev.0, end.0)
                    } else {
                        (end.0, prev.0)
                    };
                    shape = subtract(&shape, &rectangle(z_lo, z_hi, 0.0, dia / 2.0)?)?;
                    let mut sweep = JsonMap::new();
                    sweep.insert("role".to_string(), Value::String("drill".to_string()));
                    sweep.insert("z0".to_string(), Value::from(z_lo));
                    sweep.insert("z1".to_string(), Value::from(z_hi));
                    sweep.insert("dia".to_string(), Value::from(dia));
                    sweep.insert(
                        "note".to_string(),
                        if asm.get("flat_tip").is_some_and(value_is_truthy) {
                            Value::Null
                        } else {
                            Value::String(
                                "cylinder reconstructed; drill-point geometry unverified"
                                    .to_string(),
                            )
                        },
                    );
                    m.insert("stock_sweep".to_string(), Value::Object(sweep));
                } else if role == "bore"
                    && matches!(
                        ref_s,
                        "contour" | "nose_centre" | "sharp_tip" | "theoretical_tip"
                    )
                {
                    if (prev.0 - end.0).abs() < 1e-9 {
                        let fin_front = val_to_f64(
                            plan.get("setup")
                                .and_then(Value::as_object)
                                .and_then(|s| s.get("finished_front_z_mm"))
                                .ok_or_else(|| {
                                    ScError::KeyError("finished_front_z_mm".to_string())
                                })?,
                        )?;
                        if end.0 < fin_front - 1e-8 {
                            return Err(ScError::ValueError(
                                "internal radial boring shoulder unsupported".to_string(),
                            ));
                        }
                    } else if (prev.1 - end.1).abs() > 1e-6 {
                        return Err(ScError::ValueError(
                            "non-axial bore sweep is not implemented".to_string(),
                        ));
                    } else {
                        let (z_lo, z_hi) = if prev.0 <= end.0 {
                            (prev.0, end.0)
                        } else {
                            (end.0, prev.0)
                        };
                        let r_bore = prev.1.max(end.1);
                        shape = subtract(&shape, &rectangle(z_lo, z_hi, 0.0, r_bore)?)?;
                        let mut sweep = JsonMap::new();
                        sweep.insert("role".to_string(), Value::String("bore".to_string()));
                        sweep.insert("z0".to_string(), Value::from(z_lo));
                        sweep.insert("z1".to_string(), Value::from(z_hi));
                        sweep.insert("id_dia".to_string(), Value::from(2.0 * r_bore));
                        m.insert("stock_sweep".to_string(), Value::Object(sweep));
                    }
                } else if matches!(role, "partoff" | "groove_external")
                    && matches!(ref_s, "insert_centerline" | "free_side_edge")
                {
                    if (prev.0 - end.0).abs() > 1e-8 {
                        return Err(ScError::ValueError(
                            "unsupported nonradial blade motion".to_string(),
                        ));
                    }
                    let width = blade_cutting_width(asm)?;
                    let tip = asm
                        .get("tip_radius_mm")
                        .filter(|v| value_is_truthy(v))
                        .map(val_to_f64)
                        .transpose()?
                        .unwrap_or(0.0);
                    if width <= 0.0 || tip < 0.0 || 2.0 * tip > width {
                        return Err(ScError::ValueError("invalid blade geometry".to_string()));
                    }
                    let (lo, hi) = blade_edges(end.0, width, ref_s)?;
                    let cutter = if tip != 0.0 {
                        let n = py_ceil(PI / 2.0 / (1.0 - (SAGITTA / tip).min(0.5)).acos())?.max(8);
                        let mut points = vec![(lo, radius + 10.0), (hi, radius + 10.0)];
                        for j in 0..=n {
                            let ang = -(j as f64) * PI / 2.0 / (n as f64);
                            points
                                .push((hi - tip + tip * ang.cos(), end.1 + tip + tip * ang.sin()));
                        }
                        for j in 0..=n {
                            let ang = -PI / 2.0 - (j as f64) * PI / 2.0 / (n as f64);
                            points
                                .push((lo + tip + tip * ang.cos(), end.1 + tip + tip * ang.sin()));
                        }
                        face(&points)?
                    } else {
                        rectangle(lo, hi, end.1, radius + 10.0)?
                    };
                    if prev.1 < radius && role == "partoff" {
                        return Err(ScError::ValueError(
                            "blade entry not outside stock".to_string(),
                        ));
                    }
                    if role == "groove_external" && prev.1 + 1e-9 < end.1 {
                        return Err(ScError::ValueError(
                            "groove entry not outside remaining OD".to_string(),
                        ));
                    }
                    shape = subtract(&shape, &cutter)?;
                    let mut sweep = JsonMap::new();
                    sweep.insert("role".to_string(), Value::String(role.to_string()));
                    sweep.insert("z0".to_string(), Value::from(lo));
                    sweep.insert("z1".to_string(), Value::from(hi));
                    sweep.insert("x1_dia".to_string(), Value::from(end.1 * 2.0));
                    m.insert("stock_sweep".to_string(), Value::Object(sweep));
                } else {
                    return Err(ScError::ValueError(
                        "unsupported cutting geometry/reference".to_string(),
                    ));
                }
                current = state(&shape, &format!("S{}", i + 1), issues.is_empty())?;
                states.insert(
                    current["stock_id"].as_str().unwrap_or("").to_string(),
                    Value::Object(current.clone()),
                );
            }
            Ok(Some(end))
        })();

        let end_pt = match step_res {
            Ok(pt) => pt,
            Err(exc) => {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String("stock_sweep_unresolved".to_string()),
                );
                issue.insert("severity".to_string(), Value::String("error".to_string()));
                issue.insert(
                    "operation".to_string(),
                    opid.clone().map(Value::String).unwrap_or(Value::Null),
                );
                issue.insert("move_id".to_string(), Value::String(move_id.clone()));
                issue.insert(
                    "explanation".to_string(),
                    Value::String(exc.message().to_string()),
                );
                issues.push(issue);
                current = current.clone();
                let new_sid = format!("S{}", i + 1);
                current.insert("stock_id".to_string(), Value::String(new_sid.clone()));
                current.insert(
                    "verification_status".to_string(),
                    Value::String("unresolved".to_string()),
                );
                states.insert(new_sid, Value::Object(current.clone()));
                None
            }
        };
        let after_sid = current["stock_id"].as_str().unwrap_or("").to_string();
        m.insert(
            "stock_after_id".to_string(),
            Value::String(after_sid.clone()),
        );
        if let Some(idx) = g_pos {
            groups_vec[idx].insert("stock_after_id".to_string(), Value::String(after_sid));
        }
        previous = end_pt;
    }

    for g in &mut groups_vec {
        let oid = g
            .get("op_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if !seen.contains(&oid) {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("operation_not_executed".to_string()),
            );
            issue.insert("severity".to_string(), Value::String("error".to_string()));
            issue.insert("operation".to_string(), Value::String(oid));
            issues.push(issue);
        }
        g.insert(
            "execution_status".to_string(),
            Value::String(if !issues.is_empty() {
                "unresolved".to_string()
            } else {
                "replayed_under_declared_teaching_assumptions".to_string()
            }),
        );
        g.insert("machining_complete".to_string(), Value::Bool(false));
    }

    let failed = issues.iter().any(|it| {
        it.get("code").and_then(Value::as_str) == Some("rapid_tool_through_remaining_stock")
    });
    let status = if failed {
        "failed"
    } else if !issues.is_empty() {
        "unresolved"
    } else {
        "passed"
    };
    let mut result = JsonMap::new();
    result.insert("status".to_string(), Value::String(status.to_string()));
    result.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    result.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    result.insert("final_stock_id".to_string(), current["stock_id"].clone());
    result.insert(
        "scope".to_string(),
        Value::String("ordered_rz_cutter_booleans".to_string()),
    );
    result.insert(
        "basis".to_string(),
        Value::String("declared_teaching_assumptions".to_string()),
    );
    result.insert("machine_setup_confirmed".to_string(), Value::Bool(false));
    result.insert("cutter_sagitta_mm".to_string(), Value::from(SAGITTA));
    result.insert("dialect".to_string(), Value::String(DIALECT.to_string()));

    ir.insert(
        "moves".to_string(),
        Value::Array(moves_vec.into_iter().map(Value::Object).collect()),
    );
    ir.insert(
        "pass_groups".to_string(),
        Value::Array(groups_vec.into_iter().map(Value::Object).collect()),
    );
    ir.insert("stock_states".to_string(), Value::Object(states));
    ir.insert("stock_replay".to_string(), Value::Object(result.clone()));
    Ok(result)
}
