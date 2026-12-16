//! 1:1 Rust port of `backend/app/services/milling_face_gaps.py` (357 lines, 10 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! A plan operation is its `MachiningPlanOperation.to_dict()` dict (as milling_surface_finish does).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_surface_extraction::CqShape;
use crate::shared::prelude::*;

pub const TOLERANCE_MM: f64 = 0.05;
pub const GAP_SURFACE_NAME: &str = "surface_finish_gap";
use crate::face_steps::GAP_STEP;

// The calls into modules whose ports have no signature yet (pending-calls-w1.md).
fn call_face_check(part: &Value, plan: &Value, cutters: Option<crate::milling_hole_methods::CutterList<'_>>) -> ScResult<Value> {
    crate::face_check::face_check(part, plan, cutters, None)
}
use crate::face_check::NO_STEP;
fn call_square(face: &Value) -> bool {
    crate::face_check::_square(face)
}
fn call_cardinal(value: &Value) -> Option<String> {
    crate::face_check::_cardinal(value).map(str::to_string)
}
fn call_planes(faces: &[Value]) -> Vec<Value> {
    crate::milling_setup_plan::_planes(faces).into_iter().cloned().collect()
}
fn call_floor_reach(face: &Value, planes: &[Value]) -> ScResult<String> {
    let planes: Vec<&Value> = planes.iter().collect();
    Ok(crate::milling_setup_plan::floor_reach(face, &planes)?.to_string())
}
fn call_transverse(axis: &str) -> ScResult<(String, String)> {
    let (u, v) = crate::milling_setup_plan::_transverse(axis)?;
    Ok((u.to_string(), v.to_string()))
}
fn call_face_coordinates(point: &IndexMap<String, f64>, selector: &str, origin: &IndexMap<String, f64>) -> ScResult<(f64, f64)> {
    let dict = |m: &IndexMap<String, f64>| Value::Object(m.iter().map(|(k, v)| (k.clone(), num_f(*v))).collect());
    crate::milling_setup_plan::face_coordinates(&dict(point), selector, &dict(origin))
}
fn call_fits(mill: &Value, wall: f64, depth: f64) -> bool {
    crate::milling_end_mill_rule::fits(mill, wall, Some(depth), None)
}
fn call_best_cutter(fitting: &[Value], material: &Value, depth: f64) -> ScResult<Option<Value>> {
    crate::milling_catalogue::best_cutter(fitting, material.as_str(), depth, None, true, 1.0, None)
}
fn call_hole_tool(tool: &Value) -> Value {
    crate::milling_hole_methods::_tool(tool)
}

/// `MachiningPlanOperation(...).to_dict()` with the dataclass defaults (owner A; pending-calls-w1.md).
fn plan_operation(
    id: &str,
    sequence: i64,
    operation_type: &str,
    label: &str,
    description: &str,
    confidence: &str,
    feature_ids: Vec<Value>,
    params: Value,
    status: &str,
    preview_mode: &str,
    geometry_source: &str,
) -> Value {
    json!({
        "id": id, "sequence": sequence, "route_step_id": "cnc_milling_route_summary", "label": label,
        "description": description, "operation_type": operation_type, "status": status, "confidence": confidence,
        "preview_mode": preview_mode, "geometry_source": geometry_source, "can_affect_final_shape": true,
        "validation_status": "not_run", "feature_ids": feature_ids, "params": params,
    })
}

/// `{str(face["id"]): face for face in part.get("faces") or [] if isinstance(face, dict) and face.get("id")}`
fn faces_by_id(part: &Value) -> IndexMap<String, &Value> {
    let mut faces = IndexMap::new();
    for face in items_if_list(get(part, "faces")) {
        if is_dict(face) && truthy(get(face, "id")) {
            faces.insert(py_str(get(face, "id")), face);
        }
    }
    faces
}

fn text(value: &Value) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        String::new()
    }
}

fn axis_index(axis: &str) -> ScResult<usize> {
    "xyz".find(axis).filter(|_| axis.len() == 1).ok_or_else(|| ScError::value_error("substring not found"))
}


fn pmax(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}
fn pmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

// py: backend/app/services/milling_face_gaps.py::_number @ 53ec0bf2d114
pub fn _number(value: &Value) -> Option<f64> {
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    match py_float(value) {
        Ok(number) if number.is_finite() => Some(number),
        _ => None,
    }
}

// py: backend/app/services/milling_face_gaps.py::gap_faces @ fa6bfa03ba06
/// `cutters`: the list as the caller gives it (a plain list, or an `OwnedCutters` with its context).
pub fn gap_faces<'c, C: Into<crate::milling_hole_methods::CutterList<'c>>>(
    part: &Value,
    operations: &[Value],
    stock: &Value,
    cutters: Option<C>,
    laser_faces: Option<&[String]>,
    extruded_profile_faces: Option<&Value>,
) -> ScResult<Vec<Value>> {
    let cutters: Option<crate::milling_hole_methods::CutterList<'c>> = cutters.map(Into::into);
    let mut coverage_map = JsonMap::new();
    if let Some(faces) = laser_faces.filter(|f| !f.is_empty()) {
        let mut sorted = faces.to_vec();
        sorted.sort();
        coverage_map.insert("laser_faces".into(), json!(sorted));
    }
    if let Some(extruded) = extruded_profile_faces.filter(|v| truthy(v)) {
        coverage_map.insert("extruded_profile_faces".into(), extruded.clone());
    }
    let coverage = Value::Object(coverage_map);
    let plan = json!({"operations": operations, "stock": stock, "coverage": coverage, "finished_envelope": {}});
    let report = call_face_check(part, &plan, cutters)?;
    let mut out = vec![];
    for row in as_list(get(&report, "rows")) {
        if !py_eq(get(row, "status"), &json!("made")) && text(get(row, "reason")).ends_with(NO_STEP) {
            out.push(get(row, "id").clone());
        }
    }
    Ok(out)
}

/// All face IDs whose current `face_check` status is not `"made"` (including deep internal fillets whose axial reach
/// failed and corner blends in `unavailable` surface-finish ops), used to discover bull-nose floor-to-wall fillet ops.
pub fn unmade_faces<'c, C: Into<crate::milling_hole_methods::CutterList<'c>>>(
    part: &Value,
    operations: &[Value],
    stock: &Value,
    cutters: Option<C>,
    laser_faces: Option<&[String]>,
    extruded_profile_faces: Option<&Value>,
) -> ScResult<Vec<String>> {
    let cutters: Option<crate::milling_hole_methods::CutterList<'c>> = cutters.map(Into::into);
    let mut coverage_map = JsonMap::new();
    if let Some(faces) = laser_faces.filter(|f| !f.is_empty()) {
        let mut sorted = faces.to_vec();
        sorted.sort();
        coverage_map.insert("laser_faces".into(), json!(sorted));
    }
    if let Some(extruded) = extruded_profile_faces.filter(|v| truthy(v)) {
        coverage_map.insert("extruded_profile_faces".into(), extruded.clone());
    }
    let coverage = Value::Object(coverage_map);
    let plan = json!({"operations": operations, "stock": stock, "coverage": coverage, "finished_envelope": {}});
    let report = call_face_check(part, &plan, cutters)?;
    let mut out = vec![];
    for row in as_list(get(&report, "rows")) {
        if !py_eq(get(row, "status"), &json!("made")) {
            let id = py_str(get(row, "id"));
            if !id.is_empty() {
                out.push(id);
            }
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_face_gaps.py::missing_setups @ 5d9c9b18c824
/// A KeyError of `floor_reach` (a plane with no axis or coordinate) is the error of the result, as in Python.
pub fn missing_setups(part: &Value, gaps: &[String], setups: &[String]) -> ScResult<Vec<String>> {
    let faces = faces_by_id(part);
    let all: Vec<Value> = faces.values().map(|face| (*face).clone()).collect();
    let planes: Vec<Value> = call_planes(&all).into_iter().filter(|plane| call_square(plane)).collect();
    let mut found: Vec<String> = vec![];
    let empty = json!({});
    for face_id in gaps {
        let face = faces.get(face_id).cloned().unwrap_or(&empty);
        let side = text(get(face, "outward_side"));
        let first: String = side.chars().take(1).collect();
        let rest: String = side.chars().skip(1).collect();
        if !py_eq(get(face, "type"), &json!("plane"))
            || !call_square(face)
            || _number(get(face, "coordinate")).is_none()
            || !(first == "+" || first == "-")
            || !py_eq(&json!(rest.to_lowercase()), get(face, "axis"))
        {
            continue;
        }
        let selector = format!("{}{}", if first == "+" { ">" } else { "<" }, rest.to_uppercase());
        if setups.contains(&selector)
            || found.contains(&selector)
            || call_floor_reach(face, &planes)? == "none"
        {
            continue;
        }
        found.push(selector);
    }
    Ok(found)
}

// py: backend/app/services/milling_face_gaps.py::_transverse_extent @ 095157aff73f
pub fn _transverse_extent(face: &Value, axis: &str, centre: (f64, f64)) -> ScResult<Option<f64>> {
    let (first, second) = call_transverse(axis)?;
    let index = (axis_index(&first)?, axis_index(&second)?);
    let mut points: Vec<&Value> = vec![];
    for lp in items_if_list(get(face, "loops")) {
        if !is_dict(lp) {
            continue;
        }
        for point in as_list(get(lp, "points_3d")) {
            if is_list(point) && as_list(point).len() == 3 {
                points.push(point);
            }
        }
    }
    if py_eq(get(face, "type"), &json!("plane")) && !points.is_empty() {
        let mut best: Option<f64> = None;
        for point in points {
            let p = as_list(point);
            let d = py_hypot(py_float(&p[index.0])? - centre.0, py_float(&p[index.1])? - centre.1);
            if best.map_or(true, |b| d > b) {
                best = Some(d);
            }
        }
        return Ok(best);
    }
    let geometry = or(get(face, "analytic_geometry"), &NONE);
    let origin = get(geometry, "axis_origin_mm");
    let radius = _number(get(geometry, "radius_mm"));
    if let Some(radius) = radius {
        if py_eq(get(face, "type"), &json!("cylinder")) && radius != 0.0 && is_list(origin) && as_list(origin).len() == 3 {
            let o = as_list(origin);
            if py_hypot(py_float(&o[index.0])? - centre.0, py_float(&o[index.1])? - centre.1) <= TOLERANCE_MM {
                return Ok(Some(radius));
            }
        }
    }
    let bbox = or(get(face, "bbox"), &NONE);
    let mut limits = vec![];
    for name in [&first, &second] {
        for side in ["min", "max"] {
            limits.push(_number(get(bbox, &format!("{name}_{side}"))));
        }
    }
    if limits.iter().any(|x| x.is_none()) {
        return Ok(None);
    }
    let l: Vec<f64> = limits.into_iter().map(|x| x.unwrap()).collect();
    Ok(Some(pmax(
        pmax((l[0] - centre.0).abs(), (l[1] - centre.0).abs()),
        pmax((l[2] - centre.1).abs(), (l[3] - centre.1).abs()),
    )))
}

/// `(axis, centre (u, v), radius, low, high)` of a boss.
pub type Boss = (String, (f64, f64), f64, f64, f64);

// py: backend/app/services/milling_face_gaps.py::_boss @ 46895a1f9d5a
pub fn _boss(face: &Value) -> ScResult<Option<Boss>> {
    let axis = call_cardinal(get(face, "axis"));
    let geometry = or(get(face, "analytic_geometry"), &NONE);
    let origin = get(geometry, "axis_origin_mm");
    let radius = _number(get(geometry, "radius_mm"));
    let bbox = or(get(face, "bbox"), &NONE);
    let (axis, radius) = match (axis, radius) {
        (Some(axis), Some(radius))
            if py_eq(get(face, "type"), &json!("cylinder"))
                && py_eq(get(face, "material_side"), &json!("external"))
                && radius != 0.0
                && is_list(origin)
                && as_list(origin).len() == 3 =>
        {
            (axis, radius)
        }
        _ => return Ok(None),
    };
    let low = _number(get(bbox, &format!("{axis}_min")));
    let high = _number(get(bbox, &format!("{axis}_max")));
    let (low, high) = match (low, high) {
        (Some(low), Some(high)) if high - low > TOLERANCE_MM => (low, high),
        _ => return Ok(None),
    };
    let (first, second) = call_transverse(&axis)?;
    let o = as_list(origin);
    let centre = (py_float(&o[axis_index(&first)?])?, py_float(&o[axis_index(&second)?])?);
    // Reject partial outer cylindrical arcs (e.g. a curved cover rim like PT-012492 battery_cover,
    // ~62°-111° of an R24 circle whose axis lies outside the cover). A cylindrical boss milled
    // round its axis ("Mill round the ØD mm boss from its end") must wrap at least a full half-
    // turn (>= 175° to allow 180° seam-split boss halves) and contain its axis in its bbox.
    if let Some(span_deg) = _number(get(face, "angular_span_deg")) {
        if span_deg < 175.0 {
            return Ok(None);
        }
    }
    if let Some(area) = _number(get(face, "area")).filter(|&a| a > 0.0) {
        let min_boss_area = 175.0_f64.to_radians() * radius * (high - low) * 0.90;
        if area < min_boss_area {
            return Ok(None);
        }
    }
    if let (Some(u_min), Some(u_max), Some(v_min), Some(v_max)) = (
        _number(get(bbox, &format!("{first}_min"))),
        _number(get(bbox, &format!("{first}_max"))),
        _number(get(bbox, &format!("{second}_min"))),
        _number(get(bbox, &format!("{second}_max"))),
    ) {
        if centre.0 < u_min - TOLERANCE_MM
            || centre.0 > u_max + TOLERANCE_MM
            || centre.1 < v_min - TOLERANCE_MM
            || centre.1 > v_max + TOLERANCE_MM
        {
            return Ok(None);
        }
    }
    Ok(Some((
        axis.clone(),
        centre,
        radius,
        low,
        high,
    )))
}

fn dim(dims: &IndexMap<String, f64>, key: &str) -> ScResult<f64> {
    dims.get(key).cloned().ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

fn extent_name(axis: &str) -> ScResult<&'static str> {
    match axis {
        "x" => Ok("length"),
        "y" => Ok("width"),
        "z" => Ok("height"),
        _ => Err(ScError::key_error(py_repr(&json!(axis)))),
    }
}

// py: backend/app/services/milling_face_gaps.py::boss_steps @ fc01da33a7df
pub fn boss_steps(
    part: &Value,
    gaps: &[String],
    stock: &Value,
    dims: &IndexMap<String, f64>,
    cutters: Option<&[Value]>,
    material: &Value,
) -> ScResult<Vec<Value>> {
    let faces = faces_by_id(part);
    let end_mills: Vec<Value> = cutters
        .unwrap_or(&[])
        .iter()
        .filter(|cutter| {
            py_eq(get(cutter, "category"), &json!("end_mill")) && _number(get(cutter, "diameter_mm")).unwrap_or(0.0) > 0.0
        })
        .cloned()
        .collect();
    let mut operations = vec![];
    let mut taken: Vec<String> = vec![];
    let empty = json!({});
    for face_id in gaps {
        let found = _boss(faces.get(face_id).cloned().unwrap_or(&empty))?;
        let (axis, centre, radius, low, high) = match found {
            Some(found) if !taken.contains(face_id) && !end_mills.is_empty() => found,
            _ => continue,
        };
        let extent = extent_name(&axis)?;
        let allowance = pmax(
            (_number(get(stock, extent)).map(|v| if v != 0.0 { v } else { 0.0 }).unwrap_or(0.0)
                - (dim(dims, &format!("{axis}_max"))? - dim(dims, &format!("{axis}_min"))?))
                / 2.0,
            0.0,
        );
        for sign in [1i64, -1] {
            let (far, near) = if sign > 0 { (low, high) } else { (high, low) };
            let end = if sign > 0 { dim(dims, &format!("{axis}_max"))? } else { dim(dims, &format!("{axis}_min"))? };
            let mut alone = true;
            for (other_id, other) in faces.iter() {
                if other_id == face_id {
                    continue;
                }
                let bbox = or(get(other, "bbox"), &NONE);
                let top = _number(get(bbox, &if sign > 0 { format!("{axis}_max") } else { format!("{axis}_min") }));
                match top {
                    Some(top) if (top - far) * sign as f64 > TOLERANCE_MM => {}
                    _ => continue,
                }
                let reach = _transverse_extent(other, &axis, centre)?;
                if reach.map_or(true, |r| r > radius + TOLERANCE_MM) {
                    alone = false;
                    break;
                }
            }
            if !alone {
                continue;
            }
            let depth = (end - far).abs() + allowance;
            let fitting: Vec<Value> = end_mills.iter().filter(|mill| call_fits(mill, depth, depth)).cloned().collect();
            let tool = if fitting.is_empty() { None } else { call_best_cutter(&fitting, material, depth)? };
            let tool = match tool {
                Some(tool) => tool,
                None => continue,
            };
            let selector = format!("{}{}", if sign > 0 { ">" } else { "<" }, axis.to_uppercase());
            let mut ends: Vec<String> = vec![];
            for other_id in gaps {
                if other_id == face_id {
                    continue;
                }
                let other = faces.get(other_id).cloned().unwrap_or(&empty);
                let first_char: String = text(get(other, "outward_side")).chars().take(1).collect();
                if py_eq(get(other, "type"), &json!("plane"))
                    && py_eq(get(other, "axis"), &json!(axis))
                    && first_char == if sign > 0 { "+" } else { "-" }
                    && (_number(get(other, "coordinate")).map(|c| if c != 0.0 { c } else { f64::INFINITY }).unwrap_or(f64::INFINITY)
                        - near)
                        .abs()
                        <= TOLERANCE_MM
                    && _transverse_extent(other, &axis, centre)?
                        .map(|e| if e != 0.0 { e } else { f64::INFINITY })
                        .unwrap_or(f64::INFINITY)
                        <= radius + TOLERANCE_MM
                {
                    ends.push(other_id.clone());
                }
            }
            taken.push(face_id.clone());
            taken.extend(ends.iter().cloned());
            if allowance > TOLERANCE_MM && (near - end).abs() <= TOLERANCE_MM {
                ends = vec![];
            }
            let (first, second) = call_transverse(&axis)?;
            let sides = 4 * crate::milling_math_program::resolution(radius)?;
            let mut section = vec![];
            for index in 0..sides {
                let angle = 2.0 * std::f64::consts::PI * index as f64 / sides as f64;
                section.push(json!([
                    num_f(py_round(centre.0 + radius * angle.cos(), 4)),
                    num_f(py_round(centre.1 + radius * angle.sin(), 4)),
                ]));
            }
            let length = high - low;
            let mut centre_map = JsonMap::new();
            centre_map.insert(first, num_f(centre.0));
            centre_map.insert(second, num_f(centre.1));
            let mut params = json!({
                "face_selector": selector, "depth": num_f(py_round(depth, 4)), "max_depth": num_f(py_round(depth, 4)),
                "length": num_f(py_round(length, 4)),
                "volume_mm3": num_f(py_round(std::f64::consts::PI * (radius * radius) * length, 3)),
                "outline_mm": num_f(py_round(2.0 * std::f64::consts::PI * radius, 4)),
                "turned_radius": num_f(py_round(radius * 2f64.sqrt(), 4)),
                "approach": "end", "axis": axis, "centre": centre_map,
                "span": [num_f(py_round(low, 4)), num_f(py_round(high, 4))], "section": section,
                "tool": call_hole_tool(&tool),
            });
            params[GAP_STEP] = json!(true);
            let mut feature_ids = vec![json!(face_id)];
            feature_ids.extend(ends.iter().map(|e| json!(e)));
            operations.push(plan_operation(
                &format!("op45_boss-{face_id}"),
                45,
                "turned_profile",
                &format!("Mill round the Ø{} mm boss from its end", sc_py::py_format("g", 2.0 * radius)?),
                "Cut round the boss with the side of the end mill along its axis, from the end of the part down to the floor of the boss; the end mill faces the end of the boss.",
                "exact",
                feature_ids,
                params,
                "ready",
                "formula",
                "boss_profile_formula",
            ));
            break;
        }
    }
    Ok(operations)
}

// py: backend/app/services/milling_face_gaps.py::end_steps @ fd8b25edffd4
pub fn end_steps(
    part: &Value,
    gaps: &[String],
    stock: &Value,
    dims: &IndexMap<String, f64>,
    setups: &IndexSet<String>,
) -> ScResult<Vec<Value>> {
    let faces = faces_by_id(part);
    let mut groups: IndexMap<String, Vec<(String, f64)>> = IndexMap::new();
    let empty = json!({});
    for face_id in gaps {
        let face = faces.get(face_id).cloned().unwrap_or(&empty);
        let side = text(get(face, "outward_side"));
        let coordinate = _number(get(face, "coordinate"));
        let axis: String = side.chars().skip(1).collect::<String>().to_lowercase();
        let first: String = side.chars().take(1).collect();
        let coordinate = match coordinate {
            Some(c)
                if py_eq(get(face, "type"), &json!("plane"))
                    && call_square(face)
                    && (first == "+" || first == "-")
                    && matches!(axis.as_str(), "x" | "y" | "z") =>
            {
                c
            }
            _ => continue,
        };
        let selector = format!("{}{}", if first == "+" { ">" } else { "<" }, axis.to_uppercase());
        let end = if first == "+" { dim(dims, &format!("{axis}_max"))? } else { dim(dims, &format!("{axis}_min"))? };
        if setups.contains(&selector) && (coordinate - end).abs() <= TOLERANCE_MM {
            groups.entry(selector).or_default().push((face_id.clone(), coordinate));
        }
    }
    let datums = if is_dict(get(stock, "datums")) { get(stock, "datums").clone() } else { json!({}) };
    let mut operations = vec![];
    let mut keys: Vec<String> = groups.keys().cloned().collect();
    keys.sort();
    for selector in keys {
        let items = &groups[&selector];
        let axis = selector[1..2].to_lowercase();
        let sign: i64 = if selector.starts_with('>') { 1 } else { -1 };
        let end = if sign > 0 { dim(dims, &format!("{axis}_max"))? } else { dim(dims, &format!("{axis}_min"))? };
        let coords = items.iter().map(|(_, c)| *c);
        let target_coord = if sign > 0 {
            py_min_by_key(coords, |c| PyFloat(*c)).unwrap()
        } else {
            py_max_by_key(coords, |c| PyFloat(*c)).unwrap()
        };
        let key = format!("{axis}_{}", if sign > 0 { "max" } else { "min" });
        if faces.values().any(|other| {
            _number(get(or(get(other, "bbox"), &NONE), &key))
                .map_or(false, |other_end| sign as f64 * (other_end - target_coord) > 0.005)
        }) {
            continue;
        }
        let extent = extent_name(&axis)?;
        let mut allowance = (_number(get(stock, extent)).map(|v| if v != 0.0 { v } else { 0.0 }).unwrap_or(0.0)
            - (dim(dims, &format!("{axis}_max"))? - dim(dims, &format!("{axis}_min"))?))
            / 2.0;
        if axis == "z" && truthy(&datums) {
            let z_cleanup =
                _number(get(&datums, if sign > 0 { "top_cleanup_depth_mm" } else { "bottom_cleanup_depth_mm" }));
            if let Some(z) = z_cleanup {
                allowance = z;
            }
        }
        if allowance <= TOLERANCE_MM {
            continue;
        }
        let center = match dims.get(&format!("{axis}_center")) {
            Some(c) if c.is_finite() => *c,
            _ => (dim(dims, &format!("{axis}_min"))? + dim(dims, &format!("{axis}_max"))?) / 2.0,
        };
        let target_plane = py_round(sign as f64 * (end - center), 4);
        let mut feature_ids: Vec<String> = items.iter().map(|(id, _)| id.clone()).collect();
        feature_ids.sort();
        let mut params = json!({
            "depth": num_f(py_round(allowance, 4)), "face_selector": selector,
            "target_plane_mm": num_f(target_plane),
        });
        params[GAP_STEP] = json!(true);
        operations.push(plan_operation(
            &format!("op11_face_end_{}_{}", if selector.starts_with('>') { "max" } else { "min" }, axis),
            11,
            "face_mill",
            "Face the end of the part",
            "Face the stock allowance off the end of the part on this setup.",
            "exact",
            feature_ids.into_iter().map(Value::String).collect(),
            params,
            "ready",
            "approximate",
            "stock_allowance",
        ));
    }
    Ok(operations)
}

/// The shape loader of `surface_steps`: the part shape and its source key, or None.
pub type ShapeLoader<'a> = &'a dyn Fn() -> ScResult<Option<(CqShape, String)>>;

/// Plan 2D side-profiling operations (`operation_type: "turned_profile"`, `approach: "side_profile"`, `gap_step: true`)
/// for gap faces that are 2D-extruded along a cardinal axis (`x`, `y`, or `z`) and open to a side setup (`>AX` / `<AX`)
/// with a fitting flat end mill (e.g. open R5 root fillets `F26`/`F27`, gusset fillets `F4`/`F5`, and 2D-extruded sloped
/// gusset faces `F9`/`F13`/`F14` along `±Y` on `PT-008767`).
///
/// Respects concave internal fillet radius (`diameter_mm / 2 <= radius_mm`) and tool reach (`reach_mm >= required_reach`),
/// so deep tight fillets (like R2 mm × 66 mm) are never falsely accepted.
pub fn side_extruded_steps(
    part: &Value,
    gaps: &[String],
    stock: &Value,
    dims: &IndexMap<String, f64>,
    cutters: Option<&[Value]>,
    material: &Value,
    prefer: &IndexSet<String>,
) -> ScResult<Vec<Value>> {
    let Some(cutters) = cutters else {
        return Ok(vec![]);
    };
    let end_mills: Vec<Value> = cutters
        .iter()
        .filter(|c| {
            is_dict(c)
                && matches!(
                    get_str(c, "category"),
                    Some("end_mill") | Some("roughing_end_mill") | Some("indexable_end_mill") | Some("shoulder_mill")
                )
                && _number(get(c, "diameter_mm")).map_or(false, |d| d > 0.0)
        })
        .cloned()
        .collect();
    if end_mills.is_empty() {
        return Ok(vec![]);
    }

    let faces = faces_by_id(part);
    let all_faces: Vec<Value> = faces.values().map(|f| (*f).clone()).collect();
    let square_planes: Vec<Value> = call_planes(&all_faces).into_iter().filter(|p| call_square(p)).collect();
    let square_plane_refs: Vec<&Value> = square_planes.iter().collect();

    struct SideCandidate {
        face_id: String,
        axis: String,
        selector: String,
        tool: Value,
        tool_key: String,
        depth_mm: f64,
        span_mm: f64,
        outline_mm: f64,
        volume_mm3: f64,
        internal_radius: Option<f64>,
        two_sided: bool,
    }

    let mut picked: Vec<SideCandidate> = Vec::new();
    let mut covered_ids: IndexSet<String> = IndexSet::new();

    for face_id in gaps {
        let Some(&face) = faces.get(face_id) else { continue };
        let ftype = get_str(face, "type").unwrap_or("");
        let (ax, max_diam, internal_radius, outline_est, vol_est, cardinal_shoulder): (
            String,
            Option<f64>,
            Option<f64>,
            f64,
            f64,
            Option<(String, f64, f64)>,
        ) = if ftype == "cylinder" {
                let Some(ax) = call_cardinal(get(face, "axis")) else { continue };
                let r = _number(get(get(face, "analytic_geometry"), "radius_mm"))
                    .or_else(|| _number(get(face, "diameter")).map(|d| d / 2.0))
                    .unwrap_or(0.0);
                if r <= 0.0 {
                    continue;
                }
                let is_internal = get_str(face, "material_side") == Some("internal");
                let span_deg = _number(get(face, "angular_span_deg")).unwrap_or(90.0);
                let arc_len = r * span_deg.to_radians();
                let area = _number(get(face, "area")).unwrap_or(arc_len * 10.0);
                let vol = r * r * (1.0 - std::f64::consts::FRAC_PI_4) * (area / pmax(arc_len, 1.0));
                (
                    ax,
                    if is_internal { Some(2.0 * r) } else { None },
                    if is_internal { Some(r) } else { None },
                    arc_len,
                    vol,
                    None,
                )
            } else if ftype == "plane"
                && call_cardinal(or(get(face, "outward_normal"), get(face, "normal"))).is_none()
            {
                let normal = or(get(face, "outward_normal"), get(face, "normal"));
                let (Some(nx), Some(ny), Some(nz)) = (
                    _number(get(normal, "x")),
                    _number(get(normal, "y")),
                    _number(get(normal, "z")),
                ) else {
                    continue;
                };
                let norm_len = (nx * nx + ny * ny + nz * nz).sqrt();
                if norm_len <= 1e-9 {
                    continue;
                }
                let n = [nx / norm_len, ny / norm_len, nz / norm_len];
                // Extruded sloped plane along cardinal axis `ax`: normal component along `ax` is ~0.
                let ax = if n[1].abs() <= 0.02 {
                    "y".to_string()
                } else if n[0].abs() <= 0.02 {
                    "x".to_string()
                } else if n[2].abs() <= 0.02 {
                    "z".to_string()
                } else {
                    continue;
                };
                let area = _number(get(face, "area")).unwrap_or(0.0);
                let fbox = get(face, "bbox");
                let (Some(a0), Some(a1)) = (
                    _number(get(fbox, &format!("{ax}_min"))),
                    _number(get(fbox, &format!("{ax}_max"))),
                ) else {
                    continue;
                };
                let ax_len = pmax((a1 - a0).abs(), 1.0);
                let profile_len = area / ax_len;
                (ax, None, None, profile_len, area * 2.0, None)
            } else if ftype == "plane" && call_square(face) {
                // Cardinal shoulder plane shadowed along its own normal (e.g. an exterior annular
                // flange shoulder like PT-010098 F10 facing -Z above a narrower neck, shadowed by
                // a wider base flange along -Z, yet 100% open radially for side-milling from >X/<X).
                let Some(p_ax) = get_str(face, "axis").filter(|a| matches!(*a, "x" | "y" | "z")) else {
                    continue;
                };
                let side_str = text(get(face, "outward_side"));
                let p_sign = if side_str.starts_with('+') {
                    1.0_f64
                } else if side_str.starts_with('-') {
                    -1.0_f64
                } else {
                    continue;
                };
                let Some(coord) = _number(get(face, "coordinate")) else {
                    continue;
                };
                let area = _number(get(face, "area")).unwrap_or(0.0);
                if area < 0.5 || call_floor_reach(face, &square_planes)? != "none" {
                    continue;
                }
                let fbox = get(face, "bbox");
                let perp_axes: Vec<&str> = ["x", "y", "z"].into_iter().filter(|a| *a != p_ax).collect();
                let mut best_side_ax: Option<(String, f64, f64)> = None;
                for &cand_ax in &perp_axes {
                    let other_ax = perp_axes.iter().copied().find(|a| *a != cand_ax).unwrap();
                    let (Some(c0), Some(c1), Some(o0), Some(o1)) = (
                        _number(get(fbox, &format!("{cand_ax}_min"))),
                        _number(get(fbox, &format!("{cand_ax}_max"))),
                        _number(get(fbox, &format!("{other_ax}_min"))),
                        _number(get(fbox, &format!("{other_ax}_max"))),
                    ) else {
                        continue;
                    };
                    if (c1 - c0).abs() <= 0.1 || (o1 - o0).abs() <= 0.1 {
                        continue;
                    }
                    // Compute axial clearance along `p_sign` from `coord` to any opposing exterior
                    // face that overlaps the outer rim of `face` on `(cand_ax, other_ax)`.
                    // Smaller interior necks strictly inside `face`'s bbox (like F8 Ø24 inside F10 Ø30)
                    // are contoured around by the side flute and do not block the axial gap.
                    let mut gap_mm = if p_sign > 0.0 {
                        (dim(dims, &format!("{p_ax}_max")).unwrap_or(coord) - coord).abs()
                    } else {
                        (coord - dim(dims, &format!("{p_ax}_min")).unwrap_or(coord)).abs()
                    };
                    for other in &all_faces {
                        if py_str(get(other, "id")) == *face_id {
                            continue;
                        }
                        let ob = get(other, "bbox");
                        let (Some(op0), Some(op1), Some(oc0), Some(oc1), Some(oo0), Some(oo1)) = (
                            _number(get(ob, &format!("{p_ax}_min"))),
                            _number(get(ob, &format!("{p_ax}_max"))),
                            _number(get(ob, &format!("{cand_ax}_min"))),
                            _number(get(ob, &format!("{cand_ax}_max"))),
                            _number(get(ob, &format!("{other_ax}_min"))),
                            _number(get(ob, &format!("{other_ax}_max"))),
                        ) else {
                            continue;
                        };
                        // Must extend to or past the outer rim of `face` (not a smaller coaxial neck).
                        let reaches_rim = oc0 <= c0 + 0.5 || oc1 >= c1 - 0.5 || oo0 <= o0 + 0.5 || oo1 >= o1 - 0.5;
                        let overlaps_footprint = oc1 >= c0 - 0.1 && oc0 <= c1 + 0.1 && oo1 >= o0 - 0.1 && oo0 <= o1 + 0.1;
                        if !reaches_rim || !overlaps_footprint {
                            continue;
                        }
                        let dist = if p_sign > 0.0 {
                            if op0 > coord + 0.5 { Some(op0 - coord) } else { None }
                        } else if op1 < coord - 0.5 {
                            Some(coord - op1)
                        } else {
                            None
                        };
                        if let Some(d) = dist {
                            gap_mm = pmin(gap_mm, d);
                        }
                    }
                    if gap_mm < 1.0 {
                        continue;
                    }
                    // Verify the air side of `face` (`coord + p_sign * probe`) is clear toward `+cand_ax`
                    // or `-cand_ax` at the outer rim on `other_ax`.
                    let probe_p = coord + p_sign * pmin(gap_mm * 0.5, 1.0);
                    let (u_name, v_name) = call_transverse(cand_ax)?;
                    let make_uv = |o_val: f64| -> (f64, f64) {
                        if u_name == other_ax && v_name == p_ax {
                            (o_val, probe_p)
                        } else {
                            (probe_p, o_val)
                        }
                    };
                    let samples = [make_uv((o0 + o1) / 2.0), make_uv(o0 + 0.25), make_uv(o1 - 0.25)];
                    let mid_c = (c0 + c1) / 2.0;
                    let b_pos = crate::milling_setup_plan::path_blocked(&square_plane_refs, cand_ax, 1, mid_c, &samples)?;
                    let b_neg = crate::milling_setup_plan::path_blocked(&square_plane_refs, cand_ax, -1, mid_c, &samples)?;
                    if b_pos && b_neg {
                        continue;
                    }
                    let pos_sel = format!(">{}", cand_ax.to_uppercase());
                    let neg_sel = format!("<{}", cand_ax.to_uppercase());
                    let pref_score = (prefer.contains(&pos_sel) as i32) + (prefer.contains(&neg_sel) as i32);
                    let replace = best_side_ax.as_ref().map_or(true, |(_, prev_score, prev_gap)| {
                        (pref_score as f64) > *prev_score || ((pref_score as f64) == *prev_score && gap_mm > *prev_gap)
                    });
                    if replace {
                        best_side_ax = Some((cand_ax.to_string(), pref_score as f64, gap_mm));
                    }
                }
                let Some((ax, _, gap_mm)) = best_side_ax else {
                    continue;
                };
                let perim = pmax(area.sqrt() * 4.0, 4.0);
                (ax, Some(gap_mm), None, perim, area * 1.0, Some((p_ax.to_string(), coord, p_sign)))
            } else {
                continue;
            };

        let fbox = get(face, "bbox");
        let (Some(ax_min), Some(ax_max)) = (
            _number(get(fbox, &format!("{ax}_min"))),
            _number(get(fbox, &format!("{ax}_max"))),
        ) else {
            continue;
        };
        let (Ok(dim_min), Ok(dim_max)) = (dim(dims, &format!("{ax}_min")), dim(dims, &format!("{ax}_max"))) else {
            continue;
        };
        let span_mm = (ax_max - ax_min).abs();
        if span_mm <= 0.1 {
            continue;
        }
        let (u_name, v_name) = call_transverse(&ax)?;
        let (Some(u0), Some(u1), Some(v0), Some(v1)) = (
            _number(get(fbox, &format!("{u_name}_min"))),
            _number(get(fbox, &format!("{u_name}_max"))),
            _number(get(fbox, &format!("{v_name}_min"))),
            _number(get(fbox, &format!("{v_name}_max"))),
        ) else {
            continue;
        };
        let mut sample_u = (u0 + u1) / 2.0;
        let mut sample_v = (v0 + v1) / 2.0;
        if let Some((ref p_ax, coord, p_sign)) = cardinal_shoulder {
            let probe_p = coord + p_sign * pmin(max_diam.unwrap_or(2.0) * 0.5, 1.0);
            if u_name == *p_ax {
                sample_u = probe_p;
            } else if v_name == *p_ax {
                sample_v = probe_p;
            }
        } else if ftype == "plane" {
            let normal = or(get(face, "outward_normal"), get(face, "normal"));
            sample_u += _number(get(normal, &u_name)).unwrap_or(0.0) * 0.5;
            sample_v += _number(get(normal, &v_name)).unwrap_or(0.0) * 0.5;
        } else if ftype == "cylinder" {
            let center = get(face, "center");
            if let (Some(cu), Some(cv)) = (_number(get(center, &u_name)), _number(get(center, &v_name))) {
                let du = sample_u - cu;
                let dv = sample_v - cv;
                let dist = (du * du + dv * dv).sqrt();
                if get_str(face, "material_side") == Some("internal") {
                    // Air is on the concave side (towards the cylinder center).
                    if dist > 1e-6 {
                        let step = pmin(dist, 0.5);
                        sample_u -= (du / dist) * step;
                        sample_v -= (dv / dist) * step;
                    }
                } else if dist > 1e-6 {
                    // Convex/external cylinder (e.g. gusset crown): air is radially outward from `center`,
                    // beyond the arc boundary (midpoint of a convex arc's bbox lies inside the solid).
                    let r = _number(get(get(face, "analytic_geometry"), "radius_mm"))
                        .or_else(|| _number(get(face, "diameter")).map(|d| d / 2.0))
                        .unwrap_or(dist);
                    let out_r = pmax(r, dist) + 0.5;
                    sample_u = cu + (du / dist) * out_r;
                    sample_v = cv + (dv / dist) * out_r;
                }
            }
        }
        let mid_ax = (ax_min + ax_max) / 2.0;
        let blocked_pos = crate::milling_setup_plan::path_blocked(
            &square_plane_refs,
            &ax,
            1,
            if cardinal_shoulder.is_some() { mid_ax } else { ax_min },
            &[(sample_u, sample_v)],
        )?;
        let blocked_neg = crate::milling_setup_plan::path_blocked(
            &square_plane_refs,
            &ax,
            -1,
            if cardinal_shoulder.is_some() { mid_ax } else { ax_max },
            &[(sample_u, sample_v)],
        )?;
        if blocked_pos && blocked_neg {
            continue;
        }

        let pos_sel = format!(">{}", ax.to_uppercase());
        let neg_sel = format!("<{}", ax.to_uppercase());
        let depth_pos = (dim_max - ax_min).abs();
        let depth_neg = (ax_max - dim_min).abs();

        let pick_mill_for = |need_reach: f64| -> ScResult<Option<Value>> {
            let fitting: Vec<Value> = end_mills
                .iter()
                .filter(|m| {
                    let d = _number(get(m, "diameter_mm")).unwrap_or(0.0);
                    let diam_ok = max_diam.map_or(true, |lim| d <= lim + 1e-6);
                    diam_ok && crate::milling_end_mill_rule::fits(m, 0.0, Some(need_reach), None)
                })
                .cloned()
                .collect();
            if fitting.is_empty() {
                return Ok(None);
            }
            call_best_cutter(&fitting, material, pmax(need_reach, 0.001))
        };

        // For annular/open cardinal shoulders (like PT-010098 F10 around a central neck), prefer
        // two-sided contouring from `>AX` and `<AX` when both sides are open so each setup clears
        // its half around the central neck without colliding across the core.
        if cardinal_shoulder.is_some() && !blocked_pos && !blocked_neg {
            let half_pos = (dim_max - mid_ax).abs();
            let half_neg = (mid_ax - dim_min).abs();
            if let (Some(t_pos), Some(t_neg)) = (pick_mill_for(half_pos)?, pick_mill_for(half_neg)?) {
                let half_span = span_mm / 2.0;
                covered_ids.insert(face_id.clone());
                for (sel, depth, tool) in [(pos_sel, half_pos, t_pos), (neg_sel, half_neg, t_neg)] {
                    let tool_key = format!(
                        "{}:{}",
                        get_str(&tool, "category").unwrap_or("end_mill"),
                        py_round(_number(get(&tool, "diameter_mm")).unwrap_or(0.0), 3)
                    );
                    picked.push(SideCandidate {
                        face_id: face_id.clone(),
                        axis: ax.clone(),
                        selector: sel,
                        tool,
                        tool_key,
                        depth_mm: depth,
                        span_mm: half_span,
                        outline_mm: outline_est,
                        volume_mm3: vol_est / 2.0,
                        internal_radius,
                        two_sided: true,
                    });
                }
                continue;
            }
        }

        // Evaluate single-sided options first (preferring already-planned setups and shallower depth).
        let mut single_options: Vec<(bool, f64, String, Value)> = Vec::new();
        if !blocked_pos {
            if let Some(tool) = pick_mill_for(depth_pos)? {
                single_options.push((!prefer.contains(&pos_sel), depth_pos, pos_sel.clone(), tool));
            }
        }
        if !blocked_neg {
            if let Some(tool) = pick_mill_for(depth_neg)? {
                single_options.push((!prefer.contains(&neg_sel), depth_neg, neg_sel.clone(), tool));
            }
        }
        single_options.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| PyFloat(a.1).cmp(&PyFloat(b.1))));

        if let Some((_, best_depth, best_sel, best_tool)) = single_options.into_iter().next() {
            let tool_key = format!(
                "{}:{}",
                get_str(&best_tool, "category").unwrap_or("end_mill"),
                py_round(_number(get(&best_tool, "diameter_mm")).unwrap_or(0.0), 3)
            );
            covered_ids.insert(face_id.clone());
            picked.push(SideCandidate {
                face_id: face_id.clone(),
                axis: ax,
                selector: best_sel,
                tool: best_tool,
                tool_key,
                depth_mm: best_depth,
                span_mm,
                outline_mm: outline_est,
                volume_mm3: vol_est,
                internal_radius,
                two_sided: false,
            });
            continue;
        }

        // Two-sided open 2D profile (e.g. centered gusset profile `Y ∈ [38, 82]` in `Y ∈ [0, 120]`,
        // reachable to midpoint `60 mm` from both `>Y` and `<Y` when both sides are open).
        if !blocked_pos && !blocked_neg {
            let mid = (ax_min + ax_max) / 2.0;
            let half_pos = (dim_max - mid).abs();
            let half_neg = (mid - dim_min).abs();
            if let (Some(t_pos), Some(t_neg)) = (pick_mill_for(half_pos)?, pick_mill_for(half_neg)?) {
                let half_span = span_mm / 2.0;
                covered_ids.insert(face_id.clone());
                for (sel, depth, tool) in [(pos_sel, half_pos, t_pos), (neg_sel, half_neg, t_neg)] {
                    let tool_key = format!(
                        "{}:{}",
                        get_str(&tool, "category").unwrap_or("end_mill"),
                        py_round(_number(get(&tool, "diameter_mm")).unwrap_or(0.0), 3)
                    );
                    picked.push(SideCandidate {
                        face_id: face_id.clone(),
                        axis: ax.clone(),
                        selector: sel,
                        tool,
                        tool_key,
                        depth_mm: depth,
                        span_mm: half_span,
                        outline_mm: outline_est,
                        volume_mm3: vol_est / 2.0,
                        internal_radius,
                        two_sided: true,
                    });
                }
            }
        }
    }

    if picked.is_empty() {
        return Ok(vec![]);
    }

    // Group by (selector, axis, tool_key) so co-setup side-profiled faces share one clean operation.
    let mut grouped: IndexMap<(String, String, String), Vec<SideCandidate>> = IndexMap::new();
    for item in picked {
        grouped
            .entry((item.selector.clone(), item.axis.clone(), item.tool_key.clone()))
            .or_default()
            .push(item);
    }

    let mut operations = Vec::new();
    for (idx, ((selector, ax, _), items)) in grouped.into_iter().enumerate() {
        let mut feature_ids: Vec<String> = Vec::new();
        let mut max_depth = 0.0_f64;
        let mut max_span = 0.0_f64;
        let mut total_outline = 0.0_f64;
        let mut total_vol = 0.0_f64;
        let mut all_internal_r: Option<f64> = Some(f64::NAN);
        for it in &items {
            if !feature_ids.contains(&it.face_id) {
                feature_ids.push(it.face_id.clone());
            }
            max_depth = pmax(max_depth, it.depth_mm);
            max_span = pmax(max_span, it.span_mm);
            total_outline += it.outline_mm;
            total_vol += it.volume_mm3;
            match (all_internal_r, it.internal_radius) {
                (Some(prev), Some(r)) if prev.is_nan() || (prev - r).abs() <= 0.05 => all_internal_r = Some(r),
                _ => all_internal_r = None,
            }
        }
        feature_ids.sort();
        let chosen_tool = &items[0].tool;
        let label = match all_internal_r {
            Some(r) if !r.is_nan() => {
                let plural = if feature_ids.len() == 1 { "" } else { "s" };
                format!("Profile the R{} mm inside fillet{plural} from the side", sc_py::py_format("g", py_round(r, 2))?)
            }
            _ => "Profile the 2D side surfaces with a flat end mill".to_string(),
        };
        let two_sided_any = items.iter().any(|i| i.two_sided);
        let mut params = json!({
            "gap_step": true,
            "approach": "side_profile",
            "axis": ax,
            "face_selector": selector,
            "depth": num_f(py_round(max_depth, 4)),
            "max_depth": num_f(py_round(max_depth, 4)),
            "length": num_f(py_round(max_span, 4)),
            "outline_mm": num_f(py_round(pmax(total_outline, 1.0), 4)),
            "volume_mm3": num_f(py_round(pmax(total_vol, 1.0), 3)),
            "two_sided": two_sided_any,
            "tool": call_hole_tool(chosen_tool),
            "faces": feature_ids.iter().map(|id| json!({"id": id})).collect::<Vec<_>>(),
        });
        let face_values: IndexMap<String, Value> = faces.iter().map(|(k, v)| (k.clone(), (*v).clone())).collect();
        let regions = surface_regions(&params, &face_values, stock, dims)?;
        params["regions"] = Value::Array(regions);
        operations.push(plan_operation(
            &format!("op56_side_profile_{:02}", idx + 1),
            56,
            "turned_profile",
            &label,
            "Side-mill open 2D-extruded fillets and sloped walls with a flat end mill from the side setup.",
            "exact",
            feature_ids.into_iter().map(Value::String).collect(),
            params,
            "ready",
            "formula",
            "side_profile_formula",
        ));
    }
    Ok(operations)
}

/// Plan bull-nose (`corner_radius_end_mill`) and ball-nose (`ball_end_mill`) floor-to-wall internal
/// fillet and corner-blend operations (`operation_type: "turned_profile"`, `approach: "side_profile"`,
/// `bull_nose_fillet: true`, `gap_step: true`).
///
/// For any unmade internal cylindrical fillet whose axis lies parallel to a floor plane (e.g. a long
/// `R1.2 mm` open step fillet 25–40 mm along its axis yet only 12–15 mm deep from the open face, or
/// an `R2 mm` gusset-to-flange fillet), checks real perpendicular approach access, opposing-wall
/// clearance, exact or multi-pass cusp-swept corner/ball radius (`0.05 < cr <= r + 0.1`), and real
/// tool `reach_mm`.
///
/// Also detects adjacent floor-to-wall corner-blend torus patches (`freeform` / `torus` faces connecting two
/// orthogonal floor fillets around an internal wall-to-wall corner cylinder of radius `R_wall`) and strictly
/// enforces `tool.diameter_mm <= 2 * R_wall` and `tool.reach_mm >= floor_depth` before marking them makeable.
pub fn bull_nose_fillet_steps(
    part: &Value,
    candidate_face_ids: &[String],
    stock: &Value,
    dims: &IndexMap<String, f64>,
    cutters: Option<&[Value]>,
    material: &Value,
    prefer: &IndexSet<String>,
) -> ScResult<Vec<Value>> {
    let Some(cutters) = cutters else {
        return Ok(vec![]);
    };
    let effective_fillet_radius = |c: &Value| -> Option<(f64, bool)> {
        if !is_dict(c) {
            return None;
        }
        let cat = get_str(c, "category").unwrap_or("");
        let d = _number(get(c, "diameter_mm")).unwrap_or(0.0);
        if d <= 0.1 {
            return None;
        }
        if cat == "ball_end_mill" {
            let cr = _number(get(c, "corner_radius_mm"))
                .filter(|v| *v > 0.05)
                .unwrap_or(d / 2.0);
            if cr > 0.05 {
                return Some((cr, true));
            }
            return None;
        }
        let cr = _number(get(c, "corner_radius_mm")).unwrap_or(0.0);
        if (cat == "corner_radius_end_mill" || (cat == "end_mill" && cr > 0.05))
            && cr > 0.05
            && 2.0 * cr < d - 1e-6
        {
            return Some((cr, false));
        }
        None
    };
    let fillet_mills: Vec<(Value, f64, bool)> = cutters
        .iter()
        .filter_map(|c| effective_fillet_radius(c).map(|(cr, is_ball)| (c.clone(), cr, is_ball)))
        .collect();
    if fillet_mills.is_empty() || candidate_face_ids.is_empty() {
        return Ok(vec![]);
    }

    let faces = faces_by_id(part);
    let all_faces: Vec<Value> = faces.values().map(|f| (*f).clone()).collect();
    let square_planes: Vec<Value> = call_planes(&all_faces).into_iter().filter(|p| call_square(p)).collect();
    let square_plane_refs: Vec<&Value> = square_planes.iter().collect();

    let bbox_range = |face: &Value, ax: &str| -> Option<(f64, f64)> {
        let fbox = get(face, "bbox");
        Some((_number(get(fbox, &format!("{ax}_min")))?, _number(get(fbox, &format!("{ax}_max")))?))
    };
    let intervals_touch = |a: (f64, f64), b: (f64, f64), tol: f64| -> bool {
        a.0 <= b.1 + tol && b.0 <= a.1 + tol
    };
    let intervals_overlap_len = |a: (f64, f64), b: (f64, f64)| -> f64 {
        pmin(a.1, b.1) - pmax(a.0, b.0)
    };
    let plane_normal_comp = |plane: &Value, ax: &str| -> f64 {
        let n = or(get(plane, "outward_normal"), get(plane, "normal"));
        _number(get(n, ax)).unwrap_or(0.0)
    };

    #[derive(Clone)]
    struct StraightFillet {
        face_id: String,
        cyl_axis: String,
        app_axis: String,
        app_sign: i32,
        selector: String,
        floor_coord: f64,
        depth_mm: f64,
        clear_width: f64,
        radius_mm: f64,
        span_mm: f64,
        volume_mm3: f64,
    }

    let mut straight_fillets: Vec<StraightFillet> = Vec::new();

    for face_id in candidate_face_ids {
        let Some(&face) = faces.get(face_id) else { continue };
        if get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("internal") {
            continue;
        }
        let Some(ax_cyl) = call_cardinal(get(face, "axis")) else { continue };
        let r = _number(get(get(face, "analytic_geometry"), "radius_mm"))
            .or_else(|| _number(get(face, "diameter")).map(|d| d / 2.0))
            .unwrap_or(0.0);
        if r <= 0.05 {
            continue;
        }
        let Some((cyl_min, cyl_max)) = bbox_range(face, &ax_cyl) else { continue };
        let span_mm = (cyl_max - cyl_min).abs();
        if span_mm <= 0.1 {
            continue;
        }
        let center = get(face, "center");

        let mut best_approach: Option<(bool, f64, StraightFillet)> = None;
        for ax_app in ["x", "y", "z"] {
            if ax_app == ax_cyl.as_str() {
                continue;
            }
            let ax_wall = ["x", "y", "z"]
                .into_iter()
                .find(|&a| a != ax_cyl.as_str() && a != ax_app)
                .unwrap();
            let (Some((f_min_app, f_max_app)), Some((f_min_wall, f_max_wall))) =
                (bbox_range(face, ax_app), bbox_range(face, ax_wall))
            else {
                continue;
            };
            let (Some(c_app), Some(c_wall)) = (_number(get(center, ax_app)), _number(get(center, ax_wall))) else {
                continue;
            };
            // Must be a ~90° fillet arc along `ax_app`, not a 180°/360° bore.
            if (f_max_app - f_min_app).abs() > r * 1.25 + 0.15 {
                continue;
            }
            let mid_app = (f_min_app + f_max_app) / 2.0;
            let app_sign: i32 = if c_app >= f_max_app - 0.15 && c_app > mid_app {
                1
            } else if c_app <= f_min_app + 0.15 && c_app < mid_app {
                -1
            } else {
                continue;
            };
            let floor_coord = if app_sign > 0 { f_min_app } else { f_max_app };
            let (Ok(dim_min_app), Ok(dim_max_app)) = (
                dim(dims, &format!("{ax_app}_min")),
                dim(dims, &format!("{ax_app}_max")),
            ) else {
                continue;
            };
            let entry_coord = if app_sign > 0 { dim_max_app } else { dim_min_app };
            let depth_mm = (entry_coord - floor_coord).abs();
            if depth_mm <= 0.05 {
                continue;
            }

            let mid_wall = (f_min_wall + f_max_wall) / 2.0;
            let wall_sign: f64 = if c_wall > mid_wall { 1.0 } else { -1.0 };
            let wall_coord = if wall_sign > 0.0 { f_min_wall } else { f_max_wall };

            // Require a real flat floor plane tangent to the fillet at `floor_coord`.
            let has_floor = square_planes.iter().any(|p| {
                if plane_normal_comp(p, ax_app) * (app_sign as f64) < 0.98 {
                    return false;
                }
                let (Some((pa0, pa1)), Some((pc0, pc1)), Some((pw0, pw1))) =
                    (bbox_range(p, ax_app), bbox_range(p, &ax_cyl), bbox_range(p, ax_wall))
                else {
                    return false;
                };
                let p_coord = (pa0 + pa1) / 2.0;
                (p_coord - floor_coord).abs() <= 0.2
                    && intervals_touch((pc0, pc1), (cyl_min, cyl_max), 0.5)
                    && intervals_touch((pw0, pw1), (f_min_wall, f_max_wall), 0.5)
            });
            if !has_floor {
                continue;
            }

            // Compute lateral clearance to any opposing wall facing back toward the fillet BEFORE
            // sampling for vertical obstructions so narrow channels (e.g. 4–5 mm wide) clamp their
            // probe point safely inside the open channel instead of stepping into the opposing wall.
            let app_span = (pmin(floor_coord, entry_coord), pmax(floor_coord, entry_coord));
            let mut clear_width = f64::INFINITY;
            for p in &square_planes {
                if plane_normal_comp(p, ax_wall) * (-wall_sign) < 0.98 {
                    continue;
                }
                let (Some((pa0, pa1)), Some((pc0, pc1)), Some((pw0, pw1))) =
                    (bbox_range(p, ax_app), bbox_range(p, &ax_cyl), bbox_range(p, ax_wall))
                else {
                    continue;
                };
                if intervals_overlap_len((pa0, pa1), app_span) <= 0.5
                    || intervals_overlap_len((pc0, pc1), (cyl_min, cyl_max)) <= 0.5
                {
                    continue;
                }
                let w_coord = (pw0 + pw1) / 2.0;
                let dist = (w_coord - wall_coord) * wall_sign;
                if dist > 0.5 && dist < clear_width {
                    clear_width = dist;
                }
            }

            // Check unobstructed straight-down approach along `(ax_app, app_sign)` both directly above
            // the fillet arc and in the open air beside the fillet (clamped to `clear_width / 2.0`).
            let (u_name, v_name) = call_transverse(ax_app)?;
            let sample_cyl = (cyl_min + cyl_max) / 2.0;
            let sample_offset = pmin(r + 0.5, clear_width / 2.0);
            let mut sample_pts: Vec<(f64, f64)> = Vec::with_capacity(2);
            let push_sample = |pts: &mut Vec<(f64, f64)>, wall_pos: f64| {
                let su = if u_name == ax_cyl { sample_cyl } else { wall_pos };
                let sv = if v_name == ax_cyl { sample_cyl } else { wall_pos };
                pts.push((su, sv));
            };
            push_sample(&mut sample_pts, wall_coord + wall_sign * sample_offset);
            let arc_offset = pmin(r * 0.5, clear_width / 2.0);
            if arc_offset > 0.1 && (arc_offset - sample_offset).abs() > 0.05 {
                push_sample(&mut sample_pts, wall_coord + wall_sign * arc_offset);
            }
            let blocked = crate::milling_setup_plan::path_blocked(
                &square_plane_refs,
                ax_app,
                app_sign as i64,
                floor_coord + (app_sign as f64) * 0.1,
                &sample_pts,
            )?;
            if blocked {
                continue;
            }

            let selector = format!("{}{}", if app_sign > 0 { ">" } else { "<" }, ax_app.to_uppercase());
            // Check whether ANY bull-nose or ball-nose cutter matches this radius (`0.05 < cr <= r + 0.1`),
            // opposing-wall clearance (`d <= clear_width + 0.05`), and real flute/reach (`fits`).
            let any_tool = fillet_mills.iter().any(|(m, cr, _)| {
                let d = _number(get(m, "diameter_mm")).unwrap_or(0.0);
                *cr > 0.05
                    && *cr <= r + 0.1
                    && d <= clear_width + 0.05
                    && crate::milling_end_mill_rule::fits(m, 0.0, Some(depth_mm), None)
            });
            if !any_tool {
                continue;
            }

            let vol = r * r * (1.0 - std::f64::consts::FRAC_PI_4) * span_mm;
            let cand = StraightFillet {
                face_id: face_id.clone(),
                cyl_axis: ax_cyl.clone(),
                app_axis: ax_app.to_string(),
                app_sign,
                selector: selector.clone(),
                floor_coord,
                depth_mm,
                clear_width,
                radius_mm: r,
                span_mm,
                volume_mm3: vol,
            };
            let not_pref = !prefer.contains(&selector);
            let better = match &best_approach {
                None => true,
                Some((prev_np, prev_d, _)) => (not_pref, PyFloat(depth_mm)) < (*prev_np, PyFloat(*prev_d)),
            };
            if better {
                best_approach = Some((not_pref, depth_mm, cand));
            }
        }

        if let Some((_, _, cand)) = best_approach {
            straight_fillets.push(cand);
        }
    }

    if straight_fillets.is_empty() {
        return Ok(vec![]);
    }

    // Group straight fillets by (selector, floor_coord_rounded, radius_rounded).
    #[derive(Clone, Hash, PartialEq, Eq)]
    struct GroupKey {
        selector: String,
        app_axis: String,
        app_sign: i32,
        floor_tenths: i64,
        radius_hundredths: i64,
    }

    let mut groups: IndexMap<GroupKey, Vec<StraightFillet>> = IndexMap::new();
    for sf in straight_fillets {
        let key = GroupKey {
            selector: sf.selector.clone(),
            app_axis: sf.app_axis.clone(),
            app_sign: sf.app_sign,
            floor_tenths: (sf.floor_coord * 10.0).round() as i64,
            radius_hundredths: (sf.radius_mm * 100.0).round() as i64,
        };
        groups.entry(key).or_default().push(sf);
    }

    struct CornerBlend {
        face_id: String,
        wall_radius_mm: f64,
        arc_len_mm: f64,
        volume_mm3: f64,
    }

    // Detect corner-blend torus patches (`freeform` / `torus`) attached to each fillet group.
    let mut corner_blends: IndexMap<GroupKey, Vec<CornerBlend>> = IndexMap::new();
    let mut claimed_blends: IndexSet<String> = IndexSet::new();

    for face_id in candidate_face_ids {
        if claimed_blends.contains(face_id) {
            continue;
        }
        let Some(&face) = faces.get(face_id) else { continue };
        let ftype = get_str(face, "type").unwrap_or("");
        if !matches!(ftype, "freeform" | "torus" | "bspline" | "spline") {
            continue;
        }
        for (gkey, fillets) in &groups {
            let ax_app = gkey.app_axis.as_str();
            let app_sign = gkey.app_sign;
            let floor_coord = fillets[0].floor_coord;
            let r_fillet = fillets[0].radius_mm;

            let Some((b_min_app, b_max_app)) = bbox_range(face, ax_app) else { continue };
            let b_floor = if app_sign > 0 { b_min_app } else { b_max_app };
            if (b_floor - floor_coord).abs() > 0.2 || ((b_max_app - b_min_app).abs() - r_fillet).abs() > 0.25 {
                continue;
            }
            let (u_name, v_name) = call_transverse(ax_app)?;
            let (Some((bu0, bu1)), Some((bv0, bv1))) = (bbox_range(face, &u_name), bbox_range(face, &v_name)) else {
                continue;
            };
            // Must touch at least two orthogonal straight fillets in this group.
            let mut touched_axes: IndexSet<&str> = IndexSet::new();
            for sf in fillets {
                let Some(&sf_face) = faces.get(&sf.face_id) else { continue };
                let (Some(sa), Some(su), Some(sv)) = (
                    bbox_range(sf_face, ax_app),
                    bbox_range(sf_face, &u_name),
                    bbox_range(sf_face, &v_name),
                ) else {
                    continue;
                };
                if intervals_touch((b_min_app, b_max_app), sa, 0.2)
                    && intervals_touch((bu0, bu1), su, 0.2)
                    && intervals_touch((bv0, bv1), sv, 0.2)
                {
                    touched_axes.insert(sf.cyl_axis.as_str());
                }
            }
            if touched_axes.len() < 2 {
                continue;
            }
            // Find the internal wall-to-wall corner cylinder (axis == ax_app) meeting this blend.
            let blend_top = floor_coord + (app_sign as f64) * r_fillet;
            let mut wall_radius: Option<f64> = None;
            for other in &all_faces {
                if get_str(other, "type") != Some("cylinder") || get_str(other, "material_side") != Some("internal") {
                    continue;
                }
                if call_cardinal(get(other, "axis")).as_deref() != Some(ax_app) {
                    continue;
                }
                let rw = _number(get(get(other, "analytic_geometry"), "radius_mm"))
                    .or_else(|| _number(get(other, "diameter")).map(|d| d / 2.0))
                    .unwrap_or(0.0);
                if rw < r_fillet - 0.05 {
                    continue;
                }
                let (Some((wa0, wa1)), Some((wu0, wu1)), Some((wv0, wv1))) =
                    (bbox_range(other, ax_app), bbox_range(other, &u_name), bbox_range(other, &v_name))
                else {
                    continue;
                };
                let w_end = if app_sign > 0 { wa0 } else { wa1 };
                if (w_end - blend_top).abs() <= 0.25
                    && intervals_touch((bu0, bu1), (wu0, wu1), 0.2)
                    && intervals_touch((bv0, bv1), (wv0, wv1), 0.2)
                    && ((bu1 - bu0).abs() - rw).abs() <= 0.35
                    && ((bv1 - bv0).abs() - rw).abs() <= 0.35
                {
                    wall_radius = Some(match wall_radius {
                        Some(prev) => pmin(prev, rw),
                        None => rw,
                    });
                }
            }
            if let Some(rw) = wall_radius {
                let arc_len = std::f64::consts::FRAC_PI_2 * rw;
                let vol = r_fillet * r_fillet * (1.0 - std::f64::consts::FRAC_PI_4) * arc_len;
                corner_blends.entry(gkey.clone()).or_default().push(CornerBlend {
                    face_id: face_id.clone(),
                    wall_radius_mm: rw,
                    arc_len_mm: arc_len,
                    volume_mm3: vol,
                });
                claimed_blends.insert(face_id.clone());
                break;
            }
        }
    }

    let face_values: IndexMap<String, Value> = faces.iter().map(|(k, v)| (k.clone(), (*v).clone())).collect();
    let mut operations: Vec<Value> = Vec::new();
    let mut op_counter: usize = 0;

    let choose_from_tier = |tier: Vec<Value>, depth_mm: f64| -> ScResult<Option<Value>> {
        if tier.is_empty() {
            return Ok(None);
        }
        if let Some(best) = call_best_cutter(&tier, material, pmax(depth_mm, 0.001))? {
            return Ok(Some(best));
        }
        // Fallback: prefer owned, then largest rigid diameter that fits.
        let mut sorted = tier;
        sorted.sort_by(|a, b| {
            let ao = get_str(a, "source") == Some("catalogue");
            let bo = get_str(b, "source") == Some("catalogue");
            let ad = _number(get(a, "diameter_mm")).unwrap_or(0.0);
            let bd = _number(get(b, "diameter_mm")).unwrap_or(0.0);
            ao.cmp(&bo).then_with(|| PyFloat(bd).cmp(&PyFloat(ad)))
        });
        Ok(sorted.into_iter().next())
    };

    // 4-tier fillet cutter selection:
    // 1. Exact bull-nose (`|cr - r| <= 0.1`) — single-pass rigid form cut.
    // 2. Exact ball-nose (`|d/2 - r| <= 0.1`) — single-pass exact radius cut.
    // 3. Multi-pass bull-nose (`0.05 < cr < r - 0.1`) — largest available `cr <= r` tier first
    //    (fewest cusp passes, e.g. Ø6/Ø8/Ø10 R1.0 for R1.2 open steps, Ø4 R0.5 long for 5 mm channels).
    // 4. Multi-pass ball-nose (`0.05 < d/2 < r - 0.1`) — largest available `d` tier first
    //    (e.g. Ø2 4D/6D long-neck ball nose for ultra-narrow channels or non-ferrous material groups).
    let pick_fillet_cutter = |r_fillet: f64, depth_mm: f64, max_diam: f64| -> ScResult<Option<(Value, f64, bool)>> {
        let fitting: Vec<&(Value, f64, bool)> = fillet_mills
            .iter()
            .filter(|(m, cr, _)| {
                let d = _number(get(m, "diameter_mm")).unwrap_or(0.0);
                *cr > 0.05
                    && *cr <= r_fillet + 0.1
                    && d <= max_diam + 0.05
                    && crate::milling_end_mill_rule::fits(m, 0.0, Some(depth_mm), None)
            })
            .collect();
        if fitting.is_empty() {
            return Ok(None);
        }
        // Tier 1: Exact bull-nose match.
        let exact_bull: Vec<Value> = fitting
            .iter()
            .filter(|(_, cr, is_ball)| !*is_ball && (*cr - r_fillet).abs() <= 0.1)
            .map(|(m, _, _)| m.clone())
            .collect();
        if let Some(best) = choose_from_tier(exact_bull, depth_mm)? {
            let cr = effective_fillet_radius(&best).map(|(c, _)| c).unwrap_or(r_fillet);
            return Ok(Some((best, cr, false)));
        }
        // Tier 2: Exact ball-nose match.
        let exact_ball: Vec<Value> = fitting
            .iter()
            .filter(|(_, cr, is_ball)| *is_ball && (*cr - r_fillet).abs() <= 0.1)
            .map(|(m, _, _)| m.clone())
            .collect();
        if let Some(best) = choose_from_tier(exact_ball, depth_mm)? {
            let cr = effective_fillet_radius(&best).map(|(c, _)| c).unwrap_or(r_fillet);
            return Ok(Some((best, cr, true)));
        }
        // Tier 3: Multi-pass bull-nose (prefer largest `cr <= r` tier first).
        let multi_bull: Vec<&(Value, f64, bool)> = fitting
            .iter()
            .copied()
            .filter(|(_, _, is_ball)| !*is_ball)
            .collect();
        if !multi_bull.is_empty() {
            let max_cr = multi_bull.iter().map(|(_, cr, _)| *cr).fold(0.0_f64, pmax);
            let best_cr_tier: Vec<Value> = multi_bull
                .iter()
                .filter(|(_, cr, _)| (max_cr - *cr).abs() <= 0.01)
                .map(|(m, _, _)| m.clone())
                .collect();
            if let Some(best) = choose_from_tier(best_cr_tier, depth_mm)? {
                let cr = effective_fillet_radius(&best).map(|(c, _)| c).unwrap_or(max_cr);
                return Ok(Some((best, cr, false)));
            }
        }
        // Tier 4: Multi-pass ball-nose (prefer largest `cr = d/2 <= r` tier first).
        let multi_ball: Vec<&(Value, f64, bool)> = fitting
            .iter()
            .copied()
            .filter(|(_, _, is_ball)| *is_ball)
            .collect();
        if !multi_ball.is_empty() {
            let max_cr = multi_ball.iter().map(|(_, cr, _)| *cr).fold(0.0_f64, pmax);
            let best_cr_tier: Vec<Value> = multi_ball
                .iter()
                .filter(|(_, cr, _)| (max_cr - *cr).abs() <= 0.01)
                .map(|(m, _, _)| m.clone())
                .collect();
            if let Some(best) = choose_from_tier(best_cr_tier, depth_mm)? {
                let cr = effective_fillet_radius(&best).map(|(c, _)| c).unwrap_or(max_cr);
                return Ok(Some((best, cr, true)));
            }
        }
        Ok(None)
    };

    // Cusp-height pass count over a 90° concave fillet arc of radius `r_fillet` swept by a cutter
    // of corner/ball radius `cr` (target cusp `h_cusp <= 0.01 mm`: `h ≈ r*(r - cr)/(8*cr) * dtheta^2`).
    let fillet_pass_count = |r_fillet: f64, cr: f64| -> i64 {
        if cr >= r_fillet - 0.1 || cr <= 1e-6 {
            return 1;
        }
        let h_cusp = 0.01_f64;
        let dr = (r_fillet - cr).max(1e-6);
        let d_theta = (8.0 * h_cusp * cr / (r_fillet * dr)).sqrt();
        if d_theta <= 1e-6 {
            return 64;
        }
        ((std::f64::consts::FRAC_PI_2 / d_theta).ceil() as i64).clamp(2, 64)
    };

    let build_fillet_op = |op_counter: usize,
                           gkey: &GroupKey,
                           r_fillet: f64,
                           r_txt: &str,
                           max_depth: f64,
                           feature_ids: Vec<String>,
                           total_outline: f64,
                           total_vol: f64,
                           tool: &Value,
                           tool_cr: f64,
                           is_ball: bool|
     -> ScResult<Value> {
        let tool_d = _number(get(tool, "diameter_mm")).unwrap_or(0.0);
        let d_txt = sc_py::py_format("g", py_round(tool_d, 2))?;
        let cr_txt = sc_py::py_format("g", py_round(tool_cr, 2))?;
        let plural = if feature_ids.len() == 1 { "" } else { "s" };
        let n_passes = fillet_pass_count(r_fillet, tool_cr);
        let scaled_outline = total_outline * (n_passes as f64);
        let label = if is_ball {
            format!("Cut the R{r_txt} mm floor fillet{plural} with the Ø{d_txt} mm ball end mill")
        } else {
            format!("Cut the R{r_txt} mm floor fillet{plural} with the Ø{d_txt} mm R{cr_txt} mm corner-radius end mill")
        };
        let description = if n_passes > 1 {
            if is_ball {
                format!(
                    "Multi-pass cusp-controlled ({n_passes} passes) floor-to-wall internal fillet sweep with a ball end mill."
                )
            } else {
                format!(
                    "Multi-pass cusp-controlled ({n_passes} passes) floor-to-wall internal fillet sweep with a corner-radius (bull-nose) end mill."
                )
            }
        } else if is_ball {
            "Sweep the floor-to-wall internal fillet with a matching ball end mill.".to_string()
        } else {
            "Sweep the floor-to-wall internal fillet with a matching corner-radius (bull-nose) end mill.".to_string()
        };
        let mut params = json!({
            "gap_step": true,
            "approach": "side_profile",
            "bull_nose_fillet": true,
            "axis": gkey.app_axis,
            "face_selector": gkey.selector,
            "depth": num_f(py_round(max_depth, 4)),
            "max_depth": num_f(py_round(max_depth, 4)),
            "length": num_f(py_round(r_fillet, 4)),
            "corner_radius_mm": num_f(py_round(r_fillet, 4)),
            "tool_corner_radius_mm": num_f(py_round(tool_cr, 4)),
            "fillet_passes": n_passes,
            "outline_mm": num_f(py_round(pmax(scaled_outline, 1.0), 4)),
            "volume_mm3": num_f(py_round(pmax(total_vol, 1.0), 3)),
            "tool": call_hole_tool(tool),
            "faces": feature_ids.iter().map(|id| json!({"id": id})).collect::<Vec<_>>(),
        });
        let regions = surface_regions(&params, &face_values, stock, dims)?;
        params["regions"] = Value::Array(regions);
        Ok(plan_operation(
            &format!("op57_bull_nose_fillet_{:02}", op_counter),
            57,
            "turned_profile",
            &label,
            &description,
            "exact",
            feature_ids.into_iter().map(Value::String).collect(),
            params,
            "ready",
            "formula",
            "bull_nose_fillet_formula",
        ))
    };

    for (gkey, fillets) in groups {
        let r_fillet = fillets[0].radius_mm;
        let max_depth = fillets.iter().map(|f| f.depth_mm).fold(0.0_f64, pmax);
        let min_clear = fillets.iter().map(|f| f.clear_width).fold(f64::INFINITY, pmin);
        let blends = corner_blends.get(&gkey).map(Vec::as_slice).unwrap_or(&[]);

        let min_wall_r = blends.iter().map(|b| b.wall_radius_mm).fold(f64::INFINITY, pmin);
        let combined_max_d = if blends.is_empty() {
            min_clear
        } else {
            pmin(min_clear, 2.0 * min_wall_r)
        };

        let r_txt = sc_py::py_format("g", py_round(r_fillet, 2))?;

        // First try a single bull-nose/ball-nose that cuts BOTH the straight fillets and any attached corner blends.
        if let Some((tool, tool_cr, is_ball)) = pick_fillet_cutter(r_fillet, max_depth, combined_max_d)? {
            op_counter += 1;
            let mut feature_ids: Vec<String> = fillets.iter().map(|f| f.face_id.clone()).collect();
            let mut total_outline: f64 = fillets.iter().map(|f| f.span_mm).sum();
            let mut total_vol: f64 = fillets.iter().map(|f| f.volume_mm3).sum();
            for b in blends {
                feature_ids.push(b.face_id.clone());
                total_outline += b.arc_len_mm;
                total_vol += b.volume_mm3;
            }
            feature_ids.sort();
            feature_ids.dedup();
            operations.push(build_fillet_op(
                op_counter,
                &gkey,
                r_fillet,
                &r_txt,
                max_depth,
                feature_ids,
                total_outline,
                total_vol,
                &tool,
                tool_cr,
                is_ball,
            )?);
            continue;
        }

        // Otherwise, cut the straight fillets if a wider bull-nose/ball-nose reaches them, and emit an honest
        // unavailable corner-blend op explaining the exact diameter & reach constraint.
        if let Some((tool, tool_cr, is_ball)) = pick_fillet_cutter(r_fillet, max_depth, min_clear)? {
            op_counter += 1;
            let mut feature_ids: Vec<String> = fillets.iter().map(|f| f.face_id.clone()).collect();
            feature_ids.sort();
            feature_ids.dedup();
            let total_outline: f64 = fillets.iter().map(|f| f.span_mm).sum();
            let total_vol: f64 = fillets.iter().map(|f| f.volume_mm3).sum();
            operations.push(build_fillet_op(
                op_counter,
                &gkey,
                r_fillet,
                &r_txt,
                max_depth,
                feature_ids,
                total_outline,
                total_vol,
                &tool,
                tool_cr,
                is_ball,
            )?);
        }

        if !blends.is_empty() {
            op_counter += 1;
            let mut blend_ids: Vec<String> = blends.iter().map(|b| b.face_id.clone()).collect();
            blend_ids.sort();
            blend_ids.dedup();
            let rw_txt = sc_py::py_format("g", py_round(min_wall_r, 2))?;
            let max_d_txt = sc_py::py_format("g", py_round(2.0 * min_wall_r, 2))?;
            let depth_txt = sc_py::py_format("g", py_round(max_depth, 1))?;
            let reason = format!(
                "The R{r_txt} mm floor fillet inside the R{rw_txt} mm corner is {depth_txt} mm deep. No Ø{max_d_txt} mm or smaller R{r_txt} mm corner-radius end mill that we have or can buy reaches {depth_txt} mm."
            );
            let mut params = json!({
                "gap_step": true,
                "approach": "side_profile",
                "bull_nose_fillet": true,
                "axis": gkey.app_axis,
                "face_selector": gkey.selector,
                "depth": num_f(py_round(max_depth, 4)),
                "max_depth": num_f(py_round(max_depth, 4)),
                "length": num_f(py_round(r_fillet, 4)),
                "corner_radius_mm": num_f(py_round(r_fillet, 4)),
                "faces": blend_ids.iter().map(|id| json!({"id": id})).collect::<Vec<_>>(),
            });
            let regions = surface_regions(&params, &face_values, stock, dims)?;
            params["regions"] = Value::Array(regions);
            let mut op = plan_operation(
                &format!("op57_bull_nose_corner_{:02}", op_counter),
                57,
                "turned_profile",
                &format!("Cut the R{r_txt} mm corner blend inside the R{rw_txt} mm corner"),
                &reason,
                "exact",
                blend_ids.into_iter().map(Value::String).collect(),
                params,
                "unavailable",
                "formula",
                "bull_nose_fillet_formula",
            );
            op["coverage_note"] = json!(reason);
            operations.push(op);
        }
    }

    Ok(operations)
}

// py: backend/app/services/milling_face_gaps.py::surface_steps @ 4001a61b3d24
/// ``cutters_context``: `getattr(cutters, "context", None)` of the Python cutter list.
pub fn surface_steps(
    part: &Value,
    gaps: &[String],
    cutters: Option<&[Value]>,
    cutters_context: Option<&Value>,
    shape_loader: ShapeLoader,
    rotation: Option<&Value>,
    material: &Value,
    prefer: &IndexSet<String>,
) -> ScResult<Vec<Value>> {
    use crate::milling_surface_finish::{
        _holder_radius, _shank_radius, ball_cutters, face_plan, finish_operations, surface_facts_with_shanks,
    };
    // Flat cardinal planes (e.g. vertical wall F11 on PT-008767) are NEVER 3D ball-end-mill surfaces.
    let faces: Vec<Value> = items_if_list(get(part, "faces"))
        .iter()
        .filter(|face| {
            is_dict(face)
                && gaps.contains(&py_str(get(face, "id")))
                && !(py_eq(get(face, "type"), &json!("plane"))
                    && call_cardinal(or(get(face, "outward_normal"), get(face, "normal"))).is_some())
        })
        .cloned()
        .collect();
    let balls = ball_cutters(cutters);
    if faces.is_empty() || balls.is_empty() {
        return Ok(vec![]);
    }
    let (shape, source) = match shape_loader()? {
        Some(found) => found,
        None => return Ok(vec![]),
    };
    let mut radii: Vec<f64> = vec![];
    for cutter in &balls {
        let radius = py_float(get(cutter, "diameter_mm"))? / 2.0;
        if !radii.contains(&radius) {
            radii.push(radius);
        }
    }
    radii.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
    let mut holders: Vec<(f64, f64)> = vec![];
    let mut shanks: Vec<(f64, f64)> = vec![];
    for radius in &radii {
        let mut mine = vec![];
        for cutter in &balls {
            if py_float(get(cutter, "diameter_mm"))? / 2.0 == *radius {
                mine.push(cutter.clone());
            }
        }
        holders.push((*radius, _holder_radius(&mine, *radius)));
        shanks.push((*radius, _shank_radius(&mine, *radius)));
    }
    let facts = surface_facts_with_shanks(&shape, &faces, &holders, Some(&shanks), rotation, Some(&source), None)?;
    let facts = &facts.faces;
    let mut chosen = Default::default();
    let mut plans: IndexMap<String, Value> = IndexMap::new();
    for (face_id, item) in facts.iter() {
        if !item.turned && !item.wall_to_floor_fillet {
            plans.insert(face_id.clone(), face_plan(item, &balls, material, Some(&mut chosen), cutters_context, Some(prefer))?);
        }
    }
    let mut assignments = JsonMap::new();
    for (face_id, plan) in plans.iter() {
        // `list(plan.get("alternatives") or [])`: the setup selectors, the keys of the alternatives dict (a list
        // gives its items).
        let alternatives = get(plan, "alternatives");
        let options: Vec<Value> = match alternatives {
            Value::Object(map) => map.keys().map(|key| json!(key)).collect(),
            other => as_list(other).to_vec(),
        };
        if !options.is_empty() {
            let pick = options.iter().find(|item| is_str(item) && prefer.contains(&py_str(item))).unwrap_or(&options[0]);
            assignments.insert(format!("surface:{face_id}"), pick.clone());
        }
    }
    let mut operations = finish_operations(&plans, facts, &Value::Object(assignments), Some(GAP_SURFACE_NAME))?;
    for operation in operations.iter_mut() {
        operation["params"][GAP_STEP] = json!(true);
    }
    Ok(operations)
}

// py: backend/app/services/milling_face_gaps.py::gap_operations @ 50e4a4fba7bc
pub fn gap_operations(
    part: &Value,
    gaps: &[String],
    stock: &Value,
    dims: &IndexMap<String, f64>,
    cutters: Option<&[Value]>,
    cutters_context: Option<&Value>,
    shape_loader: ShapeLoader,
    rotation: Option<&Value>,
    material: &Value,
    setups: Option<&[String]>,
) -> ScResult<Vec<Value>> {
    if gaps.is_empty() {
        return Ok(vec![]);
    }
    let bosses = boss_steps(part, gaps, stock, dims, cutters, material)?;
    let mut made: IndexSet<String> = IndexSet::new();
    for operation in &bosses {
        for face in as_list(get(operation, "feature_ids")) {
            made.insert(py_str(face));
        }
    }
    let mut prefer: IndexSet<String> = setups.unwrap_or(&[]).iter().cloned().collect();
    for operation in &bosses {
        prefer.insert(py_str(get(get(operation, "params"), "face_selector")));
    }
    let open: Vec<String> = gaps.iter().filter(|face| !made.contains(*face)).cloned().collect();
    let ends = end_steps(part, &open, stock, dims, &prefer)?;
    for operation in &ends {
        for face in as_list(get(operation, "feature_ids")) {
            made.insert(py_str(face));
        }
    }
    let open_side: Vec<String> = gaps.iter().filter(|face| !made.contains(*face)).cloned().collect();
    let side_profiles = if open_side.is_empty() {
        vec![]
    } else {
        side_extruded_steps(part, &open_side, stock, dims, cutters, material, &prefer)?
    };
    for operation in &side_profiles {
        for face in as_list(get(operation, "feature_ids")) {
            made.insert(py_str(face));
        }
        prefer.insert(py_str(get(get(operation, "params"), "face_selector")));
    }
    let rest: Vec<String> = gaps.iter().filter(|face| !made.contains(*face)).cloned().collect();
    let mut surfaces = if rest.is_empty() {
        vec![]
    } else {
        surface_steps(part, &rest, cutters, cutters_context, shape_loader, rotation, material, &prefer)?
    };
    let faces = faces_by_id(part);
    let face_values: IndexMap<String, Value> = faces.iter().map(|(k, v)| (k.clone(), (*v).clone())).collect();
    for operation in surfaces.iter_mut() {
        if py_eq(get(operation, "status"), &json!("ready")) {
            let regions = surface_regions(get(operation, "params"), &face_values, stock, dims)?;
            operation["params"]["regions"] = Value::Array(regions);
        }
    }
    let mut out = bosses;
    out.extend(ends);
    out.extend(side_profiles);
    out.extend(surfaces);
    Ok(out)
}

// py: backend/app/services/milling_face_gaps.py::surface_regions @ 478613b065de
pub fn surface_regions(
    params: &Value,
    faces: &IndexMap<String, Value>,
    stock: &Value,
    dims: &IndexMap<String, f64>,
) -> ScResult<Vec<Value>> {
    let selector = text(get(params, "face_selector"));
    let head: String = selector.chars().take(1).collect();
    let axis: String = selector.chars().skip(1).collect::<String>().to_lowercase();
    if !(head == ">" || head == "<") || !matches!(axis.as_str(), "x" | "y" | "z") {
        return Ok(vec![]);
    }
    let mut origin: IndexMap<String, f64> = IndexMap::new();
    for key in ["x", "y", "z"] {
        origin.insert(key.into(), dim(dims, &format!("{key}_center"))?);
    }
    let sizes: IndexMap<&str, Option<f64>> = [
        ("x", _number(get(stock, "length"))),
        ("y", _number(get(stock, "width"))),
        ("z", _number(get(stock, "height"))),
    ]
    .into_iter()
    .collect();
    if !sizes.values().all(|s| s.map_or(false, |v| v != 0.0)) {
        return Ok(vec![]);
    }
    let size = |k: &str| sizes[k].unwrap();
    let (first, second) = match axis.as_str() {
        "z" => ("x", "y"),
        "x" => ("y", "z"),
        _ => ("x", "z"),
    };
    let (half_u, half_v) = (size(first) / 2.0, size(second) / 2.0);
    let mut top = if head == ">" { origin[&axis] + size(&axis) / 2.0 } else { origin[&axis] - size(&axis) / 2.0 };
    let datums = if is_dict(get(stock, "datums")) { get(stock, "datums").clone() } else { json!({}) };
    if axis == "z" && py_eq(get(&datums, "stock_frame"), &json!("part_centered_mm")) {
        let face = _number(get(&datums, if head == ">" { "stock_top_mm" } else { "stock_bottom_mm" }));
        if let Some(face) = face {
            top = origin["z"] + face;
        }
    }
    let grow = _number(get(params, "ball_radius_mm")).map(|g| if g != 0.0 { g } else { 0.0 }).unwrap_or(0.0);
    let mut regions = vec![];
    for item in items_if_list(get(params, "faces")) {
        let bbox = if is_dict(item) {
            faces.get(&py_str(get(item, "id"))).map(|face| get(face, "bbox")).unwrap_or(&NONE)
        } else {
            &NONE
        };
        let mut values: IndexMap<String, Option<f64>> = IndexMap::new();
        for name in ["x", "y", "z"] {
            for side in ["min", "max"] {
                let key = format!("{name}_{side}");
                values.insert(key.clone(), _number(get(bbox, &key)));
            }
        }
        if values.values().any(|v| v.is_none()) {
            return Ok(vec![]);
        }
        let v = |k: &str| values[k].unwrap();
        let low_point: IndexMap<String, f64> =
            ["x", "y", "z"].iter().map(|k| (k.to_string(), v(&format!("{k}_min")))).collect();
        let high_point: IndexMap<String, f64> =
            ["x", "y", "z"].iter().map(|k| (k.to_string(), v(&format!("{k}_max")))).collect();
        let low = call_face_coordinates(&low_point, &selector, &origin)?;
        let high = call_face_coordinates(&high_point, &selector, &origin)?;
        let deepest = if head == ">" { v(&format!("{axis}_min")) } else { v(&format!("{axis}_max")) };
        regions.push(json!({
            "face": py_str(get(item, "id")),
            "box": [
                num_f(py_round(pmax(low.0 - grow, -half_u), 3)), num_f(py_round(pmin(high.0 + grow, half_u), 3)),
                num_f(py_round(pmax(low.1 - grow, -half_v), 3)), num_f(py_round(pmin(high.1 + grow, half_v), 3)),
            ],
            "depth_mm": num_f(py_round(pmin(pmax((top - deepest).abs(), 0.0), size(&axis)), 3)),
        }));
    }
    Ok(regions)
}

#[cfg(test)]
mod pt008767_side_profile_and_surface_tests {
    use super::*;

    #[test]
    fn side_extruded_steps_routes_open_2d_fillets_and_gusset_while_rejecting_deep_r2() {
        let part = json!({
            "bounding_box": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 0.0, "z_max": 90.0},
            "faces": [
                {
                    "id": "F26", "type": "cylinder", "material_side": "internal", "diameter": 10.0,
                    "analytic_geometry": {"radius_mm": 5.0}, "angular_span_deg": 90.0, "area": 298.0,
                    "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "center": {"x": 20.0, "y": 19.0, "z": 20.0},
                    "bbox": {"x_min": 15.0, "x_max": 20.0, "y_min": 0.0, "y_max": 38.0, "z_min": 15.0, "z_max": 20.0}
                },
                {
                    "id": "F4", "type": "cylinder", "material_side": "internal", "diameter": 10.0,
                    "analytic_geometry": {"radius_mm": 5.0}, "angular_span_deg": 90.0, "area": 345.0,
                    "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "center": {"x": 20.0, "y": 60.0, "z": 86.4},
                    "bbox": {"x_min": 15.0, "x_max": 20.0, "y_min": 38.0, "y_max": 82.0, "z_min": 81.8, "z_max": 86.4}
                },
                {
                    "id": "F9", "type": "plane", "area": 3200.0,
                    "normal": {"x": 0.3616, "y": 0.0, "z": 0.9323},
                    "bbox": {"x_min": 19.0, "x_max": 95.0, "y_min": 40.0, "y_max": 80.0, "z_min": 55.0, "z_max": 82.0}
                },
                {
                    "id": "F14", "type": "cylinder", "material_side": "external", "diameter": 30.0,
                    "analytic_geometry": {"radius_mm": 15.0}, "angular_span_deg": 40.0, "area": 420.0,
                    "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "center": {"x": 92.0, "y": 60.0, "z": 51.0},
                    "bbox": {"x_min": 92.0, "x_max": 107.0, "y_min": 40.0, "y_max": 80.0, "z_min": 51.0, "z_max": 66.0}
                },
                {
                    "id": "F1", "type": "cylinder", "material_side": "internal", "diameter": 4.0,
                    "analytic_geometry": {"radius_mm": 2.0}, "angular_span_deg": 90.0, "area": 208.0,
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 17.0, "y": 38.0, "z": 53.0},
                    "bbox": {"x_min": 15.0, "x_max": 17.0, "y_min": 38.0, "y_max": 40.0, "z_min": 20.0, "z_max": 86.4}
                },
                {
                    "id": "F11", "type": "plane", "axis": "x", "coordinate": 15.0, "outward_side": "+X",
                    "normal": {"x": 1.0, "y": 0.0, "z": 0.0}, "area": 4964.0,
                    "bbox": {"x_min": 15.0, "x_max": 15.0, "y_min": 0.0, "y_max": 120.0, "z_min": 20.0, "z_max": 90.0}
                }
            ]
        });
        let stock = json!({"length": 144.0, "width": 124.0, "height": 94.0});
        let dims: IndexMap<String, f64> = [
            ("x_min", 0.0), ("x_max", 140.0), ("x_center", 70.0),
            ("y_min", 0.0), ("y_max", 120.0), ("y_center", 60.0),
            ("z_min", 0.0), ("z_max", 90.0), ("z_center", 45.0),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v))
        .collect();
        let cutters = vec![
            json!({"id": "em-4", "category": "end_mill", "diameter_mm": 4.0, "flute_mm": 12.0, "reach_mm": 25.0, "source": "owned"}),
            json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 47.0, "source": "owned"}),
            json!({"id": "em-10-long", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 60.0, "source": "catalogue"}),
            json!({"id": "em-20", "category": "end_mill", "diameter_mm": 20.0, "flute_mm": 45.0, "reach_mm": 80.0, "source": "catalogue"}),
            json!({"id": "bm-6", "category": "ball_end_mill", "diameter_mm": 6.0, "flute_mm": 12.0, "reach_mm": 25.0, "source": "owned"}),
        ];
        let material = json!({"machinability": 1.0});
        let gaps: Vec<String> = ["F26", "F4", "F9", "F14", "F1", "F11"].iter().map(|s| s.to_string()).collect();

        let steps = side_extruded_steps(&part, &gaps, &stock, &dims, Some(cutters.as_slice()), &material, &IndexSet::new()).unwrap();
        let covered: IndexSet<String> = steps
            .iter()
            .flat_map(|s| as_list(get(s, "feature_ids")).into_iter().map(py_str))
            .collect();

        assert!(covered.contains("F26"), "open R5 fillet F26 should be side-profiled: {covered:?}");
        assert!(covered.contains("F4"), "two-sided R5 gusset fillet F4 should be side-profiled: {covered:?}");
        assert!(covered.contains("F9"), "2D sloped gusset plane F9 should be side-profiled: {covered:?}");
        assert!(covered.contains("F14"), "convex R15 gusset crown F14 should be side-profiled: {covered:?}");
        assert!(!covered.contains("F1"), "deep R2 vertical fillet F1 must NOT be accepted: {covered:?}");
        assert!(!covered.contains("F11"), "cardinal flat wall F11 must NOT be side-profiled: {covered:?}");

        // And surface_steps must NEVER dump cardinal flat wall F11 into 3D ball-end-mill surfacing
        let no_shape = || Ok(None);
        let surf = surface_steps(
            &part,
            &["F11".to_string()],
            Some(cutters.as_slice()),
            None,
            &no_shape,
            None,
            &material,
            &IndexSet::new(),
        )
        .unwrap();
        assert!(surf.is_empty(), "flat cardinal wall F11 must never enter 3D surface_steps: {surf:?}");
    }

    #[test]
    fn bull_nose_fillet_steps_cuts_floor_fillets_and_enforces_wall_corner_clearance() {
        // PT-008775 geometry (gusset wall F12 at X=80, 40 mm deep from >X):
        // - F1: R2 mm floor fillet along Y (70 mm long), X in [80, 82], Z in [15, 17]
        // - F3: R2 mm floor fillet along Z (120 mm long), X in [80, 82], Y in [15, 17]
        // - F2: R2 mm corner-blend torus meeting F1, F3, and R5 wall corner F24 at X in [80, 82], Y/Z in [15, 20]
        // - F24: R5 mm internal wall corner along X, X in [82, 120], Y/Z in [15, 20]
        let part = json!({
            "faces": [
                {
                    "id": "F12", "type": "plane", "axis": "x", "coordinate": 80.0, "outward_side": "+X",
                    "normal": {"x": 1.0, "y": 0.0, "z": 0.0}, "area": 6697.6,
                    "bbox": {"x_min": 80.0, "x_max": 80.0, "y_min": 17.0, "y_max": 90.0, "z_min": 17.0, "z_max": 140.0}
                },
                {
                    "id": "F1", "type": "cylinder", "material_side": "internal",
                    "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "diameter": 4.0,
                    "center": {"x": 82.0, "y": 20.0, "z": 17.0}, "angular_span_deg": 90.0, "area": 219.9,
                    "analytic_geometry": {"radius_mm": 2.0},
                    "bbox": {"x_min": 80.0, "x_max": 82.0, "y_min": 20.0, "y_max": 90.0, "z_min": 15.0, "z_max": 17.0}
                },
                {
                    "id": "F3", "type": "cylinder", "material_side": "internal",
                    "axis": {"x": 0.0, "y": 0.0, "z": -1.0}, "diameter": 4.0,
                    "center": {"x": 82.0, "y": 17.0, "z": 140.0}, "angular_span_deg": 90.0, "area": 377.0,
                    "analytic_geometry": {"radius_mm": 2.0},
                    "bbox": {"x_min": 80.0, "x_max": 82.0, "y_min": 15.0, "y_max": 17.0, "z_min": 20.0, "z_max": 140.0}
                },
                {
                    "id": "F2", "type": "freeform", "area": 21.1,
                    "bbox": {"x_min": 80.0, "x_max": 82.0, "y_min": 15.0, "y_max": 20.0, "z_min": 15.0, "z_max": 20.0}
                },
                {
                    "id": "F24", "type": "cylinder", "material_side": "internal",
                    "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "diameter": 10.0,
                    "center": {"x": 82.0, "y": 20.0, "z": 20.0}, "angular_span_deg": 90.0, "area": 298.5,
                    "analytic_geometry": {"radius_mm": 5.0},
                    "bbox": {"x_min": 82.0, "x_max": 120.0, "y_min": 15.0, "y_max": 20.0, "z_min": 15.0, "z_max": 20.0}
                }
            ]
        });
        let stock = json!({"length": 124.0, "width": 94.0, "height": 144.0});
        let dims: IndexMap<String, f64> = [
            ("x_min", 0.0), ("x_max", 120.0), ("x_center", 60.0),
            ("y_min", 0.0), ("y_max", 90.0), ("y_center", 45.0),
            ("z_min", 0.0), ("z_max", 140.0), ("z_center", 70.0),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v))
        .collect();
        let material = json!({"machinability": 0.6});
        let candidates = vec!["F1".to_string(), "F2".to_string(), "F3".to_string()];
        let prefer: IndexSet<String> = [">X".to_string()].into_iter().collect();

        // Case 1: Only Ø16 R2 (reach 40) + Ø10 R2 (reach 25) -> F1 & F3 are ready with Ø16 R2,
        // while F2 is honestly unavailable because Ø16 > 2*R5 and Ø10 only reaches 25 mm < 40 mm.
        let standard_cutters = vec![
            json!({"id": "bn-10-r2", "category": "corner_radius_end_mill", "diameter_mm": 10.0, "corner_radius_mm": 2.0, "flute_mm": 25.0, "reach_mm": 25.0, "source": "catalogue"}),
            json!({"id": "bn-16-r2", "category": "corner_radius_end_mill", "diameter_mm": 16.0, "corner_radius_mm": 2.0, "flute_mm": 40.0, "reach_mm": 40.0, "source": "catalogue"}),
        ];
        let steps_std = bull_nose_fillet_steps(
            &part, &candidates, &stock, &dims, Some(&standard_cutters), &material, &prefer,
        )
        .unwrap();
        assert_eq!(steps_std.len(), 2, "expected 1 ready straight fillet op + 1 unavailable corner op: {steps_std:?}");
        assert_eq!(steps_std[0]["status"], json!("ready"));
        assert_eq!(steps_std[0]["feature_ids"], json!(["F1", "F3"]));
        assert_eq!(steps_std[0]["params"]["tool"]["diameter_mm"], json!(16.0));
        assert_eq!(steps_std[0]["params"]["tool"]["corner_radius_mm"], json!(2.0));
        assert_eq!(steps_std[1]["status"], json!("unavailable"));
        assert_eq!(steps_std[1]["feature_ids"], json!(["F2"]));
        assert!(py_str(&steps_std[1]["coverage_note"]).contains("Ø10 mm or smaller R2 mm"));

        // Case 2: With Ø10 R2 long (reach 40 mm) -> ONE ready op cuts all 3 faces F1, F2, F3 cleanly!
        let long_cutters = vec![
            json!({"id": "bn-10-r2-long", "category": "corner_radius_end_mill", "diameter_mm": 10.0, "corner_radius_mm": 2.0, "flute_mm": 40.0, "reach_mm": 40.0, "source": "catalogue"}),
            json!({"id": "bn-16-r2", "category": "corner_radius_end_mill", "diameter_mm": 16.0, "corner_radius_mm": 2.0, "flute_mm": 40.0, "reach_mm": 40.0, "source": "catalogue"}),
        ];
        let steps_long = bull_nose_fillet_steps(
            &part, &candidates, &stock, &dims, Some(&long_cutters), &material, &prefer,
        )
        .unwrap();
        assert_eq!(steps_long.len(), 1, "expected 1 unified ready op for F1, F2, F3: {steps_long:?}");
        assert_eq!(steps_long[0]["status"], json!("ready"));
        assert_eq!(steps_long[0]["feature_ids"], json!(["F1", "F2", "F3"]));
        assert_eq!(steps_long[0]["params"]["tool"]["diameter_mm"], json!(10.0));
        assert_eq!(steps_long[0]["params"]["tool"]["corner_radius_mm"], json!(2.0));
        assert_eq!(steps_long[0]["params"]["face_selector"], json!(">X"));
    }

    #[test]
    fn boss_rejects_partial_outer_arc_cover_rim_and_keeps_full_and_seam_split_bosses() {
        // PT-012492 battery_cover: 39.6 x 24.7 x 10.4 mm cover with curved R24 (Ø48) outer rim
        // spanning ~62° whose cylinder axis lies at (0, 0) outside the cover's Y bbox [20.5, 24.0].
        let cover_arc = json!({
            "id": "F1",
            "type": "cylinder",
            "axis": "z",
            "material_side": "external",
            "angular_span_deg": 62.0,
            "area": 24.0 * 62.0_f64.to_radians() * 10.4,
            "analytic_geometry": {"radius_mm": 24.0, "axis_origin_mm": [0.0, 0.0, 0.0]},
            "bbox": {"x_min": -12.35, "x_max": 12.35, "y_min": 20.5, "y_max": 24.0, "z_min": 0.0, "z_max": 10.4},
        });
        assert!(
            _boss(&cover_arc).unwrap().is_none(),
            "partial outer cover arc must not be planned as a 360° Ø48 mm boss"
        );

        // Full 360° protruding cylindrical boss: axis (0, 0) centered in bbox, span 360°.
        let full_boss = json!({
            "id": "F2",
            "type": "cylinder",
            "axis": "x",
            "material_side": "external",
            "angular_span_deg": 360.0,
            "area": 2.0 * std::f64::consts::PI * 7.0 * 10.0,
            "analytic_geometry": {"radius_mm": 7.0, "axis_origin_mm": [55.0, 0.0, 10.0]},
            "bbox": {"x_min": 50.0, "x_max": 60.0, "y_min": -7.0, "y_max": 7.0, "z_min": 3.0, "z_max": 17.0},
        });
        assert!(_boss(&full_boss).unwrap().is_some());

        // Seam-split 180° half-boss: axis lies on bbox boundary, span 180°.
        let seam_half_boss = json!({
            "id": "F3",
            "type": "cylinder",
            "axis": "z",
            "material_side": "external",
            "angular_span_deg": 180.0,
            "area": std::f64::consts::PI * 8.0 * 12.0,
            "analytic_geometry": {"radius_mm": 8.0, "axis_origin_mm": [0.0, 0.0, 0.0]},
            "bbox": {"x_min": -8.0, "x_max": 8.0, "y_min": 0.0, "y_max": 8.0, "z_min": 0.0, "z_max": 12.0},
        });
        assert!(_boss(&seam_half_boss).unwrap().is_some());
    }
}
