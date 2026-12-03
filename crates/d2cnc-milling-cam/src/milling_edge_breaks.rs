//! 1:1 Rust port of `backend/app/services/milling_edge_breaks.py` (485 lines, 24 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! A plan operation is its `MachiningPlanOperation.to_dict()` dict.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const TOLERANCE_MM: f64 = 0.05;
pub const RADIUS_TOLERANCE_MM: f64 = 0.01;
pub const CHAMFER_NORMAL_TOLERANCE: f64 = 0.02;
pub const CHAMFER_ANGLE_DEG: f64 = 90.0;
pub const ROUND: &str = "round";
pub const CHAMFER: &str = "chamfer";
pub const OPERATION_TYPE: &str = "edge_break";
pub const STEPPED_PATH: &str = "stepped";
pub const CHAMFER_TIP_CLEARANCE_MM: f64 = 0.5;

/// `SELECTORS[side]`
fn selector(side: &str) -> Option<&'static str> {
    match side {
        "top" => Some(">Z"),
        "bottom" => Some("<Z"),
        _ => None,
    }
}

/// `face_check.ACROSS`.
fn across() -> f64 {
    crate::face_check::ACROSS()
}

// The calls into modules whose ports have no signature yet (pending-calls-w1.md).
fn call_vector(value: &Value) -> Option<(f64, f64, f64)> {
    crate::face_check::_vector(value).map(|v| (v[0], v[1], v[2]))
}
fn call_step_sorter_for_node(geometry: &Value, node_id: &str) -> ScResult<Value> {
    Ok(crate::step_sorter_parts::step_sorter_for_node(geometry, node_id, None).cloned().unwrap_or(Value::Null))
}
fn call_best_cutter(fitting: &[Value], material: &Value, depth: f64, prefer_largest: bool) -> ScResult<Option<Value>> {
    crate::milling_catalogue::best_cutter(fitting, material.as_str(), depth, None, prefer_largest, 1.0, None)
}
fn call_hole_tool(cutter: &Value) -> ScResult<Value> {
    Ok(crate::milling_hole_methods::_tool(cutter))
}

type FBox = IndexMap<String, f64>;

fn bx(b: &FBox, key: &str) -> f64 {
    b[key]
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


fn text(value: &Value) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        String::new()
    }
}

fn mapping<'a>(value: &'a Value, empty: &'a Value) -> &'a Value {
    if is_dict(value) {
        value
    } else {
        empty
    }
}

fn g(x: f64) -> String {
    sc_py::py_format("g", x).unwrap_or_else(|_| py_float_repr(x))
}

// py: backend/app/services/milling_edge_breaks.py::_number @ 53ec0bf2d114
pub fn _number(value: &Value) -> Option<f64> {
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    match py_float(value) {
        Ok(number) if number.is_finite() => Some(number),
        _ => None,
    }
}

// py: backend/app/services/milling_edge_breaks.py::_box @ 9f5c4e939437
pub fn _box(face: &Value) -> Option<FBox> {
    let empty = json!({});
    let b = mapping(get(face, "bbox"), &empty);
    let mut values = IndexMap::new();
    for axis in ["x", "y", "z"] {
        for side in ["min", "max"] {
            let key = format!("{axis}_{side}");
            values.insert(key.clone(), _number(get(b, &key))?);
        }
    }
    Some(values)
}

// py: backend/app/services/milling_edge_breaks.py::_limits @ 3bf537608103
pub fn _limits(part: &Value) -> Option<(f64, f64)> {
    let empty = json!({});
    let b = mapping(get(part, "bounding_box"), &empty);
    let (low, high) = (_number(get(b, "z_min"))?, _number(get(b, "z_max"))?);
    if high > low {
        Some((low, high))
    } else {
        None
    }
}

// py: backend/app/services/milling_edge_breaks.py::_side @ 69f81d3c3336
pub fn _side(b: &FBox, low: f64, high: f64) -> Option<&'static str> {
    let top = (bx(b, "z_max") - high).abs() <= TOLERANCE_MM;
    let bottom = (bx(b, "z_min") - low).abs() <= TOLERANCE_MM;
    if top && !bottom {
        Some("top")
    } else if bottom && !top {
        Some("bottom")
    } else {
        None
    }
}

// py: backend/app/services/milling_edge_breaks.py::_round @ f3b6f9f23b96
pub fn _round(face: &Value, low: f64, high: f64) -> ScResult<Option<(&'static str, f64, f64)>> {
    if !py_eq(get(face, "type"), &json!("cylinder")) || !py_eq(get(face, "material_side"), &json!("external")) {
        return Ok(None);
    }
    let axis = call_vector(get(face, "axis"));
    let b = _box(face);
    let empty = json!({});
    let analytic = mapping(get(face, "analytic_geometry"), &empty);
    let radius = match _number(get(analytic, "radius_mm")) {
        Some(r) if r != 0.0 => r,
        _ => _number(get(face, "diameter")).map(|d| if d != 0.0 { d } else { 0.0 }).unwrap_or(0.0) / 2.0,
    };
    let span = _number(get(face, "angular_span_deg"));
    let (axis, b) = match (axis, b) {
        (Some(axis), Some(b))
            if axis.2.abs() <= across() && radius > 0.0 && !span.map_or(false, |s| s != 0.0 && s > 90.5) =>
        {
            (axis, b)
        }
        _ => return Ok(None),
    };
    if (bx(&b, "z_max") - bx(&b, "z_min") - radius).abs() > TOLERANCE_MM {
        return Ok(None);
    }
    let side = _side(&b, low, high);
    let origin = get(analytic, "axis_origin_mm");
    let centre = if is_list(origin) && as_list(origin).len() == 3 {
        _number(&as_list(origin)[2])
    } else {
        _number(get(or(get(face, "center"), &NONE), "z"))
    };
    let (side, centre) = match (side, centre) {
        (Some(s), Some(c)) => (s, c),
        _ => return Ok(None),
    };
    if (centre - if side == "top" { high - radius } else { low + radius }).abs() > TOLERANCE_MM {
        return Ok(None);
    }
    let axial = get(analytic, "axial_range_mm");
    let length = if is_list(axial) && as_list(axial).len() == 2 {
        (py_float(&as_list(axial)[1])? - py_float(&as_list(axial)[0])?).abs()
    } else {
        _number(get(face, "length")).map(|l| if l != 0.0 { l } else { 0.0 }).unwrap_or(0.0)
    };
    Ok(Some((side, radius, length)))
}

// py: backend/app/services/milling_edge_breaks.py::_chamfer @ 88c4c66ee92a
pub fn _chamfer(face: &Value, low: f64, high: f64) -> Option<(&'static str, f64, f64)> {
    if !py_eq(get(face, "type"), &json!("plane")) {
        return None;
    }
    let normal = call_vector(or(get(face, "outward_normal"), get(face, "normal")));
    let b = _box(face);
    let (normal, b) = match (normal, b) {
        (Some(n), Some(b)) if (n.2.abs() - 45f64.to_radians().cos()).abs() <= CHAMFER_NORMAL_TOLERANCE => (n, b),
        _ => return None,
    };
    let height = bx(&b, "z_max") - bx(&b, "z_min");
    let side = if normal.2 > 0.0 { "top" } else { "bottom" };
    let touches = if side == "top" {
        (bx(&b, "z_max") - high).abs() <= TOLERANCE_MM
    } else {
        (bx(&b, "z_min") - low).abs() <= TOLERANCE_MM
    };
    if height <= 0.0 || height > (high - low) + TOLERANCE_MM || !touches {
        return None;
    }
    let width = height / py_hypot(normal.0, normal.1);
    let area = _number(get(face, "area")).map(|a| if a != 0.0 { a } else { 0.0 }).unwrap_or(0.0);
    Some((side, height, area / width))
}

// py: backend/app/services/milling_edge_breaks.py::_same_chamfer_edge @ 72c6909badca
pub fn _same_chamfer_edge(box_a: &FBox, dir_a: Option<(f64, f64)>, box_b: &FBox, dir_b: Option<(f64, f64)>) -> bool {
    if let (Some(a), Some(b)) = (dir_a, dir_b) {
        if a.0 * b.0 + a.1 * b.1 < 0.95 {
            return false;
        }
    }
    _near(box_a, box_b, TOLERANCE_MM)
}

// py: backend/app/services/milling_edge_breaks.py::_outward @ 3677d7f8722b
pub fn _outward(face: &Value) -> ScResult<Option<(f64, f64)>> {
    let b = match _box(face) {
        Some(b) => b,
        None => return Ok(None),
    };
    let vector: (f64, f64);
    if py_eq(get(face, "type"), &json!("cylinder")) {
        let empty = json!({});
        let analytic = mapping(get(face, "analytic_geometry"), &empty);
        let mut origin: Vec<Value> = as_list(get(analytic, "axis_origin_mm")).to_vec();
        let origin_ok = is_list(get(analytic, "axis_origin_mm")) && origin.len() == 3;
        let axis = call_vector(get(face, "axis"));
        if !origin_ok || axis.is_none() {
            let centre = mapping(get(face, "center"), &empty);
            origin = ["x", "y", "z"].iter().map(|key| _number(get(centre, key)).map(num_f).unwrap_or(Value::Null)).collect();
        }
        let axis = match axis {
            Some(axis) if origin.iter().all(|v| _number(v).is_some()) => axis,
            _ => return Ok(None),
        };
        let middle = [
            (bx(&b, "x_min") + bx(&b, "x_max")) / 2.0 - py_float(&origin[0])?,
            (bx(&b, "y_min") + bx(&b, "y_max")) / 2.0 - py_float(&origin[1])?,
        ];
        let along = middle[0] * axis.0 + middle[1] * axis.1;
        vector = (middle[0] - along * axis.0, middle[1] - along * axis.1);
    } else {
        let normal = match call_vector(or(get(face, "outward_normal"), get(face, "normal"))) {
            Some(n) => n,
            None => return Ok(None),
        };
        vector = (normal.0, normal.1);
    }
    let size = py_hypot(vector.0, vector.1);
    Ok(if size > 1e-9 { Some((vector.0 / size, vector.1 / size)) } else { None })
}

// py: backend/app/services/milling_edge_breaks.py::_reach @ 6eaaf5bfd4d0
pub fn _reach(b: &FBox, direction: (f64, f64)) -> f64 {
    let mut best: Option<f64> = None;
    for x in [bx(b, "x_min"), bx(b, "x_max")] {
        for y in [bx(b, "y_min"), bx(b, "y_max")] {
            let value = x * direction.0 + y * direction.1;
            if best.map_or(true, |b| value > b) {
                best = Some(value);
            }
        }
    }
    best.unwrap()
}

// py: backend/app/services/milling_edge_breaks.py::_near @ fc6de3bdf8a3
pub fn _near(b: &FBox, other: &FBox, margin: f64) -> bool {
    ["x", "y"].iter().all(|axis| {
        bx(b, &format!("{axis}_min")) <= bx(other, &format!("{axis}_max")) + margin
            && bx(other, &format!("{axis}_min")) <= bx(b, &format!("{axis}_max")) + margin
    })
}

// py: backend/app/services/milling_edge_breaks.py::_blend_side @ c1fce1a2f4b9
pub fn _blend_side(b: &FBox, low: f64, high: f64, size: f64, side: &str) -> bool {
    if side == "top" {
        return (bx(b, "z_max") - high).abs() <= TOLERANCE_MM && bx(b, "z_min") >= high - 2.0 * size - TOLERANCE_MM;
    }
    (bx(b, "z_min") - low).abs() <= TOLERANCE_MM && bx(b, "z_max") <= low + 2.0 * size + TOLERANCE_MM
}

// py: backend/app/services/milling_edge_breaks.py::countersink_with_hole @ bffd29332cd4
pub fn countersink_with_hole(item: &Value) -> bool {
    if truthy(get(item, "linked_hole_id")) || truthy(get(item, "classifier_hole_id")) {
        return true;
    }
    ["diameter", "hole_diameter", "hole_diameter_mm"]
        .iter()
        .any(|key| _number(get(item, key)).map(|v| if v != 0.0 { v } else { 0.0 }).unwrap_or(0.0) > 0.0)
}

// py: backend/app/services/milling_edge_breaks.py::through_profile_block @ cca1adc86288
pub fn through_profile_block(geometry: Option<&Value>, node_id: Option<&str>) -> Option<Value> {
    let geometry = match geometry {
        Some(g) if truthy(g) => g.clone(),
        _ => json!({}),
    };
    let node = match node_id {
        Some(n) if !n.is_empty() => n,
        _ => "__body__",
    };
    let record = match call_step_sorter_for_node(&geometry, node) {
        Ok(record) => {
            if truthy(&record) {
                record
            } else {
                json!({})
            }
        }
        Err(_) => return None,
    };
    let empty = json!({});
    let classification = mapping(get(&record, "classification"), &empty);
    let block = get(classification, "through_profile");
    if py_eq(get(classification, "family"), &json!("milling")) && is_dict(block) {
        Some(block.clone())
    } else {
        None
    }
}

// py: backend/app/services/milling_edge_breaks.py::classifier_edge_faces @ 7f8098f30eeb
pub fn classifier_edge_faces(block: Option<&Value>) -> IndexMap<String, IndexSet<String>> {
    let empty = json!({});
    let block = match block {
        Some(b) if is_dict(b) => b,
        _ => &empty,
    };
    let normal = get(block, "normal");
    let axis = if is_list(normal) && as_list(normal).len() == 3 {
        let n = as_list(normal);
        call_vector(&json!({"x": n[0], "y": n[1], "z": n[2]}))
    } else {
        None
    };
    let axis = match axis {
        Some(axis) if (axis.2.abs() - 1.0).abs() <= 1e-6 => axis,
        _ => return IndexMap::new(),
    };
    let flip = axis.2 < 0.0;
    let mut found: IndexMap<String, IndexSet<String>> = IndexMap::new();
    for feature in items_if_list(get(block, "residual_features")) {
        if !is_dict(feature) || !py_eq(get(feature, "kind"), &json!("edge_break")) {
            continue;
        }
        let mut names: IndexSet<String> = IndexSet::new();
        for index in as_list(get(feature, "face_ids")) {
            if let Ok(i) = py_int_of(index) {
                names.insert(format!("F{}", i + 1));
            }
        }
        let sides: Vec<String> = if py_eq(get(feature, "side"), &json!("both")) {
            vec!["top".into(), "bottom".into()]
        } else {
            vec![text(get(feature, "side"))]
        };
        for side in sides {
            if selector(&side).is_some() {
                let side = if flip {
                    if side == "top" {
                        "bottom".to_string()
                    } else {
                        "top".to_string()
                    }
                } else {
                    side
                };
                found.entry(selector(&side).unwrap().to_string()).or_default().extend(names.iter().cloned());
            }
        }
    }
    found
}

// py: backend/app/services/milling_edge_breaks.py::edge_breaks @ 14c7171e5781
pub fn edge_breaks(part: &Value, block: Option<&Value>) -> ScResult<Vec<Value>> {
    let (low, high) = match _limits(part) {
        Some(l) => l,
        None => return Ok(vec![]),
    };
    let faces: Vec<&Value> =
        items_if_list(get(part, "faces")).iter().filter(|face| is_dict(face) && truthy(get(face, "id"))).collect();
    let holes: Vec<&Value> =
        items_if_list(get(part, "countersinks")).iter().filter(|item| is_dict(item) && countersink_with_hole(item)).collect();
    let mut countersinks: IndexSet<String> = IndexSet::new();
    for item in &holes {
        let id = text(get(item, "id"));
        countersinks.insert(id.rsplit('-').next().unwrap_or("").to_string());
    }
    for item in &holes {
        for face_id in as_list(get(item, "face_ids")) {
            countersinks.insert(py_str(face_id));
        }
    }
    // A group of one side, kind and size: its dict and its raw length.
    struct Group {
        value: Value,
        length: f64,
        face_ids: Vec<String>,
        blend_face_ids: Vec<String>,
        edge_faces: Vec<Value>,
        size: f64,
    }
    let mut groups: IndexMap<(String, String, u64), Group> = IndexMap::new();
    let mut straight: IndexMap<String, ((String, String, u64), FBox)> = IndexMap::new();
    let mut walls: IndexMap<String, ((f64, f64), f64)> = IndexMap::new();
    let mut candidates: Vec<(&Value, &'static str, &'static str, f64, f64, FBox, Option<(f64, f64)>)> = vec![];
    for face in &faces {
        let found = if py_eq(get(face, "type"), &json!("cylinder")) {
            (ROUND, _round(face, low, high)?)
        } else {
            (CHAMFER, _chamfer(face, low, high))
        };
        let (kind, (side, size, length)) = match found {
            (kind, Some(found)) => (kind, found),
            _ => continue,
        };
        let face_box = match _box(face) {
            Some(b) => b,
            None => continue,
        };
        candidates.push((face, kind, side, size, length, face_box, _outward(face)?));
    }
    let thickness = high - low;
    let mut overlapping: IndexSet<String> = IndexSet::new();
    for t in candidates.iter().filter(|item| item.1 == CHAMFER && item.2 == "top") {
        for b in candidates.iter().filter(|item| item.1 == CHAMFER && item.2 == "bottom") {
            if t.3 + b.3 > thickness + TOLERANCE_MM && _same_chamfer_edge(&t.5, t.6, &b.5, b.6) {
                overlapping.insert(py_str(get(t.0, "id")));
                overlapping.insert(py_str(get(b.0, "id")));
            }
        }
    }
    let r4 = |x: f64| num_f(py_round(x, 4));
    for (face, kind, side, size, length, face_box, direction) in &candidates {
        let face_id = py_str(get(face, "id"));
        if overlapping.contains(&face_id) {
            continue;
        }
        let key = (side.to_string(), kind.to_string(), py_round(*size, 3).to_bits());
        let group = groups.entry(key.clone()).or_insert_with(|| Group {
            value: json!({"side": side, "face_selector": selector(side), "kind": kind, "size_mm": num_f(py_round(*size, 4))}),
            length: 0.0,
            face_ids: vec![],
            blend_face_ids: vec![],
            edge_faces: vec![],
            size: py_round(*size, 4),
        });
        group.face_ids.push(face_id.clone());
        group.length += length;
        let mut edge = json!({
            "id": face_id,
            "bbox": [r4(bx(face_box, "x_min")), r4(bx(face_box, "x_max")), r4(bx(face_box, "y_min")), r4(bx(face_box, "y_max"))],
        });
        if let Some(d) = direction {
            edge["outward"] = json!([num_f(py_round(d.0, 6)), num_f(py_round(d.1, 6))]);
        }
        group.edge_faces.push(edge);
        straight.insert(face_id.clone(), (key, face_box.clone()));
        if let Some(d) = direction {
            walls.insert(face_id.clone(), (*d, _reach(face_box, *d)));
        }
    }
    for face in &faces {
        let face_id = py_str(get(face, "id"));
        let b = _box(face);
        let kind = get(face, "type");
        let b = match b {
            Some(b)
                if !straight.contains_key(&face_id)
                    && !overlapping.contains(&face_id)
                    && !(py_eq(kind, &json!("plane")) || py_eq(kind, &json!("cylinder"))) =>
            {
                b
            }
            _ => continue,
        };
        if countersinks.contains(&face_id) || countersinks.contains(face_id.trim_start_matches('F')) {
            continue;
        }
        for (key, group) in groups.iter_mut() {
            let size = group.size;
            if !_blend_side(&b, low, high, size, &key.0) {
                continue;
            }
            let joins = straight.iter().any(|(face_name, (other_key, other))| {
                other_key == key
                    && _near(&b, other, 2.0 * size + TOLERANCE_MM)
                    && match walls.get(face_name) {
                        None => true,
                        Some((dir, reach)) => _reach(&b, *dir) >= reach - TOLERANCE_MM,
                    }
            });
            if joins {
                group.blend_face_ids.push(face_id.clone());
                group.edge_faces.push(json!({
                    "id": face_id,
                    "bbox": [r4(bx(&b, "x_min")), r4(bx(&b, "x_max")), r4(bx(&b, "y_min")), r4(bx(&b, "y_max"))],
                    "blend": true,
                }));
                group.length += std::f64::consts::PI / 4.0
                    * ((bx(&b, "x_max") - bx(&b, "x_min")) + (bx(&b, "y_max") - bx(&b, "y_min")));
                break;
            }
        }
    }
    let known: IndexSet<String> = faces.iter().map(|face| py_str(get(face, "id"))).collect();
    let mut taken: IndexSet<String> = IndexSet::new();
    for group in groups.values() {
        taken.extend(group.face_ids.iter().cloned());
        taken.extend(group.blend_face_ids.iter().cloned());
    }
    let mut sources: IndexMap<(String, String, u64), Value> = IndexMap::new();
    for (sel, names) in classifier_edge_faces(block) {
        let target = py_max_by_key(
            groups.iter().filter(|(_, group)| py_eq(get(&group.value, "face_selector"), &json!(sel))).map(|(k, _)| k.clone()),
            |k| PyFloat(groups[k].size),
        );
        let mut extra: Vec<String> =
            names.iter().filter(|n| known.contains(*n) && !taken.contains(*n)).cloned().collect();
        extra.sort();
        let target = match target {
            Some(t) => t,
            None => continue,
        };
        sources.insert(target.clone(), json!(["part_record", "classifier"]));
        if !extra.is_empty() {
            groups[&target].blend_face_ids.extend(extra.iter().cloned());
            taken.extend(extra);
        }
    }
    let mut ordered: Vec<(&(String, String, u64), &Group)> = groups.iter().collect();
    ordered.sort_by(|a, b| {
        let ka = (a.1.value["side"] != json!("top"), text(&a.1.value["kind"]));
        let kb = (b.1.value["side"] != json!("top"), text(&b.1.value["kind"]));
        ka.cmp(&kb).then(PyFloat(a.1.size).cmp(&PyFloat(b.1.size)))
    });
    let mut result = vec![];
    for (index, (key, group)) in ordered.into_iter().enumerate() {
        let mut out = group.value.clone();
        let mut face_ids = group.face_ids.clone();
        face_ids.sort();
        let mut blends = group.blend_face_ids.clone();
        blends.sort();
        let mut edge_faces = group.edge_faces.clone();
        edge_faces.sort_by(|a, b| text(get(a, "id")).cmp(&text(get(b, "id"))));
        out["face_ids"] = json!(face_ids);
        out["blend_face_ids"] = json!(blends);
        out["edge_faces"] = Value::Array(edge_faces);
        out["length_mm"] = num_f(py_round(group.length, 3));
        out["source"] = sources.get(key).cloned().unwrap_or_else(|| json!(["part_record"]));
        out["id"] = json!(format!("edge-break-{}", index + 1));
        out["depth_mm"] = num_f(group.size);
        result.push(out);
    }
    Ok(result)
}

// py: backend/app/services/milling_edge_breaks.py::edge_break_faces @ df5ccf0ef59e
pub fn edge_break_faces(groups: &[Value]) -> IndexSet<String> {
    let mut out = IndexSet::new();
    for group in groups {
        for name in as_list(get(group, "face_ids")).iter().chain(as_list(get(group, "blend_face_ids"))) {
            out.insert(py_str(name));
        }
    }
    out
}

// py: backend/app/services/milling_edge_breaks.py::without_edge_blends @ 55cac2ad2f10
pub fn without_edge_blends(surfaces: &Value, groups: &[Value], derived: Option<&Value>) -> Value {
    if !is_list(surfaces) || groups.is_empty() {
        return surfaces.clone();
    }
    let mut blends: IndexSet<String> = IndexSet::new();
    for group in groups {
        for name in as_list(get(group, "blend_face_ids")) {
            blends.insert(py_str(name));
        }
    }
    let empty = json!({});
    let derived = match derived {
        Some(d) if is_dict(d) => d,
        _ => &empty,
    };
    let mut kept = vec![];
    for surface in items_if_list(surfaces) {
        let name = if is_dict(surface) { text(get(surface, "id")) } else { String::new() };
        let tail = name.rsplit('-').next().unwrap_or("").to_string();
        if blends.contains(&tail) && (name.starts_with("spherical-surface-") || name.starts_with("conical-surface-")) {
            continue;
        }
        if name.starts_with("unresolved-") && name.ends_with("-surface") && name.len() >= "unresolved-".len() + "-surface".len() {
            let middle = &name["unresolved-".len()..name.len() - "-surface".len()];
            let count = _number(get(derived, &format!("{middle}_face_count"))).map(|c| if c != 0.0 { c } else { 0.0 }).unwrap_or(0.0);
            if 0.0 < count && count <= blends.len() as f64 {
                continue;
            }
        }
        kept.push(surface.clone());
    }
    Value::Array(kept)
}

/// `_number(a or b) or 0.0`
fn first_number(cutter: &Value, a: &str, b: &str) -> f64 {
    _number(or(get(cutter, a), get(cutter, b))).map(|v| if v != 0.0 { v } else { 0.0 }).unwrap_or(0.0)
}

// py: backend/app/services/milling_edge_breaks.py::edge_break_cutter @ 15fb17b15601
pub fn edge_break_cutter(group: &Value, cutters: Option<&[Value]>, material: &Value) -> ScResult<Option<Value>> {
    let size = py_float(get(group, "size_mm"))?;
    let cutters = cutters.unwrap_or(&[]);
    let fitting: Vec<Value>;
    if py_eq(get(group, "kind"), &json!(ROUND)) {
        fitting = cutters
            .iter()
            .filter(|cutter| {
                py_eq(get(cutter, "category"), &json!("corner_rounding_mill"))
                    && _number(get(cutter, "radius_mm")).map_or(false, |r| (r - size).abs() <= RADIUS_TOLERANCE_MM)
                    && first_number(cutter, "flute_mm", "reach_mm") >= size - 1e-6
            })
            .cloned()
            .collect();
    } else {
        let mut mills = vec![];
        for cutter in cutters {
            if !py_eq(get(cutter, "category"), &json!("chamfer_mill")) {
                continue;
            }
            let ok = match _number(get(cutter, "tip_angle_deg")) {
                Some(t) if t != 0.0 => (py_float(get(cutter, "tip_angle_deg"))? - CHAMFER_ANGLE_DEG).abs() <= 0.5,
                _ => true,
            };
            if ok {
                mills.push(cutter.clone());
            }
        }
        let found: Vec<Value> = mills
            .iter()
            .filter(|cutter| cone_leg(cutter) >= size - 1e-6 && first_number(cutter, "flute_mm", "reach_mm") >= size - 1e-6)
            .cloned()
            .collect();
        if found.is_empty() {
            let stepped: Vec<Value> = mills
                .iter()
                .filter(|cutter| {
                    let reach = _number(get(cutter, "reach_mm"))
                        .filter(|v| *v != 0.0)
                        .or_else(|| _number(get(cutter, "flute_mm")).filter(|v| *v != 0.0))
                        .unwrap_or(0.0);
                    cone_leg(cutter) > 0.0 && reach >= size - 1e-6
                })
                .map(|cutter| {
                    let mut c = cutter.clone();
                    c["path"] = json!(STEPPED_PATH);
                    c
                })
                .collect();
            return Ok(call_best_cutter(&stepped, material, pmax(size, 0.001), true)?);
        }
        fitting = found;
    }
    Ok(call_best_cutter(&fitting, material, pmax(size, 0.001), false)?)
}

// py: backend/app/services/milling_edge_breaks.py::cone_leg @ c878b729e749
pub fn cone_leg(cutter: &Value) -> f64 {
    let n = |key: &str| _number(get(cutter, key)).map(|v| if v != 0.0 { v } else { 0.0 }).unwrap_or(0.0);
    pmax((n("diameter_mm") - n("tip_diameter_mm")) / 2.0, 0.0)
}

// py: backend/app/services/milling_edge_breaks.py::chamfer_passes @ 03b65b3ee409
pub fn chamfer_passes(size: f64, tool: Option<&Value>) -> ScResult<i64> {
    let tool = match tool {
        Some(t) if truthy(t) && py_eq(get(t, "path"), &json!(STEPPED_PATH)) => t,
        _ => return Ok(1),
    };
    let passes = py_ceil(size / pmax(cone_leg(tool), 0.1) - 1e-6)?;
    Ok(if passes > 1 { passes } else { 1 })
}

// py: backend/app/services/milling_edge_breaks.py::label @ 800e7687a800
pub fn label(group: &Value) -> ScResult<String> {
    let side = text(get(group, "side"));
    let side = match side.as_str() {
        "top" | "bottom" => side,
        _ => return Err(ScError::key_error(py_repr(get(group, "side")))),
    };
    let size = py_float(get(group, "size_mm"))?;
    if py_eq(get(group, "kind"), &json!(ROUND)) {
        return Ok(format!("Round the {side} outer edges R{} mm", g(size)));
    }
    Ok(format!("Chamfer the {side} outer edges {} mm", g(size)))
}

// py: backend/app/services/milling_edge_breaks.py::missing_reason @ cfe37df97198
pub fn missing_reason(group: &Value) -> ScResult<String> {
    let size = py_float(get(group, "size_mm"))?;
    if py_eq(get(group, "kind"), &json!(ROUND)) {
        return Ok(format!("No corner-rounding mill of R{} mm that we have or can buy.", g(size)));
    }
    Ok(format!("No 90° chamfer mill for the {} mm edge chamfer that we have or can buy.", g(size)))
}

// py: backend/app/services/milling_edge_breaks.py::edge_break_operations @ 297d1df517e1
pub fn edge_break_operations(groups: &[Value], cutters: Option<&[Value]>, stock: Option<&Value>) -> ScResult<Vec<Value>> {
    let mut operations = vec![];
    let material = get(stock.unwrap_or(&NONE), "material");
    for (index, group) in groups.iter().enumerate() {
        let index = index + 1;
        let cutter = if cutters.is_some() { edge_break_cutter(group, cutters, material)? } else { None };
        let tool = match &cutter {
            Some(c) if truthy(c) => Some(call_hole_tool(c)?),
            _ => None,
        };
        let ready = tool.is_some() || cutters.is_none();
        let is_round = py_eq(get(group, "kind"), &json!(ROUND));
        let passes = if py_eq(get(group, "kind"), &json!(CHAMFER)) {
            chamfer_passes(py_float(get(group, "size_mm"))?, tool.as_ref())?
        } else {
            1
        };
        let description = if is_round {
            "Run the corner-rounding mill along the outline.".to_string()
        } else if passes > 1 {
            format!("Run the chamfer mill along the outline in {passes} passes, one band of its cone each.")
        } else {
            "Run the chamfer mill along the outline.".to_string()
        };
        let mut feature_ids: Vec<String> = as_list(get(group, "face_ids"))
            .iter()
            .chain(as_list(get(group, "blend_face_ids")))
            .map(py_str)
            .collect();
        feature_ids.sort();
        let mut params = json!({
            "kind": get(group, "kind"), "size_mm": get(group, "size_mm"), "depth_mm": get(group, "depth_mm"),
            "length_mm": get(group, "length_mm"), "face_selector": get(group, "face_selector"),
            "side": get(group, "side"), "face_ids": get(group, "face_ids"),
            "blend_face_ids": get(group, "blend_face_ids"), "source": get(group, "source"), "passes": passes,
        });
        if truthy(get(group, "edge_faces")) {
            params["edge_faces"] = get(group, "edge_faces").clone();
        }
        if let Some(tool) = &tool {
            if truthy(tool) {
                params["tool"] = tool.clone();
            }
        }
        let mut operation = json!({
            "id": format!("op55_edge_break_{:02}", index), "sequence": 55,
            "route_step_id": "cnc_milling_route_summary", "label": label(group)?, "description": description,
            "operation_type": OPERATION_TYPE, "status": if ready { "ready" } else { "unavailable" },
            "confidence": "exact", "preview_mode": "approximate", "geometry_source": "part_edge_faces",
            "can_affect_final_shape": true, "validation_status": "not_run", "feature_ids": feature_ids,
            "params": params,
        });
        if !ready {
            operation["coverage_note"] = json!(missing_reason(group)?);
        }
        operations.push(operation);
    }
    Ok(operations)
}

// py: backend/app/services/milling_edge_breaks.py::edge_break_passes @ a2b1606817e9
pub fn edge_break_passes(
    kind: &str,
    size: f64,
    tip_radius: f64,
    cutter_radius: f64,
    corner_radius: Option<f64>,
    cone_height: Option<f64>,
    max_depth: Option<f64>,
) -> ScResult<Vec<(f64, f64)>> {
    if size <= 0.0 {
        return Err(ScError::value_error("The edge break has no size."));
    }
    if kind == ROUND {
        let rho = corner_radius.unwrap_or(size);
        if (rho - size).abs() > RADIUS_TOLERANCE_MM {
            return Err(ScError::value_error(format!(
                "The corner-rounding mill radius {} mm differs from the edge round R{} mm.",
                g(rho),
                g(size)
            )));
        }
        let tip = if tip_radius > 0.0 { tip_radius } else { cutter_radius - rho };
        if tip < -1e-9 || tip + rho > cutter_radius + 1e-6 {
            return Err(ScError::value_error("The corner-rounding mill has no arc of its radius inside its diameter."));
        }
        return Ok(vec![(rho, pmax(tip, 0.0))]);
    }
    let mut leg = cutter_radius - tip_radius;
    if let Some(h) = cone_height {
        leg = pmin(leg, h);
    }
    if leg <= 1e-6 {
        return Err(ScError::value_error("The chamfer mill has no cone."));
    }
    let count: i64 = if size <= leg + 1e-6 {
        1
    } else {
        let c = py_ceil(size / (0.85 * leg) - 1e-6)?;
        if c > 2 {
            c
        } else {
            2
        }
    };
    let band = size / count as f64;
    let mut passes: Vec<(f64, f64)> =
        (1..count).map(|k| (k as f64 * band, tip_radius + k as f64 * band - size)).collect();
    let mut extra = pmin(CHAMFER_TIP_CLEARANCE_MM, pmax(leg - band, 0.0));
    if let Some(max_depth) = max_depth {
        extra = pmin(extra, pmax(max_depth - size, 0.0));
    }
    passes.push((size + extra, tip_radius + extra));
    Ok(passes)
}

#[derive(Clone, Debug)]
pub struct SideCornerGeometry {
    pub face_id: String,
    pub cu: f64,
    pub cv: f64,
    pub radius_mm: f64,
    pub du: f64,
    pub dv: f64,
    pub ax_min: f64,
    pub ax_max: f64,
}

#[derive(Clone, Debug)]
pub struct SideCornerChoice {
    pub selector: String,
    pub tool: Value,
    pub depth_mm: f64,
    pub wall_height_mm: f64,
}

#[derive(Clone, Debug)]
pub struct SideCornerPlan {
    pub req_id: String,
    pub axis: String,
    pub size_mm: f64,
    pub face_ids: Vec<String>,
    pub corners: Vec<SideCornerGeometry>,
    pub axial_range_mm: [f64; 2],
    pub choices: IndexMap<String, SideCornerChoice>,
}

impl SideCornerPlan {
    pub fn setup_requirement(&self) -> Value {
        let directions: Vec<Value> = self.choices.keys().map(|s| json!(s)).collect();
        let count = self.corners.len();
        json!({
            "id": self.req_id,
            "kind": "side_corner_round",
            "label": format!(
                "Contour the R{} mm outer flange corner{}",
                g(self.size_mm),
                if count == 1 { "" } else { "s" }
            ),
            "directions": directions,
            "axial_range_mm": [num_f(py_round(self.axial_range_mm[0], 4)), num_f(py_round(self.axial_range_mm[1], 4))],
        })
    }

    pub fn default_selector(&self) -> &str {
        self.choices.keys().next().map(|s| s.as_str()).unwrap_or(">X")
    }
}

fn _extent_key(axis: &str) -> &'static str {
    match axis {
        "x" => "length",
        "y" => "width",
        _ => "height",
    }
}

fn _axis_index(axis: &str) -> usize {
    match axis {
        "x" => 0,
        "y" => 1,
        _ => 2,
    }
}

/// Plan 2D flat-end-mill side-corner contours for unavailable `edge_break` rounds whose faces are
/// external quarter-cylinders aligned with a cardinal horizontal axis (`x` or `y`) and have no
/// corner blend faces. Never touches `status == "ready"` edge breaks.
pub fn plan_side_corner_contours(
    edge_operations: &[crate::machining_plan::MachiningPlanOperation],
    part_faces: &[Value],
    dims: &Value,
    stock: &Value,
    cutters: &[Value],
) -> ScResult<(Vec<SideCornerPlan>, IndexSet<String>)> {
    let end_mills: Vec<Value> = cutters
        .iter()
        .filter(|cutter| {
            py_eq(get(cutter, "category"), &json!("end_mill"))
                && _number(get(cutter, "diameter_mm")).map_or(false, |d| d > 0.0)
        })
        .cloned()
        .collect();
    if end_mills.is_empty() {
        return Ok((vec![], IndexSet::new()));
    }
    let mut faces_by_id: IndexMap<String, &Value> = IndexMap::new();
    for face in part_faces {
        if is_dict(face) && truthy(get(face, "id")) {
            faces_by_id.insert(py_str(get(face, "id")), face);
        }
    }
    let planes = crate::milling_setup_plan::_planes(part_faces);
    let material = get(stock, "material");
    let empty = json!({});

    let mut plans: Vec<SideCornerPlan> = vec![];
    let mut replaced_ids: IndexSet<String> = IndexSet::new();
    let mut counter: usize = 0;

    for operation in edge_operations {
        if operation.status == "ready" {
            continue;
        }
        if get_str(&operation.params, "kind") != Some(ROUND) {
            continue;
        }
        if !as_list(get(&operation.params, "blend_face_ids")).is_empty() {
            continue;
        }
        let face_ids: Vec<String> = as_list(get(&operation.params, "face_ids")).iter().map(py_str).collect();
        if face_ids.is_empty() {
            continue;
        }

        let mut by_axis: IndexMap<String, Vec<SideCornerGeometry>> = IndexMap::new();
        let mut all_valid = true;
        for fid in &face_ids {
            let Some(face) = faces_by_id.get(fid).copied() else {
                all_valid = false;
                break;
            };
            if !py_eq(get(face, "type"), &json!("cylinder"))
                || !py_eq(get(face, "material_side"), &json!("external"))
            {
                all_valid = false;
                break;
            }
            let Some(axis_vec) = call_vector(get(face, "axis")) else {
                all_valid = false;
                break;
            };
            let axis = if axis_vec.0.abs() >= 0.999 {
                "x"
            } else if axis_vec.1.abs() >= 0.999 {
                "y"
            } else {
                all_valid = false;
                break;
            };
            let Some(b) = _box(face) else {
                all_valid = false;
                break;
            };
            let analytic = mapping(get(face, "analytic_geometry"), &empty);
            let radius = match _number(get(analytic, "radius_mm")).filter(|v| *v > 0.0) {
                Some(r) => r,
                None => match _number(get(face, "diameter")).filter(|v| *v > 0.0) {
                    Some(d) => d / 2.0,
                    None => {
                        all_valid = false;
                        break;
                    }
                },
            };
            let ax_min = bx(&b, &format!("{axis}_min"));
            let ax_max = bx(&b, &format!("{axis}_max"));
            if ax_max <= ax_min + 1e-6 {
                all_valid = false;
                break;
            }
            let (u_name, v_name) = crate::milling_setup_plan::_transverse(axis)?;
            let origin = get(analytic, "axis_origin_mm");
            let (cu, cv) = if is_list(origin) && as_list(origin).len() == 3 {
                let items = as_list(origin);
                match (_number(&items[_axis_index(u_name)]), _number(&items[_axis_index(v_name)])) {
                    (Some(u), Some(v)) => (u, v),
                    _ => {
                        all_valid = false;
                        break;
                    }
                }
            } else {
                let centre = mapping(get(face, "center"), &empty);
                match (_number(get(centre, u_name)), _number(get(centre, v_name))) {
                    (Some(u), Some(v)) => (u, v),
                    _ => {
                        all_valid = false;
                        break;
                    }
                }
            };
            let u_min = bx(&b, &format!("{u_name}_min"));
            let u_max = bx(&b, &format!("{u_name}_max"));
            let v_min = bx(&b, &format!("{v_name}_min"));
            let v_max = bx(&b, &format!("{v_name}_max"));
            if (u_max - u_min - radius).abs() > TOLERANCE_MM || (v_max - v_min - radius).abs() > TOLERANCE_MM {
                all_valid = false;
                break;
            }
            let du = if (u_min - cu).abs() <= TOLERANCE_MM && (u_max - (cu + radius)).abs() <= TOLERANCE_MM {
                1.0
            } else if (u_max - cu).abs() <= TOLERANCE_MM && (u_min - (cu - radius)).abs() <= TOLERANCE_MM {
                -1.0
            } else {
                all_valid = false;
                break;
            };
            let dv = if (v_min - cv).abs() <= TOLERANCE_MM && (v_max - (cv + radius)).abs() <= TOLERANCE_MM {
                1.0
            } else if (v_max - cv).abs() <= TOLERANCE_MM && (v_min - (cv - radius)).abs() <= TOLERANCE_MM {
                -1.0
            } else {
                all_valid = false;
                break;
            };
            by_axis.entry(axis.to_string()).or_default().push(SideCornerGeometry {
                face_id: fid.clone(),
                cu,
                cv,
                radius_mm: radius,
                du,
                dv,
                ax_min,
                ax_max,
            });
        }
        if !all_valid || by_axis.is_empty() {
            continue;
        }

        let size_mm = _number(get(&operation.params, "size_mm")).unwrap_or_else(|| {
            by_axis
                .values()
                .flatten()
                .next()
                .map(|c| c.radius_mm)
                .unwrap_or(0.0)
        });

        let mut op_plans: Vec<SideCornerPlan> = vec![];
        let mut all_groups_planned = true;
        for axis_key in ["x", "y"] {
            let Some(mut corners) = by_axis.shift_remove(axis_key) else {
                continue;
            };
            corners.sort_by(|a, b| a.face_id.cmp(&b.face_id));
            let (u_name, v_name) = crate::milling_setup_plan::_transverse(axis_key)?;
            let mut choices: IndexMap<String, SideCornerChoice> = IndexMap::new();
            let max_wall = corners
                .iter()
                .map(|c| c.ax_max - c.ax_min)
                .fold(0.0f64, pmax);

            for sign in [1i64, -1i64] {
                let selector = format!("{}{}", if sign > 0 { ">" } else { "<" }, axis_key.to_uppercase());
                let end_key = format!("{axis_key}_{}", if sign > 0 { "max" } else { "min" });
                let Some(end_plane) = _number(get(dims, &end_key)) else {
                    continue;
                };
                // Verify open access along `sign * axis` on points outside each 90° arc.
                let mut blocked = false;
                for corner in &corners {
                    let far = if sign > 0 { corner.ax_min } else { corner.ax_max };
                    let mut samples = Vec::with_capacity(5);
                    for k in 0..5 {
                        let angle = (0.1 + 0.2 * k as f64) * std::f64::consts::FRAC_PI_2;
                        samples.push((
                            corner.cu + corner.du * (corner.radius_mm + 0.5) * angle.cos(),
                            corner.cv + corner.dv * (corner.radius_mm + 0.5) * angle.sin(),
                        ));
                    }
                    if crate::milling_setup_plan::path_blocked(&planes, axis_key, sign, far, &samples)? {
                        blocked = true;
                        break;
                    }
                }
                if blocked {
                    continue;
                }

                let corner_reach = |corner: &SideCornerGeometry, mill: &Value| -> ScResult<f64> {
                    let wall_h = corner.ax_max - corner.ax_min;
                    let near = if sign > 0 { corner.ax_max } else { corner.ax_min };
                    let far = if sign > 0 { corner.ax_min } else { corner.ax_max };
                    let far_depth = (end_plane - far).abs();
                    let near_depth = (end_plane - near).abs();
                    let diam = _number(get(mill, "diameter_mm")).unwrap_or(0.0);
                    let holder_d = _number(get(mill, "holder_diameter_mm"))
                        .filter(|v| *v > 0.0)
                        .unwrap_or_else(|| crate::milling_hole_methods::assumed_holder_diameter(diam));
                    let min_body_r = if near_depth > 60.0 {
                        45.0
                    } else if near_depth > 30.0 {
                        25.0
                    } else {
                        0.0
                    };
                    let holder_r = pmax(pmax(holder_d, diam) / 2.0, min_body_r);
                    let search_r =
                        corner.radius_mm * std::f64::consts::FRAC_1_SQRT_2 + diam / 2.0 + holder_r + 2.0;
                    let mut mid = JsonMap::new();
                    mid.insert(u_name.to_string(), num_f(corner.cu + corner.du * corner.radius_mm * 0.5));
                    mid.insert(v_name.to_string(), num_f(corner.cv + corner.dv * corner.radius_mm * 0.5));
                    let top = crate::milling_setup_plan::local_top_depth(
                        &planes,
                        &selector,
                        dims,
                        &Value::Object(mid),
                        search_r,
                        Some(part_faces),
                    )?;
                    let effective_top = match top {
                        Some(t) => pmin(t, near_depth),
                        None => near_depth,
                    };
                    Ok(pmax(far_depth - effective_top, wall_h))
                };

                let mut fitting: Vec<Value> = vec![];
                for mill in &end_mills {
                    let mut ok = true;
                    for corner in &corners {
                        let reach_mm = corner_reach(corner, mill)?;
                        let wall_h = corner.ax_max - corner.ax_min;
                        if !crate::milling_end_mill_rule::fits(mill, wall_h, Some(reach_mm), None) {
                            ok = false;
                            break;
                        }
                    }
                    if ok {
                        fitting.push(mill.clone());
                    }
                }
                if fitting.is_empty() {
                    continue;
                }
                let chosen = call_best_cutter(&fitting, material, pmax(max_wall, 0.001), true)?;
                if let Some(chosen_mill) = chosen.filter(|c| truthy(c)) {
                    let mut max_reach = max_wall;
                    for corner in &corners {
                        max_reach = pmax(max_reach, corner_reach(corner, &chosen_mill)?);
                    }
                    choices.insert(
                        selector.clone(),
                        SideCornerChoice {
                            selector,
                            tool: call_hole_tool(&chosen_mill)?,
                            depth_mm: max_reach,
                            wall_height_mm: max_wall,
                        },
                    );
                }
            }

            if choices.is_empty() {
                all_groups_planned = false;
                break;
            }
            counter += 1;
            let ax_low = corners.iter().map(|c| c.ax_min).fold(f64::INFINITY, pmin);
            let ax_high = corners.iter().map(|c| c.ax_max).fold(f64::NEG_INFINITY, pmax);
            let group_face_ids: Vec<String> = corners.iter().map(|c| c.face_id.clone()).collect();
            op_plans.push(SideCornerPlan {
                req_id: format!("side_corner:{}:{axis_key}:{counter}", operation.id),
                axis: axis_key.to_string(),
                size_mm,
                face_ids: group_face_ids,
                corners,
                axial_range_mm: [ax_low, ax_high],
                choices,
            });
        }

        if all_groups_planned && !op_plans.is_empty() {
            replaced_ids.insert(operation.id.clone());
            plans.extend(op_plans);
        }
    }

    Ok((plans, replaced_ids))
}

/// Build the ready `turned_profile` (`gap_step: true`, `approach: "side_corner"`) operation
/// for a `SideCornerPlan` after `milling_setup_plan` assigns its setup face.
pub fn build_side_corner_contour_op(
    plan: &SideCornerPlan,
    index: usize,
    assigned_face: &str,
    dims: &Value,
    stock: &Value,
) -> ScResult<Value> {
    let choice = plan
        .choices
        .get(assigned_face)
        .or_else(|| plan.choices.values().next())
        .ok_or_else(|| ScError::value_error("Side corner contour has no reachable setup choice."))?;
    let selector = &choice.selector;
    let positive = selector.starts_with('>');
    let (u_name, v_name) = crate::milling_setup_plan::_transverse(&plan.axis)?;
    let origin_u = _number(get(dims, &format!("{u_name}_center"))).unwrap_or(0.0);
    let origin_v = _number(get(dims, &format!("{v_name}_center"))).unwrap_or(0.0);
    let origin_ax = _number(get(dims, &format!("{}_center", plan.axis))).unwrap_or(0.0);
    let half_u = _number(get(stock, _extent_key(u_name))).filter(|v| *v > 0.0).map(|v| v / 2.0);
    let half_v = _number(get(stock, _extent_key(v_name))).filter(|v| *v > 0.0).map(|v| v / 2.0);
    let stock_axis = _number(get(stock, _extent_key(&plan.axis))).filter(|v| *v > 0.0);
    let top_stock = match stock_axis {
        Some(extent) => {
            if positive {
                origin_ax + extent / 2.0
            } else {
                origin_ax - extent / 2.0
            }
        }
        None => _number(get(dims, &format!("{}_{}", plan.axis, if positive { "max" } else { "min" }))).unwrap_or(0.0),
    };

    let r4 = |x: f64| num_f(py_round(x, 4));
    let r3 = |x: f64| num_f(py_round(x, 3));
    let mut outline_mm = 0.0f64;
    let mut volume_mm3 = 0.0f64;
    let mut corners_json = Vec::with_capacity(plan.corners.len());
    let mut regions_json = Vec::with_capacity(plan.corners.len());

    for corner in &plan.corners {
        let wall_h = corner.ax_max - corner.ax_min;
        outline_mm += 0.5 * std::f64::consts::PI * corner.radius_mm;
        volume_mm3 += corner.radius_mm * corner.radius_mm * (1.0 - std::f64::consts::FRAC_PI_4) * wall_h;
        corners_json.push(json!({
            "face_id": corner.face_id,
            "cu": r4(corner.cu),
            "cv": r4(corner.cv),
            "radius_mm": r4(corner.radius_mm),
            "du": r4(corner.du),
            "dv": r4(corner.dv),
            "span": [r4(corner.ax_min), r4(corner.ax_max)],
        }));
        let mut u0 = pmin(corner.cu, corner.cu + corner.du * corner.radius_mm) - origin_u;
        let mut u1 = pmax(corner.cu, corner.cu + corner.du * corner.radius_mm) - origin_u;
        let mut v0 = pmin(corner.cv, corner.cv + corner.dv * corner.radius_mm) - origin_v;
        let mut v1 = pmax(corner.cv, corner.cv + corner.dv * corner.radius_mm) - origin_v;
        if let Some(hu) = half_u {
            u0 = pmax(u0, -hu);
            u1 = pmin(u1, hu);
        }
        if let Some(hv) = half_v {
            v0 = pmax(v0, -hv);
            v1 = pmin(v1, hv);
        }
        let far = if positive { corner.ax_min } else { corner.ax_max };
        let mut region_depth = (top_stock - far).abs();
        if let Some(extent) = stock_axis {
            region_depth = pmin(region_depth, extent);
        }
        regions_json.push(json!({
            "face": corner.face_id,
            "box": [r3(u0), r3(u1), r3(v0), r3(v1)],
            "depth_mm": r3(region_depth),
        }));
    }

    let params = json!({
        "gap_step": true,
        "approach": "side_corner",
        "kind": ROUND,
        "size_mm": r4(plan.size_mm),
        "face_selector": selector,
        "axis": plan.axis,
        "tool": choice.tool,
        "depth": r4(choice.depth_mm),
        "max_depth": r4(choice.depth_mm),
        "length": r4(choice.wall_height_mm),
        "outline_mm": r4(outline_mm),
        "volume_mm3": r3(volume_mm3),
        "corners": corners_json,
        "regions": regions_json,
        "face_ids": plan.face_ids,
    });
    let count = plan.corners.len();
    let label_text = format!(
        "Contour the R{} mm outer flange corner{}",
        g(plan.size_mm),
        if count == 1 { "" } else { "s" }
    );
    Ok(json!({
        "id": format!("op55_side_corner_{:02}", index),
        "sequence": 55,
        "route_step_id": "cnc_milling_route_summary",
        "label": label_text,
        "description": "Contour the outer flange corners from the side setup with a flat end mill.",
        "operation_type": "turned_profile",
        "status": "ready",
        "confidence": "exact",
        "preview_mode": "exact",
        "geometry_source": "part_edge_faces",
        "can_affect_final_shape": true,
        "validation_status": "not_run",
        "feature_ids": plan.face_ids,
        "params": params,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machining_plan::MachiningGeometryPlanBuilder;
    use crate::milling_hole_methods::OwnedCutters;

    #[test]
    fn vertical_flange_r10_corners_plan_ready_side_contour_reusing_plus_x_setup() {
        // L-bracket (100 x 120 x 49 mm) with a 15 mm thick vertical flange at X in [85, 100],
        // two R10 outer corner rounds on top of the vertical flange (axis X), and a side hole on +X
        // so Setup +X already exists. No R10 corner-rounding mill is available.
        let bbox = json!({
            "x_min": 0.0, "x_max": 100.0,
            "y_min": -60.0, "y_max": 60.0,
            "z_min": 0.0, "z_max": 49.0,
            "length": 100.0, "width": 120.0, "height": 49.0,
            "x_center": 50.0, "y_center": 0.0, "z_center": 24.5
        });
        let faces = json!([
            {
                "id": "F1", "type": "plane", "axis": "z", "outward_side": "-Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "coordinate": 0.0, "area": 12000.0,
                "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 0.0}
            },
            {
                "id": "F2", "type": "plane", "axis": "z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 15.0, "area": 10200.0,
                "bbox": {"x_min": 0.0, "x_max": 85.0, "y_min": -60.0, "y_max": 60.0, "z_min": 15.0, "z_max": 15.0}
            },
            {
                "id": "F3", "type": "plane", "axis": "z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 49.0, "area": 1500.0,
                "bbox": {"x_min": 85.0, "x_max": 100.0, "y_min": -50.0, "y_max": 50.0, "z_min": 49.0, "z_max": 49.0}
            },
            {
                "id": "F4", "type": "plane", "axis": "x", "outward_side": "+X",
                "outward_normal": {"x": 1.0, "y": 0.0, "z": 0.0}, "coordinate": 100.0, "area": 5600.0,
                "bbox": {"x_min": 100.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 49.0}
            },
            {
                "id": "F5", "type": "plane", "axis": "x", "outward_side": "-X",
                "outward_normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "coordinate": 0.0, "area": 1800.0,
                "bbox": {"x_min": 0.0, "x_max": 0.0, "y_min": -60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 15.0}
            },
            {
                "id": "F6", "type": "plane", "axis": "x", "outward_side": "-X",
                "outward_normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "coordinate": 85.0, "area": 4000.0,
                "bbox": {"x_min": 85.0, "x_max": 85.0, "y_min": -60.0, "y_max": 60.0, "z_min": 15.0, "z_max": 49.0}
            },
            {
                "id": "F7", "type": "plane", "axis": "y", "outward_side": "+Y",
                "outward_normal": {"x": 0.0, "y": 1.0, "z": 0.0}, "coordinate": 60.0, "area": 2000.0,
                "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": 60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 39.0}
            },
            {
                "id": "F8", "type": "plane", "axis": "y", "outward_side": "-Y",
                "outward_normal": {"x": 0.0, "y": -1.0, "z": 0.0}, "coordinate": -60.0, "area": 2000.0,
                "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": -60.0, "y_max": -60.0, "z_min": 0.0, "z_max": 39.0}
            },
            {
                "id": "F9", "type": "cylinder", "material_side": "internal",
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "diameter": 8.0, "length": 15.0,
                "center": {"x": 92.5, "y": 0.0, "z": 30.0}, "area": 376.99,
                "bbox": {"x_min": 85.0, "x_max": 100.0, "y_min": -4.0, "y_max": 4.0, "z_min": 26.0, "z_max": 34.0},
                "analytic_geometry": {"radius_mm": 4.0, "axis_origin_mm": [85.0, 0.0, 30.0], "axial_range_mm": [85.0, 100.0]}
            },
            {
                "id": "F10", "type": "cylinder", "material_side": "external",
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "diameter": 20.0, "length": 15.0, "angular_span_deg": 90.0,
                "center": {"x": 92.5, "y": 50.0, "z": 39.0}, "area": 235.62,
                "bbox": {"x_min": 85.0, "x_max": 100.0, "y_min": 50.0, "y_max": 60.0, "z_min": 39.0, "z_max": 49.0},
                "analytic_geometry": {"radius_mm": 10.0, "axis_origin_mm": [85.0, 50.0, 39.0], "axial_range_mm": [85.0, 100.0]}
            },
            {
                "id": "F11", "type": "cylinder", "material_side": "external",
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "diameter": 20.0, "length": 15.0, "angular_span_deg": 90.0,
                "center": {"x": 92.5, "y": -50.0, "z": 39.0}, "area": 235.62,
                "bbox": {"x_min": 85.0, "x_max": 100.0, "y_min": -60.0, "y_max": -50.0, "z_min": 39.0, "z_max": 49.0},
                "analytic_geometry": {"radius_mm": 10.0, "axis_origin_mm": [85.0, -50.0, 39.0], "axial_range_mm": [85.0, 100.0]}
            }
        ]);
        let holes = json!([
            {
                "id": "F9", "face_id": "F9", "source_face_ids": ["F9"],
                "diameter": 8.0, "depth": 15.0, "through": false,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                "center": {"x": 92.5, "y": 0.0, "z": 30.0}
            }
        ]);
        let analysis = json!({
            "bounding_box": bbox,
            "volume": 240_000.0,
            "faces": faces,
            "holes": holes,
            "pockets": [],
            "slots": []
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let body = json!({
            "id": "test-r10-flange-corners",
            "process_type": "cnc_milling",
            "material": "Aluminium",
            "bounding_box": bbox,
            "geometry_data": {
                "step_sha256": "flanger10",
                "bounding_box": bbox,
                "volume": 240_000.0,
                "node_configs": {
                    "__body__": {"process": "cnc_milling", "material_family": "aluminium_6061"}
                },
                "machining_part_analysis": {
                    "__body__": {
                        "node_id": "__body__",
                        "source_sha256": "flanger10",
                        "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                        "analysis_sha256": analysis_sha256,
                        "analysis": analysis
                    }
                }
            }
        });
        let cutters = OwnedCutters {
            items: vec![
                json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 35.0, "holder_diameter_mm": 32.0, "source": "owned"}),
                json!({"id": "em-12", "category": "end_mill", "diameter_mm": 12.0, "flute_mm": 36.0, "reach_mm": 45.0, "holder_diameter_mm": 40.0, "source": "owned"}),
                json!({"id": "dr-8", "category": "drill_bit", "diameter_mm": 8.0, "flute_mm": 40.0, "reach_mm": 50.0, "source": "owned"}),
            ],
            not_assembled: vec![],
            context: None,
        };

        let engine: crate::cnc_stock::CncStockBlankFn = std::sync::Arc::new(|_, _, _| Ok(None));
        let plan = crate::cnc_stock::with_planning_engine(engine, || {
            MachiningGeometryPlanBuilder.build(&body, Some("__body__"), Some(&cutters), "")
        })
        .expect("build machining plan");
        assert!(
            !plan.operations.iter().any(|op| op.operation_type == "edge_break"),
            "unavailable R10 edge_break must be replaced by side-corner contour"
        );
        let side_op = plan
            .operations
            .iter()
            .find(|op| op.operation_type == "turned_profile" && get_str(&op.params, "approach") == Some("side_corner"))
            .expect("ready side_corner turned_profile op expected");
        assert_eq!(side_op.status, "ready");
        assert_eq!(get_str(&side_op.params, "face_selector"), Some(">X"));
        assert!(truthy(get(&side_op.params, "gap_step")));
        assert_eq!(side_op.feature_ids, vec!["F10".to_string(), "F11".to_string()]);
        assert_eq!(as_list(get(&side_op.params, "regions")).len(), 2);

        // Setup plan must reuse >X (not add <X).
        let plan_dict = plan.to_dict();
        let setup_faces: Vec<String> = as_list(get(get(get(&plan_dict, "coverage"), "setup_plan"), "setups"))
            .iter()
            .map(|s| py_str(get(s, "face")))
            .collect();
        assert!(setup_faces.contains(&">X".to_string()), "expected >X in setups: {setup_faces:?}");
        assert!(!setup_faces.contains(&"<X".to_string()), "must not add <X setup: {setup_faces:?}");

        // Face check must report 100% coverage on F10 and F11.
        let part = json!({"faces": faces, "bounding_box": bbox, "holes": holes});
        let report = crate::face_check::face_check(&part, &plan_dict, Some(&cutters), None).expect("face_check");
        for fid in ["F10", "F11"] {
            let row = as_list(get(&report, "rows"))
                .iter()
                .find(|r| get_str(r, "id") == Some(fid))
                .expect("corner face row");
            assert_eq!(get_str(row, "status"), Some("made"), "face {fid} should be made: {row}");
        }
        assert!(
            as_list(get(&report, "rows")).iter().all(|r| get_str(r, "status") == Some("made")),
            "expected 100% face coverage, got report: {report}"
        );

        // Step document must compute exact spandrel removal volume (~643.8 mm^3 for two R10 x 15 mm corners).
        let frame = crate::milling_step_document::Frame::__init__(&plan.stock, &plan.finished_envelope).expect("frame");
        let empty_faces = crate::milling_step_document::PartFaces::__init__(IndexMap::new());
        let (cut, left, rule) = crate::milling_step_document::step_regions(
            &side_op.to_dict(),
            &empty_faces,
            &frame,
            None,
            &[],
            None,
        )
        .expect("step_regions");
        assert_eq!(rule.as_deref(), Some("turned_profile"));
        assert!(left.is_empty());
        assert_eq!(cut.len(), 2);
        let total_vol: f64 = cut.iter().map(|p| p.shape.area().unwrap() * (p.high - p.low)).sum();
        let expected_vol = 2.0 * 100.0 * (1.0 - std::f64::consts::FRAC_PI_4) * 15.0;
        assert!(
            (total_vol - expected_vol).abs() < 5.0,
            "expected spandrel volume ~{expected_vol}, got {total_vol}"
        );
    }

    #[test]
    fn ready_r2_corner_rounding_mill_stays_edge_break_on_top() {
        let bbox = json!({
            "x_min": 0.0, "x_max": 80.0,
            "y_min": -30.0, "y_max": 30.0,
            "z_min": 0.0, "z_max": 12.0,
            "length": 80.0, "width": 60.0, "height": 12.0,
            "x_center": 40.0, "y_center": 0.0, "z_center": 6.0
        });
        let faces = json!([
            {
                "id": "F1", "type": "plane", "axis": "z", "outward_side": "-Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "coordinate": 0.0, "area": 4800.0,
                "bbox": {"x_min": 0.0, "x_max": 80.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 0.0}
            },
            {
                "id": "F2", "type": "plane", "axis": "z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 12.0, "area": 4200.0,
                "bbox": {"x_min": 0.0, "x_max": 80.0, "y_min": -28.0, "y_max": 28.0, "z_min": 12.0, "z_max": 12.0}
            },
            {
                "id": "F3", "type": "cylinder", "material_side": "external",
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "diameter": 4.0, "length": 80.0, "angular_span_deg": 90.0,
                "center": {"x": 40.0, "y": 28.0, "z": 10.0}, "area": 251.3,
                "bbox": {"x_min": 0.0, "x_max": 80.0, "y_min": 28.0, "y_max": 30.0, "z_min": 10.0, "z_max": 12.0},
                "analytic_geometry": {"radius_mm": 2.0, "axis_origin_mm": [0.0, 28.0, 10.0], "axial_range_mm": [0.0, 80.0]}
            }
        ]);
        let analysis = json!({
            "bounding_box": bbox,
            "volume": 57_000.0,
            "faces": faces,
            "holes": [],
            "pockets": [],
            "slots": []
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let body = json!({
            "id": "test-r2-plate-round",
            "process_type": "cnc_milling",
            "material": "Aluminium",
            "bounding_box": bbox,
            "geometry_data": {
                "step_sha256": "plater2",
                "bounding_box": bbox,
                "volume": 57_000.0,
                "node_configs": {
                    "__body__": {"process": "cnc_milling", "material_family": "aluminium_6061"}
                },
                "machining_part_analysis": {
                    "__body__": {
                        "node_id": "__body__",
                        "source_sha256": "plater2",
                        "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                        "analysis_sha256": analysis_sha256,
                        "analysis": analysis
                    }
                }
            }
        });
        let cutters = OwnedCutters {
            items: vec![
                json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 35.0, "source": "owned"}),
                json!({"id": "crm-r2", "category": "corner_rounding_mill", "diameter_mm": 10.0, "radius_mm": 2.0, "flute_mm": 8.0, "reach_mm": 20.0, "source": "owned"}),
            ],
            not_assembled: vec![],
            context: None,
        };

        let engine: crate::cnc_stock::CncStockBlankFn = std::sync::Arc::new(|_, _, _| Ok(None));
        let plan = crate::cnc_stock::with_planning_engine(engine, || {
            MachiningGeometryPlanBuilder.build(&body, Some("__body__"), Some(&cutters), "")
        })
        .expect("build machining plan");
        let eb = plan
            .operations
            .iter()
            .find(|op| op.operation_type == "edge_break")
            .expect("ready R2 corner-rounding mill must remain an edge_break");
        assert_eq!(eb.status, "ready");
        assert_eq!(get_str(&eb.params, "face_selector"), Some(">Z"));
        assert!(
            !plan.operations.iter().any(|op| get_str(&op.params, "approach") == Some("side_corner")),
            "ready corner-rounding mill must NOT trigger side_corner fallback"
        );
    }
}
