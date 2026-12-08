//! 1:1 Rust port of `backend/app/services/milling_soft_jaws.py` (342 lines, 12 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The shapely shapes are the `Geom` of `milling_math_program::shp` (w3), so that `offset` and the pocket rule of the
//! mathematical generator take them as they are. The GEOS operations stay `todo!` in that module (requests-w3.md).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_math_program::shp::{self, exterior, interiors, rc, Geom, Identity, Pt};
use crate::milling_step_document::{geo, try_filter};
use crate::shared::shapely::{Cap, Geometry, Join, Origin};
use crate::milling_math_program::{levels, offset, polygons, MathematicalProgram, Path, Tool};
use crate::shared::prelude::*;

pub const EPS: f64 = 1e-6;
/// The material of the jaw blanks (aluminium) and its CNC group of the cutting data.
pub const JAW_MATERIAL_KEY: &str = "aluminum_6061";
pub const JAW_GROUP: &str = "CN-AL";
/// The free space round the part in the pocket, a side (mm), when Setup has no value.
pub const ASSUMED_CLEARANCE_MM: f64 = 0.1;
/// The spacer between the two jaws while the pocket is cut (mm).
pub const JAW_GAP_MM: f64 = 2.0;
/// The least blank material that stays behind the pocket and at its closed ends (mm).
pub const JAW_WALL_MM: f64 = 2.0;
/// The rapid speed of a mill without its value (mm/min), named as assumed.
pub const ASSUMED_RAPID_MM_MIN: f64 = 10000.0;
/// Material of less than this area (mm²) is a chord error of the polygons.
pub const AREA_EPS: f64 = 1e-3;
pub const NOT_PLANNED: &str = "We have no plan yet to cut the soft jaw pocket for this setup.";

// Calls of other modules (pending-calls-w1.md).
fn call_cutting_seed_group(group: &str) -> ScResult<Value> {
    let seed = crate::cutting_data_model::milling_cutting_data_seed();
    match get(&seed, "groups").get(group) {
        Some(found) => Ok(found.clone()),
        None => Err(ScError::key_error(format!("'{group}'"))),
    }
}
/// The cutter list as the caller gives it: an `OwnedCutters` keeps its not-assembled cutters and its context.
fn call_cutters_for_material(cutters: crate::milling_hole_methods::CutterList<'_>, key: &str) -> Option<Vec<Value>> {
    let owned = cutters.owned();
    crate::milling_hole_methods::cutters_for_material(Some(&owned), Some(key)).map(|found| found.items)
}
fn call_roughing_kind(tool: &Value) -> Option<String> {
    crate::milling_roughing::kind(tool).as_str().map(str::to_string)
}
fn call_cutting_for_group(cutting: &Value, group: &str) -> ScResult<(Value, Vec<String>)> {
    Ok(crate::milling_roughing::cutting_for_group(if cutting.is_null() { None } else { Some(cutting) }, Some(group)))
}
fn call_machine_values(machine: &Value) -> Value {
    crate::milling_cutting_data::machine_values(if machine.is_null() { None } else { Some(machine) }).clone()
}
fn call_machine_value(values: &Value, path: &[&str]) -> Option<f64> {
    crate::machine_reach::machine_value(values, path)
}
fn call_flute(cutter: &Value) -> Option<f64> {
    crate::milling_end_mill_rule::flute(cutter)
}
fn call_reach(cutter: &Value) -> Option<f64> {
    crate::milling_end_mill_rule::reach(cutter)
}
fn call_fits(cutter: &Value, wall: f64, depth: Option<f64>) -> bool {
    crate::milling_end_mill_rule::fits(cutter, wall, depth, None)
}
/// `resolve(tool, cutting, operation=operation, machine=machine)`: (feed_mm_min, rpm), or None.
fn call_resolve(tool: &Value, cutting: &Value, operation: &str, machine: &Value) -> ScResult<Option<(f64, f64)>> {
    let args = crate::milling_cutting_data::ResolveArgs {
        operation,
        machine: if machine.is_null() { None } else { Some(machine) },
        ..Default::default()
    };
    let found = crate::milling_cutting_data::resolve(
        if tool.is_null() { None } else { Some(tool) },
        if cutting.is_null() { None } else { Some(cutting) },
        args,
    )?;
    Ok(found.map(|feeds| (feeds.feed_mm_min, feeds.rpm)))
}
fn call_best_cutter_when_needed(cutters: &[Value], depth: f64, material: &str) -> ScResult<Value> {
    let found = crate::milling_catalogue::best_cutter(
        cutters, Some(material), depth, None, true, 1.0, Some(crate::milling_catalogue::WHEN_NEEDED),
    )?;
    Ok(found.unwrap_or(Value::Null))
}
/// `MathematicalProgram.__new__(MathematicalProgram)` with only `cutting` and `machine` set.
fn call_bare_program(cutting: &Value, machine: &Value) -> MathematicalProgram {
    MathematicalProgram::bare(cutting, machine)
}


fn req<'a>(value: &'a Value, key: &str) -> ScResult<&'a Value> {
    value.get(key).ok_or_else(|| ScError::key_error(format!("'{key}'")))
}

fn g(x: f64) -> String {
    sc_py::py_format("g", x).unwrap_or_else(|_| py_float_repr(x))
}

fn pmax(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

// py: backend/app/services/milling_soft_jaws.py::_number @ 4ead4d6826e1
pub fn _number(value: &Value) -> Option<f64> {
    let number = py_float(value).ok()?;
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/milling_soft_jaws.py::jaw_tools @ 190e33f26302
pub fn jaw_tools(cutters: Option<crate::milling_hole_methods::CutterList<'_>>, rates: Option<&Value>, values: Option<&Value>) -> ScResult<Option<Value>> {
    let cutters = match cutters {
        None => return Ok(None),
        Some(c) => c,
    };
    let mills: Vec<Value> = call_cutters_for_material(cutters, JAW_MATERIAL_KEY)
        .unwrap_or_default()
        .into_iter()
        .filter(|cutter| call_roughing_kind(cutter).as_deref() == Some("end_mill") && _number(get(cutter, "diameter_mm")).is_some())
        .collect();
    let mut assumed: Vec<String> = vec![];
    let empty = json!({});
    let rates = rates.unwrap_or(&empty);
    let data = get(rates, "cutting_data");
    let groups = if is_dict(data) && is_dict(get(data, "groups")) { get(data, "groups") } else { &empty };
    let cutting = if is_dict(get(groups, JAW_GROUP)) {
        get(groups, JAW_GROUP).clone()
    } else {
        assumed.push("aluminium cutting data".into());
        call_cutting_seed_group(JAW_GROUP)?
    };
    let mut cutting = call_cutting_for_group(&cutting, JAW_GROUP)?.0;
    if let Some(map) = cutting.as_object_mut() {
        map.insert("_group".into(), json!(JAW_GROUP));
    }
    let clearance = match _number(get(rates, "soft_jaw_clearance_mm")) {
        Some(c) => c,
        None => {
            assumed.push("soft jaw pocket clearance".into());
            ASSUMED_CLEARANCE_MM
        }
    };
    let machine = call_machine_values(values.filter(|v| !v.is_null()).unwrap_or(&empty));
    let rapid = match call_machine_value(&machine, &["rapid_rate_mm_min"]) {
        Some(r) => r,
        None => {
            assumed.push("rapid speed".into());
            ASSUMED_RAPID_MM_MIN
        }
    };
    Ok(Some(json!({"cutters": mills, "cutting": cutting, "machine": machine, "clearance_mm": clearance,
        "rapid_mm_min": rapid, "assumed": assumed})))
}

// py: backend/app/services/milling_soft_jaws.py::_turned @ e766868ba28a
pub fn _turned(point: &[f64], rotation: i64) -> Pt {
    let (mut u, mut v) = (point[0], point[1]);
    for _ in 0..(rotation.rem_euclid(360) / 90) {
        let (nu, nv) = (-v, u);
        u = nu;
        v = nv;
    }
    (u, v)
}

// py: backend/app/services/milling_soft_jaws.py::grip_section @ 7ac32b36584b
pub fn grip_section(size: (f64, f64), outlines: Option<&[Value]>, depth: f64, height: f64, rotation: i64) -> ScResult<Geom> {
    let (su, sv) = if (rotation.rem_euclid(360) / 90) % 2 == 1 { (size.1, size.0) } else { size };
    let mut section = rc(shapely::box_(-su / 2.0, -sv / 2.0, su / 2.0, sv / 2.0, true)?);
    for outline in outlines.unwrap_or(&[]) {
        let reach = _number(get(outline, "depth_mm")).unwrap_or(0.0);
        let needed = if py_eq(get(outline, "from"), &json!("opposite")) { depth } else { height };
        let mut points: Vec<Pt> = vec![];
        for point in as_list(get(outline, "points")) {
            let mut values = vec![];
            for value in as_list(point).iter().take(2) {
                values.push(py_float(value)?);
            }
            if values.len() < 2 {
                return Err(ScError::value_error("not enough values to unpack (expected 2)"));
            }
            points.push(_turned(&values, rotation));
        }
        if reach + EPS < needed || points.len() < 3 {
            continue;
        }
        let shape = rc(rc(Geometry::polygon(&points, &[])?).buffer(0.0, (16) as i32, Cap::Round, Join::Round, 5.0)?);
        let cut = rc(section.intersection(&shape)?);
        if !shape.is_empty()? && cut.area()? > AREA_EPS {
            section = cut;
        }
    }
    if section.geom_type() != "Polygon" {
        // Two pieces of material in the band: the pocket holds each of them (their convex hull keeps one pocket).
        section = rc(section.convex_hull()?);
    }
    Ok(section)
}

/// One convex corner: the corner, its outward bisector and the (normal, beyond) pair of each of its two edges.
#[derive(Clone, Debug)]
pub struct Corner {
    pub corner: Pt,
    pub out: Pt,
    pub edges: [(Pt, Pt); 2],
}

// py: backend/app/services/milling_soft_jaws.py::_convex_corners @ f7a2c2ad60bb
pub fn _convex_corners(section: &Geom) -> ScResult<Vec<Corner>> {
    let mut ring = rc((section).orient(1.0)?).exterior_coords()?;
    ring.pop();
    let n = ring.len();
    let mut corners = vec![];
    for (index, point) in ring.iter().enumerate() {
        let before = ring[(index + n - 1) % n];
        let after = ring[(index + 1) % n];
        let a = (point.0 - before.0, point.1 - before.1);
        let b = (after.0 - point.0, after.1 - point.1);
        let (la, lb) = (py_hypot(a.0, a.1), py_hypot(b.0, b.1));
        if la < EPS || lb < EPS || a.0 * b.1 - a.1 * b.0 <= EPS * la * lb {
            continue;
        }
        let (a, b) = ((a.0 / la, a.1 / la), (b.0 / lb, b.1 / lb));
        let out = (a.0 - b.0, a.1 - b.1);
        let size = py_hypot(out.0, out.1);
        if size > EPS {
            // Counter-clockwise outline: the outward normal of an edge along (dx, dy) is (dy, -dx).
            corners.push(Corner {
                corner: *point,
                out: (out.0 / size, out.1 / size),
                edges: [((a.1, -a.0), a), ((b.1, -b.0), (-b.0, -b.1))],
            });
        }
    }
    Ok(corners)
}

// py: backend/app/services/milling_soft_jaws.py::_relief_ends @ d0d3a010a541
pub fn _relief_ends(corner: &Corner, radius: f64, clearance: f64) -> Vec<Pt> {
    let (x, y) = corner.corner;
    let inset = pmax(radius - clearance, 0.0);
    let mut slots: Vec<(f64, Pt)> = corner
        .edges
        .iter()
        .map(|(normal, beyond)| (beyond.1.abs(), (x - normal.0 * inset, y - normal.1 * inset)))
        .collect();
    slots.sort_by(|a, b| PyFloat(a.0).cmp(&PyFloat(b.0)));
    let mut found: Vec<Pt> = slots.into_iter().map(|(_, end)| end).collect();
    let out = corner.out;
    for share in [1.0, 0.5, 0.0] {
        found.push((x + out.0 * inset * share, y + out.1 * inset * share));
    }
    found
}

/// (the swept region, its centre region, the corner reliefs)
pub type CutRegion = (Geom, Geom, Vec<(Pt, Pt)>);

// py: backend/app/services/milling_soft_jaws.py::_cut_region @ 423c87a1b4e4
pub fn _cut_region(
    section: &Geom,
    pocket: &Geom,
    needed: &Geom,
    inner: &Geom,
    blanks: &Geom,
    radius: f64,
    clearance: f64,
    open_ends: bool,
    jaw_width: f64,
) -> ScResult<Option<CutRegion>> {
    let mut region = pocket.clone();
    if open_ends {
        // The pocket runs out at the blank ends: the end mill comes in from outside the blanks.
        let b = pocket.bounds()?;
        let (y0, y1) = (b.1, b.3);
        let run = 2.0 * radius + 2.0;
        region = geo::unary_union(&[
            pocket.clone(),
            rc(shapely::box_(-jaw_width / 2.0 - run, y0, -jaw_width / 2.0, y1, true)?),
            rc(shapely::box_(jaw_width / 2.0, y0, jaw_width / 2.0 + run, y1, true)?),
        ])?;
    }
    let centres = offset(&region, -radius)?;
    if centres.is_empty()? || polygons(&centres)?.is_empty() {
        return Ok(None);
    }
    let swept = offset(&centres, radius)?;
    if rc(rc(swept.intersection(blanks)?).difference(inner)?).area()? > AREA_EPS {
        return Ok(None);
    }
    let mut reliefs: Vec<(Pt, Pt)> = vec![];
    let missing = rc(needed.difference(&swept)?);
    if missing.area()? <= AREA_EPS {
        return Ok(Some((swept, centres, reliefs)));
    }
    let mut cuts = vec![swept.clone()];
    for corner in _convex_corners(section)? {
        let near = rc(missing.intersection(&rc(rc(Geometry::point(corner.corner.0, corner.corner.1)?).buffer(radius + clearance + 1.0, (16) as i32, Cap::Round, Join::Round, 5.0)?))?);
        if near.area()? <= AREA_EPS {
            continue;
        }
        for end in _relief_ends(&corner, radius, clearance) {
            let start = shapely::nearest_points(&centres, &Geometry::point(end.0, end.1)?)?.0;
            let start = (py_round(start.0, 4), py_round(start.1, 4));
            let end = (py_round(end.0, 4), py_round(end.1, 4));
            let distance = py_dist2(start, end);
            let shape = if distance > 1e-3 { rc(Geometry::line_string(&[start, end])?) } else { rc(Geometry::point(end.0, end.1)?) };
            let cut = offset(&shape, radius)?;
            if rc(near.difference(&cut)?).area()? <= AREA_EPS && rc(rc(cut.intersection(blanks)?).difference(inner)?).area()? <= AREA_EPS {
                reliefs.push((start, end));
                cuts.push(cut);
                break;
            }
        }
    }
    let swept = geo::unary_union(&cuts)?;
    if rc(needed.difference(&swept)?).area()? > AREA_EPS {
        return Ok(None);
    }
    Ok(Some((swept, centres, reliefs)))
}

// py: backend/app/services/milling_soft_jaws.py::_tool_record @ 206a2f6b8fea
pub fn _tool_record(cutter: &Value) -> ScResult<Value> {
    let assembly = py_str(or(get(cutter, "assembly_id"), get(cutter, "id")));
    let reach = call_reach(cutter);
    let source = if py_eq(get(cutter, "source"), &json!("catalogue")) || get(cutter, "owned") == &json!(false) {
        "catalogue"
    } else {
        "owned"
    };
    let mut record = json!({"assembly_id": assembly, "name": get(cutter, "name"),
        "diameter_mm": num_f(py_float(req(cutter, "diameter_mm")?)?),
        "flute_length_mm": call_flute(cutter), "reach_mm": reach, "stickout_mm": reach,
        "num_flutes": get(cutter, "flutes"), "holder_diameter_mm": _number(get(cutter, "holder_diameter_mm")),
        "holder_length_mm": _number(get(cutter, "holder_length_mm")), "source": source});
    if truthy(get(cutter, "catalogue_id")) {
        record["catalogue_id"] = get(cutter, "catalogue_id").clone();
    }
    Ok(record)
}

// py: backend/app/services/milling_soft_jaws.py::_moves @ ca4c2129073a
/// `Ok(Err(reason))` when the cutting data give no feed.
pub fn _moves(cutter: &Value, centres: &Geom, reliefs: &[(Pt, Pt)], depth: f64, tools: &Value) -> ScResult<Result<Value, String>> {
    let record = _tool_record(cutter)?;
    let row = json!({"assembly_id": record["assembly_id"], "diameter_mm": record["diameter_mm"], "tool_type": "flat_endmill",
        "flute_length_mm": record["flute_length_mm"], "num_flutes": record["num_flutes"],
        "stickout_mm": record["stickout_mm"], "name": record["name"], "owned": record["source"] == json!("owned"),
        "source": record["source"], "catalogue_id": get(&record, "catalogue_id"),
        "holder_diameter_mm": record["holder_diameter_mm"], "holder_length_mm": record["holder_length_mm"]});
    let mut planning = as_dict(cutter).cloned().unwrap_or_default();
    planning.insert("id".into(), record["assembly_id"].clone());
    planning.insert("assembly_id".into(), record["assembly_id"].clone());
    planning.insert("category".into(), json!("end_mill"));
    planning.insert("flute_mm".into(), record["flute_length_mm"].clone());
    planning.insert("reach_mm".into(), record["reach_mm"].clone());
    let planning = Value::Object(planning);
    let mut resolve_tool = planning.clone();
    resolve_tool["category"] = json!("flat_endmill");
    let cutting = req(tools, "cutting")?;
    let machine = req(tools, "machine")?;
    let feeds = match call_resolve(&resolve_tool, cutting, "mill", machine)? {
        None => {
            return Ok(Err(format!(
                "We have no cutting data in aluminium for the {} mm end mill of the soft jaw pocket.",
                g(py_float(&record["diameter_mm"])?)
            )))
        }
        Some(feeds) => feeds,
    };
    let generator = call_bare_program(cutting, machine);
    let tool = Tool { row, cutter: planning, feed: py_round(feeds.0, 1), rpm: py_round(feeds.1, 1) };
    let (tool, step, stepover) = generator.roughing(&tool, &json!({}), false)?;
    let safe = pmax(3.0, tool.radius()?);
    let (feed, rpm) = (tool.feed, tool.rpm);
    let mut path = Path::__init__("soft_jaw_pocket", ">Z", tool, safe)?;
    for z in levels(0.0, -depth, step)? {
        generator.raster(&mut path, centres, z, stepover, None)?;
        for (start, end) in reliefs {
            path.chain(&[*start, *end], z, false, None, None)?;
        }
    }
    let native = path.finish()?;
    let toolpath = req(&native, "toolpath")?;
    let rapid = py_float(req(tools, "rapid_mm_min")?)?;
    let seconds = crate::milling_program::toolpath_seconds(toolpath, rapid)?;
    let cutting_seconds = seconds.cutting_seconds;
    let rapid_seconds = seconds.rapid_seconds;
    let mut kept = crate::milling_program::_kept_toolpath(&native, toolpath);
    kept["cutting_seconds"] = num_f(py_round(cutting_seconds, 3));
    Ok(Ok(json!({"toolpath": kept, "record": record, "stepdown_mm": num_f(py_round(step, 3)),
        "stepover_mm": num_f(py_round(stepover, 3)), "feed_mm_min": num_f(feed), "spindle_rpm": num_f(rpm),
        "cutting_seconds": num_f(py_round(cutting_seconds, 1)), "rapid_seconds": num_f(py_round(rapid_seconds, 1))})))
}

// py: backend/app/services/milling_soft_jaws.py::_points @ e2ca0c2e9dc1
pub fn _points(shape: &Geometry) -> ScResult<Value> {
    let mut coords = shape.exterior_coords()?;
    coords.pop();
    Ok(Value::Array(coords.iter().map(|(x, y)| json!([num_f(py_round(*x, 3)), num_f(py_round(*y, 3))])).collect()))
}

// py: backend/app/services/milling_soft_jaws.py::pocket_plan @ 72fcc00499a8
pub fn pocket_plan(
    section: &Geom,
    depth: f64,
    jaw_width: f64,
    jaw_height: f64,
    thickness: f64,
    floor: f64,
    tools: Option<&Value>,
) -> ScResult<(Value, Option<Value>)> {
    let tools = match tools {
        None => return Ok((json!({"status": "not_planned", "reason": NOT_PLANNED}), None)),
        Some(t) => t,
    };
    let refused = |reason: String| Ok((json!({"status": "refused", "reason": reason}), None));
    let clearance = py_float(req(tools, "clearance_mm")?)?;
    let (x0, y0, x1, y1) = section.bounds()?;
    let middle = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let local = rc(section.translate(-middle.0, -middle.1)?);
    let width = y1 - y0;
    if width <= JAW_GAP_MM + EPS {
        return refused(format!("The part is {} mm wide across the jaws: soft jaws do not grip it.", g(width)));
    }
    if depth + floor > jaw_height + EPS {
        return refused(format!("The soft jaw pocket is {} mm deep: the jaws are {} mm high.", g(depth), g(jaw_height)));
    }
    let pocket = offset(&local, clearance)?;
    // The spacer between the jaws: each jaw takes the pocket half across up to the wall behind it.
    let gap = pmax(JAW_GAP_MM, py_round(2.0 * (width / 2.0 + clearance - (thickness - JAW_WALL_MM)), 3));
    if gap >= width - EPS {
        return refused(format!(
            "The part is {} mm wide across the jaws: the {} mm soft jaws do not grip it.",
            g(width),
            g(thickness)
        ));
    }
    let outer = gap / 2.0 + thickness;
    let blanks = geo::unary_union(&[
        rc(shapely::box_(-jaw_width / 2.0, gap / 2.0, jaw_width / 2.0, outer, true)?),
        rc(shapely::box_(-jaw_width / 2.0, -outer, jaw_width / 2.0, -gap / 2.0, true)?),
    ])?;
    let pb = pocket.bounds()?;
    let open_ends = pb.0 < -jaw_width / 2.0 + JAW_WALL_MM - EPS || pb.2 > jaw_width / 2.0 - JAW_WALL_MM + EPS;
    let reach_x = if open_ends { jaw_width / 2.0 + 1e3 } else { jaw_width / 2.0 - JAW_WALL_MM };
    let inner = rc(shapely::box_(-reach_x, -(outer - JAW_WALL_MM), reach_x, outer - JAW_WALL_MM, true)?);
    let needed = rc(local.intersection(&blanks)?);
    let mills: Vec<Value> =
        as_list(req(tools, "cutters")?).iter().filter(|cutter| call_fits(cutter, depth, Some(depth))).cloned().collect();
    if mills.is_empty() {
        return refused(format!("No end mill that we have or can buy cuts the {} mm deep soft jaw pocket.", g(depth)));
    }
    let mut diameters: Vec<f64> = vec![];
    for cutter in &mills {
        let d = py_float(req(cutter, "diameter_mm")?)?;
        if !diameters.iter().any(|x| *x == d) {
            diameters.push(d);
        }
    }
    diameters.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
    let mut regions: Vec<(f64, Option<CutRegion>)> = vec![];
    for diameter in diameters {
        let region = _cut_region(&local, &pocket, &needed, &inner, &blanks, diameter / 2.0, clearance, open_ends, jaw_width)?;
        regions.push((diameter, region));
    }
    let region_of = |d: f64| regions.iter().find(|(x, _)| *x == d).and_then(|(_, r)| r.clone());
    let mut able = vec![];
    for cutter in &mills {
        if region_of(py_float(req(cutter, "diameter_mm")?)?).is_some() {
            able.push(cutter.clone());
        }
    }
    if able.is_empty() {
        return refused(
            "No end mill that we have or can buy cuts the corners of the soft jaw pocket of this part outline.".into(),
        );
    }
    let chosen = call_best_cutter_when_needed(&able, depth, JAW_MATERIAL_KEY)?;
    let (swept, centres, reliefs) = region_of(py_float(req(&chosen, "diameter_mm")?)?)
        .ok_or_else(|| ScError::type_error("cannot unpack non-iterable NoneType object"))?;
    let moved = match _moves(&chosen, &centres, &reliefs, depth, tools)? {
        Err(reason) => return refused(reason),
        Ok(moved) => moved,
    };
    let mut moved = as_dict(&moved).cloned().unwrap_or_default();
    let record = moved.shift_remove("record").ok_or_else(|| ScError::key_error("'record'"))?;
    let toolpath = moved.shift_remove("toolpath").ok_or_else(|| ScError::key_error("'toolpath'"))?;
    // The checks of the release by geometry.
    let kept = rc(swept.intersection(&blanks)?).bounds()?;
    let behind = py_round(outer - pmax(kept.1.abs(), kept.3.abs()), 2);
    let cutting_seconds = py_float(req(&Value::Object(moved.clone()), "cutting_seconds")?)?;
    let rapid_seconds = py_float(req(&Value::Object(moved.clone()), "rapid_seconds")?)?;
    let diameter = record["diameter_mm"].clone();
    let mut plan = json!({
        "status": "planned", "offset_mm": [num_f(py_round(middle.0, 3)), num_f(py_round(middle.1, 3))],
        "section_mm": _points(&local.simplify(0.01, true)?)?, "outline_mm": _points(&pocket.simplify(0.01, true)?)?,
        "depth_mm": num_f(py_round(depth, 3)), "clearance_mm": clearance, "jaw_gap_mm": num_f(gap), "open_ends": open_ends,
        "pocket_size_mm": [num_f(py_round(pb.2 - pb.0, 2)), num_f(py_round(pb.3 - pb.1, 2))],
        "reliefs": reliefs.iter().map(|(start, end)| json!({"from_mm": [start.0, start.1], "to_mm": [end.0, end.1],
            "diameter_mm": diameter})).collect::<Vec<_>>(),
        "jaw_box_mm": {"x_min": -jaw_width / 2.0, "x_max": jaw_width / 2.0, "y_min": -outer, "y_max": outer,
                       "z_min": -jaw_height, "z_max": 0.0},
        "tool": record,
    });
    let map = plan.as_object_mut().unwrap();
    for (key, value) in moved {
        map.insert(key, value);
    }
    map.insert("seconds".into(), num_f(py_round(cutting_seconds + rapid_seconds, 1)));
    map.insert("assumed".into(), json!(as_list(get(tools, "assumed")).to_vec()));
    map.insert("checks".into(), json!({
        "stock_vs_step": {"result": "pass", "reason": format!(
            "The pocket holds the part outline with {} mm a side and leaves {} mm of the blanks behind it and {} mm under it.",
            g(clearance), g(behind), g(jaw_height - depth))},
        "collisions": {"result": "pass", "reason": format!(
            "The flutes and the reach of the end mill cut the {} mm pocket depth; the holder stays above the jaws.", g(depth))},
    }));
    Ok((plan, Some(toolpath)))
}

// py: backend/app/services/milling_soft_jaws.py::jaw_solids @ 8959d1f8bca2
pub fn jaw_solids(plan: &Value, hardware: &Value) -> ScResult<Vec<Value>> {
    let frame = req(plan, "jaw_box_mm")?;
    let n = |key: &str| -> ScResult<f64> { py_float(req(frame, key)?) };
    let (x0, x1, y0, y1, bottom) = (n("x_min")?, n("x_max")?, n("y_min")?, n("y_max")?, n("z_min")?);
    let thick_value = get(hardware, "jaw_thickness_mm");
    let thick = if truthy(thick_value) { py_float(thick_value)? } else { 25.0 };
    let f = num_f;
    Ok(vec![
        json!({"kind": "vise", "clamping": 1, "label": "vise bed", "box": [f(x0), f(x1), f(y0), f(y1), f(bottom - 20.0), f(bottom)]}),
        json!({"kind": "jaw", "clamping": 1, "label": "vise jaw", "box": [f(x0), f(x1), f(y1), f(y1 + thick), f(bottom), -1.0]}),
        json!({"kind": "jaw", "clamping": 1, "label": "vise jaw", "box": [f(x0), f(x1), f(y0 - thick), f(y0), f(bottom), -1.0]}),
    ])
}
