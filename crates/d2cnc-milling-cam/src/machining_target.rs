//! 1:1 Rust port of `backend/app/services/machining_target.py` (151 lines, 5 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! Registered STEP inputs and SubCAD nominal comparison for the final machining result.
//! The file store reads stay outside: `registered_file_problem` and `target_snapshot` take them as closures.
//! `file_part_shape` reads the parts with the OCCT document of `d2cnc_cad` (the shape needs the feature `occt`).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_surface_extraction::CqShape;
use crate::shared::prelude::*;
use regex::Regex;
use std::cell::RefCell;
use std::sync::{Arc, OnceLock};

/// The part shapes of the last STEP files that this process read, by the SHA-256 of the file (d2o#2060).
pub const FILE_SHAPES_KEPT: usize = 2;

thread_local! {
    /// `_file_shapes`: the documents of the last files read (one cache for each thread, sharing the
    /// process-wide `Arc<OcctDocument>` from `d2cnc_cad::DocumentCache` instead of re-parsing per thread).
    static FILE_SHAPES: RefCell<IndexMap<String, Arc<d2cnc_cad::OcctDocument>>> = RefCell::new(IndexMap::new());
}

/// Drop any thread-local `OcctDocument` references cached on the current thread (e.g. at the end of a
/// `spawn_blocking` milling job so idle pool threads do not pin evicted documents in RAM).
pub fn clear_file_shapes_cache() {
    FILE_SHAPES.with(|cell| cell.borrow_mut().clear());
}

/// `shape.translate(cq.Vector(x, y, z))`: a moved copy (BRepBuilderAPI_Transform with copy, as cadquery).
fn translated(shape: &CqShape, offset: [f64; 3]) -> ScResult<CqShape> {
    rotated_and_translated(shape, None, offset)
}

/// Apply optional machining-frame rotation `R` followed by translation `offset` (`p -> R*p + offset`)
/// in a single `BRepBuilderAPI_Transform`, avoiding two full SolidCore body copies + `to_record` exports.
fn rotated_and_translated(
    shape: &CqShape,
    rotation: Option<&crate::machining_frame::Rows>,
    offset: [f64; 3],
) -> ScResult<CqShape> {
    #[cfg(feature = "solidcore")]
    {
        use d2cnc_cad::sc_occ::gp::{gp_Trsf, gp_Vec};
        use d2cnc_cad::sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform;
        let wrapped = shape.wrapped.as_ref().ok_or_else(|| ScError::ValueError("The part shape is empty.".into()))?;
        let mut trsf = gp_Trsf::new();
        if let Some([r0, r1, r2]) = rotation {
            trsf.SetValues(
                r0[0], r0[1], r0[2], offset[0],
                r1[0], r1[1], r1[2], offset[1],
                r2[0], r2[1], r2[2], offset[2],
            )
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        } else {
            trsf.SetTranslation(&gp_Vec::new(offset[0], offset[1], offset[2]))
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        }
        // Use zero-copy `TopLoc_Location` placement (`copy = false`): `sc-occ` applies `location`
        // across meshing, bounding boxes, surface queries, and booleans without paying for a full
        // SolidCore `Body::copy + transform + to_record` rebuild (which took 4-70s on complex parts).
        let mut moved =
            BRepBuilderAPI_Transform::new(wrapped, &trsf, false).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let result = moved.Shape().map_err(|e| ScError::RuntimeError(e.to_string()))?;
        return Ok(CqShape { wrapped: Some(result), ..CqShape::default() });
    }
    #[cfg(not(feature = "solidcore"))]
    {
        let _ = (shape, rotation, offset);
        Err(ScError::RuntimeError("OCCT is not built in (feature occt).".into()))
    }
}

// py: backend/app/services/machining_target.py::file_part_shape @ 034b2a4e707f
/// The shape of one part of a STEP file (`node_id` None: the whole file of one part), from one read of the file
/// for all its parts. A ValueError when the part is not in the file. The cache keeps the OCCT document of the
/// file (Python keeps the dict of its part shapes); a read error is an Err and is not kept.
pub fn file_part_shape(contents: &[u8], node_id: Option<&str>, stored_ids: Option<&[String]>) -> ScResult<CqShape> {
    let key = sc_py::py_sha256_hex(contents);
    let found = FILE_SHAPES.with(|cell| {
        let mut shapes = cell.borrow_mut();
        let found = shapes.shift_remove(&key);
        if let Some(document) = &found {
            // `move_to_end`
            shapes.insert(key.clone(), document.clone());
        }
        found
    });
    let document = match found {
        Some(document) => document,
        None => {
            let read = match (node_id, stored_ids) {
                (Some(_), Some(ids)) => d2cnc_cad::OcctDocument::from_step_bytes_with_ids_cached(contents, ids),
                _ => d2cnc_cad::OcctDocument::from_step_bytes_cached(contents),
            };
            let document = read.map_err(|e| ScError::RuntimeError(e.to_string()))?;
            FILE_SHAPES.with(|cell| {
                let mut shapes = cell.borrow_mut();
                shapes.insert(key.clone(), document.clone());
                while shapes.len() > FILE_SHAPES_KEPT {
                    shapes.shift_remove_index(0);
                }
            });
            document
        }
    };
    let missing = || ScError::ValueError(format!("The STEP part {} is missing", node_id.unwrap_or("None")));
    #[cfg(feature = "solidcore")]
    {
        let shape = document.node_shape(node_id).map_err(|_| missing())?;
        return Ok(CqShape { wrapped: Some(shape), ..CqShape::default() });
    }
    #[cfg(not(feature = "solidcore"))]
    {
        let _ = document;
        Err(missing())
    }
}

/// `TargetSnapshot(identity, contents=None)`.
#[derive(Clone, Debug)]
pub struct TargetSnapshot {
    pub identity: Value,
    pub contents: Option<Vec<u8>>,
}

// py: backend/app/services/machining_target.py::_registered_key @ 81923a9e7b39
/// (storage key, expected SHA-256, (reason, status) when the registered STEP reference cannot be used).
pub fn _registered_key(geometry: &Value) -> (Option<String>, String, Option<(String, &'static str)>) {
    static SHA: OnceLock<Regex> = OnceLock::new();
    let key = or(get(geometry, "file_key"), get(geometry, "storage_key"));
    let expected = py_str(or(get(geometry, "step_sha256"), &json!(""))).to_lowercase();
    let key = match key.as_str() {
        Some(key) if !key.is_empty() => key.to_string(),
        _ => {
            let reason = "The registered STEP file is unavailable. The required part cannot be compared.";
            return (None, expected, Some((reason.into(), "unavailable")));
        }
    };
    // PurePosixPath parts: empty and "." parts are dropped, ".." stays.
    let parts: Vec<&str> = key.split('/').filter(|part| !part.is_empty() && *part != ".").collect();
    let absolute = key.starts_with('/');
    if absolute
        || parts.iter().any(|part| *part == ".." || *part == ".")
        || key.contains('\\')
        || key.contains(':')
        || key.contains('\0')
    {
        return (Some(key), expected, Some(("The required STEP file has an invalid storage reference.".into(), "invalid")));
    }
    // `PurePosixPath.suffix`: the last part, from its last "." when the dot is neither the first nor the last character.
    let name = parts.last().copied().unwrap_or("");
    let suffix = match name.rfind('.') {
        Some(i) if 0 < i && i < name.len() - 1 => name[i..].to_lowercase(),
        _ => String::new(),
    };
    let sha = SHA.get_or_init(|| Regex::new(r"^[a-f0-9]{64}$").unwrap());
    if !(suffix == ".step" || suffix == ".stp") || !sha.is_match(&expected) {
        let reason = "The required part needs a registered STEP file and its SHA-256 identity.";
        return (Some(key), expected, Some((reason.into(), "unavailable")));
    }
    (Some(key), expected, None)
}

// py: backend/app/services/machining_target.py::registered_file_problem @ 64edab30c9a9
/// Why the file store does not give the registered STEP file of a part now (staff words), else None (d2o#2163
/// gap 2). `exists`: `private_storage.private_artifact_exists(key)`; an Err is a store fault with its text (the
/// Python log warning stays with the caller).
pub fn registered_file_problem(body: &Value, exists: &dyn Fn(&str) -> Result<bool, String>) -> Option<String> {
    let empty = json!({});
    let (key, _expected, problem) = _registered_key(or(get(body, "geometry_data"), &empty));
    if let Some((reason, _)) = problem {
        return Some(reason);
    }
    match exists(key.as_deref().unwrap_or("")) {
        Ok(true) => None,
        Ok(false) => Some("The registered STEP file is not in the file store.".into()),
        Err(error) => {
            Some(format!("The file store did not answer for the registered STEP file: {error}").chars().take(300).collect())
        }
    }
}

/// The result of a read of the registered STEP file (`target_snapshot`).
pub enum SnapshotRead {
    Contents(Vec<u8>),
    /// The path lies outside the file store root (`source_storage_root`).
    OutsideRoot,
    /// Any read error.
    Failed,
}

// py: backend/app/services/machining_target.py::target_snapshot @ b34155beea48
/// `read`: the read of the storage key (`get_private_artifact`, or the file under the keyword `source_storage_root`).
pub fn target_snapshot(body: &Value, node_id: &Value, read: &dyn Fn(&str) -> SnapshotRead) -> TargetSnapshot {
    let empty = json!({});
    let geometry = or(get(body, "geometry_data"), &empty);
    let (key, expected, problem) = _registered_key(geometry);
    let mut identity = Dict::new();
    identity.insert("node_id".into(), node_id.clone());
    identity.insert("expected_source_sha256".into(), json!(expected));
    identity.insert("units".into(), json!("mm"));
    let missing = |identity: &Dict, reason: &str, status: &str| {
        let mut out = identity.clone();
        out.insert("status".into(), json!(status));
        out.insert("reason".into(), json!(reason));
        TargetSnapshot { identity: Value::Object(out), contents: None }
    };
    if let Some((reason, status)) = problem {
        return missing(&identity, &reason, status);
    }
    let contents = match read(key.as_deref().unwrap_or("")) {
        SnapshotRead::Contents(contents) => contents,
        SnapshotRead::OutsideRoot => {
            return missing(&identity, "The required STEP file lies outside the registered file store.", "invalid");
        }
        SnapshotRead::Failed => {
            let reason = "The registered STEP file cannot be read. The required shape comparison is unavailable.";
            return missing(&identity, reason, "unavailable");
        }
    };
    let actual = sc_py::py_sha256_hex(&contents);
    identity.insert("actual_source_sha256".into(), json!(actual));
    if actual != expected {
        let reason = "The registered STEP contents changed. Reprocess the part before accepting its result.";
        return missing(&identity, reason, "invalid");
    }
    let mut ready = identity.clone();
    ready.insert("status".into(), json!("ready"));
    TargetSnapshot { identity: Value::Object(ready), contents: Some(contents) }
}

fn apply_part_frame_and_datum(
    shape: &CqShape,
    plan: &crate::machining_plan::MachiningGeometryPlan,
    geometry: &Value,
    node: Option<&str>,
) -> ScResult<CqShape> {
    let empty = json!({});
    let center = or(get(&plan.finished_envelope, "center_mm"), &empty);
    let mut values = [0.0; 3];
    for (index, axis) in ["x", "y", "z"].iter().enumerate() {
        match get(center, axis) {
            Value::Number(number) if number.as_f64().map_or(false, f64::is_finite) => values[index] = number.as_f64().unwrap(),
            _ => return Err(ScError::ValueError("The part has no CAD-to-part datum for level roughing.".into())),
        }
    }
    // A part turned or laid flat in its machining frame (#683, #1521): the solid turns with it, as the plan and its stock.
    let record = crate::machining_source_analysis::current_part_analysis(geometry, Some(node.unwrap_or("__body__")), None, None)?;
    let frame = crate::machining_frame::current_frame(record.as_deref().unwrap_or(&Value::Null))?;
    let rotation = if let Some(frame) = frame.filter(truthy) {
        let rot = crate::machining_frame::rows_of(get(&frame, "rotation"))
            .ok_or_else(|| ScError::ValueError("The machining frame has no rotation rows.".into()))?;
        Some(rot)
    } else {
        None
    };
    rotated_and_translated(shape, rotation.as_ref(), [-values[0], -values[1], -values[2]])
}

/// Fast path for multi-part assemblies when the isolated single-part STEP export
/// (`lathe-cam-inputs/{step_sha256}/{sha256(node_id)}.step`) is already cached:
/// parses only that single part solid instead of downloading & parsing the entire assembly STEP.
pub fn part_solid_from_isolated_step(
    part_step_bytes: &[u8],
    plan: &crate::machining_plan::MachiningGeometryPlan,
    body: &Value,
    node_id: Option<&str>,
) -> ScResult<CqShape> {
    let empty = json!({});
    let geometry = or(get(body, "geometry_data"), &empty);
    let node = node_id.filter(|node| !node.is_empty());
    let shape = file_part_shape(part_step_bytes, None, None)?;
    apply_part_frame_and_datum(&shape, plan, geometry, node)
}

// py: backend/app/services/machining_target.py::part_solid @ 15de7f788284
/// The required part solid in the SubCAD frame (turned into the machining frame of its part record, then moved by
/// minus the part box centre, as `nominal_result`): the target of level roughing and of the release program check.
/// A ValueError when the registered STEP or its datum is unavailable. `body` and `node_id` are keyword-only.
pub fn part_solid(
    snapshot: &TargetSnapshot,
    plan: &crate::machining_plan::MachiningGeometryPlan,
    body: &Value,
    node_id: Option<&str>,
) -> ScResult<CqShape> {
    let contents = match (&snapshot.contents, get_str(&snapshot.identity, "status")) {
        (Some(contents), Some("ready")) if !contents.is_empty() => contents,
        _ => {
            let fallback = json!("The registered STEP file of the part is unavailable.");
            return Err(ScError::ValueError(py_str(or(get(&snapshot.identity, "reason"), &fallback))));
        }
    };
    let empty = json!({});
    let geometry = or(get(body, "geometry_data"), &empty);
    let multi = crate::step_sorter_parts::is_multi_part(geometry);
    let node = node_id.filter(|node| !node.is_empty());
    if multi && node.is_none() {
        return Err(ScError::ValueError("Select one assembly part before level roughing.".into()));
    }
    // One read of the file for all its parts (`file_part_shape`); a placed OCCT shape is the part as its export.
    let ids = crate::step_sorter_parts::stored_part_ids(get(body, "geometry_data"));
    let shape = file_part_shape(contents, if multi { node_id } else { None }, ids.as_deref())?;
    apply_part_frame_and_datum(&shape, plan, geometry, node)
}
