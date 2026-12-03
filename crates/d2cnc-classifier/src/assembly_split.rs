//! Split an assembly STEP file into its solids and match them to D2O's part nodes (`classify_assembly_v1`).

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};

use regex::bytes::Regex as BytesRegex;
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::GProp::GProp_GProps;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::Interface::Interface_Static;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer};
use sc_occ::TopAbs::TopAbs_SOLID;
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_round, IndexMap, JsonMap, MonotonicTimer, Value};
use sha2::{Digest, Sha256};

use crate::geometry_loader::GeometryLoadError;

pub const SCHEMA_VERSION: &str = "classify-assembly/v1";
pub const CAPABILITY: &str = "classify_assembly_v1";
pub const VOLUME_TOLERANCE: f64 = 1e-4;
pub const CENTROID_TOLERANCE: f64 = 1e-3;
pub const FIXED_TIME_STAMP: &str = "2000-01-01T00:00:00";

static _WRITER_LOCK: Mutex<()> = Mutex::new(());
static _TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

fn time_stamp_re() -> &'static BytesRegex {
    static RE: OnceLock<BytesRegex> = OnceLock::new();
    RE.get_or_init(|| {
        BytesRegex::new(r"(FILE_NAME\s*\(\s*'(?:[^']|'')*'\s*,\s*')[^']*(')").unwrap()
    })
}

fn product_count_re() -> &'static BytesRegex {
    static RE: OnceLock<BytesRegex> = OnceLock::new();
    RE.get_or_init(|| BytesRegex::new(r"('Open CASCADE STEP translator \d+\.\d+) \d+'").unwrap())
}

fn product_name_re() -> &'static BytesRegex {
    static RE: OnceLock<BytesRegex> = OnceLock::new();
    RE.get_or_init(|| BytesRegex::new(r"'Open CASCADE STEP translator \d+\.\d+ \d+'").unwrap())
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AssemblyInputError(pub String);

impl std::fmt::Display for AssemblyInputError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for AssemblyInputError {}

pub struct Solid {
    pub index: usize,
    pub volume_mm3: f64,
    pub centroid_mm: (f64, f64, f64),
    pub bbox_mm: (f64, f64, f64, f64, f64, f64),
    pub step_bytes: Vec<u8>,
    pub data_sha256: String,
    pub shape: Option<TopoDS_Shape>,
}

struct TempDirGuard(PathBuf);
impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn sha256_hex(data: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(data);
    hex::encode(hasher.finalize())
}

fn dist3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    // Python math.dist (CPython vector_norm), not sqrt(dx*dx + dy*dy + dz*dz).
    sc_py::py_dist(&[a.0, a.1, a.2], &[b.0, b.1, b.2])
}

// py: classifier/assembly_split.py::parse_nodes @ 8165f174d424
pub fn parse_nodes(
    value: Option<&Value>,
) -> Result<Vec<JsonMap<String, Value>>, AssemblyInputError> {
    let val = match value {
        None | Some(Value::Null) => {
            return Err(AssemblyInputError(
                "nodes is required: a JSON list of part nodes".to_string(),
            ));
        }
        Some(Value::String(s)) if s.is_empty() => {
            return Err(AssemblyInputError(
                "nodes is required: a JSON list of part nodes".to_string(),
            ));
        }
        Some(v) => v,
    };
    let parsed_val: Value = if val.is_array() {
        val.clone()
    } else {
        let text = match val {
            Value::String(s) => s.clone(),
            other => other.to_string(),
        };
        serde_json::from_str(&text)
            .map_err(|_| AssemblyInputError("nodes must be a JSON list".to_string()))?
    };
    let Some(nodes) = parsed_val.as_array() else {
        return Err(AssemblyInputError(
            "nodes must be a JSON list with at least one node".to_string(),
        ));
    };
    if nodes.is_empty() {
        return Err(AssemblyInputError(
            "nodes must be a JSON list with at least one node".to_string(),
        ));
    }
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut parsed: Vec<JsonMap<String, Value>> = Vec::new();
    for (position, node_val) in nodes.iter().enumerate() {
        let where_ = format!("nodes[{position}]");
        let Some(node) = node_val.as_object() else {
            return Err(AssemblyInputError(format!("{where_} must be an object")));
        };
        let Some(node_id) = node
            .get("node_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            return Err(AssemblyInputError(format!(
                "{where_}.node_id must be a non-empty string"
            )));
        };
        if !seen.insert(node_id.to_string()) {
            let repr = if node_id.contains('\'') && !node_id.contains('"') {
                format!("\"{node_id}\"")
            } else {
                format!("'{}'", node_id.replace('\\', "\\\\").replace('\'', "\\'"))
            };
            return Err(AssemblyInputError(format!(
                "{where_}.node_id {repr} is not unique"
            )));
        }
        let volume = _number(node.get("volume_mm3"), &format!("{where_}.volume_mm3"))?;
        if volume <= 0.0 {
            return Err(AssemblyInputError(format!(
                "{where_}.volume_mm3 must be positive"
            )));
        }
        let centroid = _numbers(node.get("centroid_mm"), 3, &format!("{where_}.centroid_mm"))?;
        let bbox = _numbers(node.get("bbox_mm"), 6, &format!("{where_}.bbox_mm"))?;
        if (0..3).any(|axis| bbox[axis + 3] < bbox[axis]) {
            return Err(AssemblyInputError(format!(
                "{where_}.bbox_mm must be [xmin, ymin, zmin, xmax, ymax, zmax]"
            )));
        }
        let mut entry = JsonMap::new();
        entry.insert("node_id".to_string(), Value::String(node_id.to_string()));
        entry.insert("volume_mm3".to_string(), Value::from(volume));
        entry.insert("centroid_mm".to_string(), serde_json::json!(centroid));
        entry.insert("bbox_mm".to_string(), serde_json::json!(bbox));
        for key in ["metadata", "bend_plan"] {
            if let Some(v) = node.get(key) {
                if !v.is_null() {
                    if !v.is_object() {
                        return Err(AssemblyInputError(format!(
                            "{where_}.{key} must be a JSON object"
                        )));
                    }
                    entry.insert(key.to_string(), v.clone());
                }
            }
        }
        parsed.push(entry);
    }
    Ok(parsed)
}

// py: classifier/assembly_split.py::_number @ 0230334c2f49
pub fn _number(value: Option<&Value>, where_: &str) -> Result<f64, AssemblyInputError> {
    let Some(v) = value else {
        return Err(AssemblyInputError(format!(
            "{where_} must be a finite number"
        )));
    };
    if v.is_boolean() {
        return Err(AssemblyInputError(format!(
            "{where_} must be a finite number"
        )));
    }
    let Some(num) = v.as_f64().or_else(|| v.as_i64().map(|i| i as f64)) else {
        return Err(AssemblyInputError(format!(
            "{where_} must be a finite number"
        )));
    };
    if !num.is_finite() {
        return Err(AssemblyInputError(format!(
            "{where_} must be a finite number"
        )));
    }
    Ok(num)
}

// py: classifier/assembly_split.py::_numbers @ da1a4791c008
pub fn _numbers(
    value: Option<&Value>,
    count: usize,
    where_: &str,
) -> Result<Vec<f64>, AssemblyInputError> {
    let Some(arr) = value.and_then(Value::as_array) else {
        return Err(AssemblyInputError(format!(
            "{where_} must be a list of {count} numbers"
        )));
    };
    if arr.len() != count {
        return Err(AssemblyInputError(format!(
            "{where_} must be a list of {count} numbers"
        )));
    }
    let mut out = Vec::with_capacity(count);
    for (index, item) in arr.iter().enumerate() {
        out.push(_number(Some(item), &format!("{where_}[{index}]"))?);
    }
    Ok(out)
}

// py: classifier/assembly_split.py::read_solids @ c762754a5f4a
pub fn read_solids(path: &Path) -> Result<Vec<Solid>, GeometryLoadError> {
    let mut reader = STEPControl_Reader::new();
    let status = reader
        .ReadFile(&path.to_string_lossy())
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    if status != IFSelect_RetDone {
        return Err(GeometryLoadError::ReadError(
            "OpenCASCADE could not read this STEP file".to_string(),
        ));
    }
    let roots = reader
        .TransferRoots()
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    if roots <= 0 {
        return Err(GeometryLoadError::ReadError(
            "STEP file did not contain transferable geometry".to_string(),
        ));
    }
    let shape = reader
        .OneShape()
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    if shape.IsNull() {
        return Err(GeometryLoadError::ReadError(
            "STEP file contained an empty shape".to_string(),
        ));
    }
    let mut solids: Vec<Solid> = Vec::new();
    let mut explorer = TopExp_Explorer::new(&shape, TopAbs_SOLID)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    while explorer.More() {
        let solid = explorer
            .Current()
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let mut props = GProp_GProps::new();
        let _ = brepgprop::VolumeProperties(&solid, &mut props);
        let centre = props
            .CentreOfMass()
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let mut b = Bnd_Box::new();
        let _ = brepbndlib::Add_with(&solid, &mut b, false);
        let bbox = if !b.IsVoid() {
            b.Get().unwrap_or((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        } else {
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        };
        solids.push(Solid {
            index: solids.len(),
            volume_mm3: props.Mass().abs(),
            centroid_mm: (centre.X(), centre.Y(), centre.Z()),
            bbox_mm: bbox,
            step_bytes: Vec::new(),
            data_sha256: String::new(),
            shape: Some(solid),
        });
        explorer.Next();
    }
    Ok(solids)
}

// py: classifier/assembly_split.py::export_solid @ 832385d0d511
pub fn export_solid(shape: &TopoDS_Shape) -> Result<Vec<u8>, String> {
    let _guard = _WRITER_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    let mut writer = STEPControl_Writer::new();
    let previous_unit =
        Interface_Static::CVal("write.step.unit").unwrap_or_else(|_| "MM".to_string());
    let export_result: Result<Vec<u8>, String> = (|| {
        if !Interface_Static::SetCVal("write.step.unit", "MM").unwrap_or(false) {
            return Err("Cannot set STEP export units to millimetres".to_string());
        }
        let _ = writer.SetModelLengthUnits(1.0, 1.0);
        let t_status = writer
            .Transfer(shape, STEPControl_AsIs)
            .map_err(|e| e.to_string())?;
        if t_status != IFSelect_RetDone {
            return Err("Cannot transfer the part to STEP".to_string());
        }
        writer
            .write_to_bytes("part.step")
            .map_err(|e| e.to_string())
    })();
    let _ = Interface_Static::SetCVal("write.step.unit", &previous_unit);
    let data = export_result?;
    let ts_rep: Vec<u8> = [b"${1}" as &[u8], FIXED_TIME_STAMP.as_bytes(), b"${2}"].concat();
    let data1 = time_stamp_re().replacen(&data, 1, ts_rep.as_slice());
    let data2 = product_count_re().replacen(&data1, 2, &b"${1} 1'"[..]);
    Ok(data2.into_owned())
}

// py: classifier/assembly_split.py::data_section_sha256 @ a0f956389e84
pub fn data_section_sha256(data: &[u8]) -> String {
    let needle = b"\nDATA;";
    let section = match data.windows(needle.len()).position(|w| w == needle) {
        Some(pos) => &data[pos + 1..],
        None => data,
    };
    let normalized = product_name_re().replace_all(section, &b"'Open CASCADE STEP translator'"[..]);
    sha256_hex(&normalized)
}

// py: classifier/assembly_split.py::_diagonal @ 6a0fa7887c2c
pub fn _diagonal(bbox: &[f64]) -> f64 {
    dist3((bbox[0], bbox[1], bbox[2]), (bbox[3], bbox[4], bbox[5]))
}

// py: classifier/assembly_split.py::match_nodes @ c36527248845
pub fn match_nodes(
    nodes: &[JsonMap<String, Value>],
    solids: &[&Solid],
) -> (IndexMap<String, usize>, Vec<JsonMap<String, Value>>) {
    let mut matched: IndexMap<String, usize> = IndexMap::new();
    let mut unmatched: Vec<JsonMap<String, Value>> = Vec::new();
    let mut used: BTreeSet<usize> = BTreeSet::new();
    for node in nodes {
        let node_id = node
            .get("node_id")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string();
        let node_vol = node
            .get("volume_mm3")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let node_centroid: (f64, f64, f64) = node
            .get("centroid_mm")
            .and_then(Value::as_array)
            .map(|a| {
                (
                    a[0].as_f64().unwrap_or(0.0),
                    a[1].as_f64().unwrap_or(0.0),
                    a[2].as_f64().unwrap_or(0.0),
                )
            })
            .unwrap_or((0.0, 0.0, 0.0));
        let node_bbox: Vec<f64> = node
            .get("bbox_mm")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_f64).collect())
            .unwrap_or_else(|| vec![0.0; 6]);
        let diagonal = _diagonal(&node_bbox).max(1e-9);
        let candidates: Vec<&Solid> = solids
            .iter()
            .copied()
            .filter(|solid| {
                (solid.volume_mm3 - node_vol).abs()
                    <= VOLUME_TOLERANCE * solid.volume_mm3.max(node_vol)
                    && dist3(solid.centroid_mm, node_centroid) <= CENTROID_TOLERANCE * diagonal
            })
            .collect();
        if candidates.is_empty() {
            let mut row = JsonMap::new();
            row.insert("node_id".to_string(), Value::String(node_id));
            row.insert("reason".to_string(), Value::String("no_solid".to_string()));
            row.insert(
                "message".to_string(),
                Value::String(
                    "No solid of the file has the volume and the centroid of this node."
                        .to_string(),
                ),
            );
            unmatched.push(row);
            continue;
        }
        let distinct_hashes: BTreeSet<&str> =
            candidates.iter().map(|s| s.data_sha256.as_str()).collect();
        if distinct_hashes.len() > 1 {
            let mut row = JsonMap::new();
            row.insert("node_id".to_string(), Value::String(node_id));
            row.insert("reason".to_string(), Value::String("ambiguous".to_string()));
            row.insert(
                "message".to_string(),
                Value::String(
                    "More than one different solid has the volume and the centroid of this node."
                        .to_string(),
                ),
            );
            row.insert("solid_count".to_string(), Value::from(candidates.len()));
            unmatched.push(row);
            continue;
        }
        let chosen = candidates
            .iter()
            .copied()
            .find(|s| !used.contains(&s.index))
            .unwrap_or(candidates[0]);
        used.insert(chosen.index);
        matched.insert(node_id, chosen.index);
    }
    (matched, unmatched)
}

// py: classifier/assembly_split.py::split_assembly @ 7bdd77016869
pub fn split_assembly(
    path: &Path,
    nodes: &[JsonMap<String, Value>],
    out_dir: &Path,
) -> Result<JsonMap<String, Value>, String> {
    let started = MonotonicTimer::now();
    let mut solids = read_solids(path).map_err(|e| e.to_string())?;
    let read_seconds = started.elapsed().as_secs_f64();
    std::fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    let needed = _near_solids(nodes, &solids);
    for solid in &mut solids {
        if needed.contains(&solid.index) {
            if let Some(shape) = solid.shape.as_ref() {
                solid.step_bytes = export_solid(shape)?;
                solid.data_sha256 = data_section_sha256(&solid.step_bytes);
            }
        }
    }
    let needed_refs: Vec<&Solid> = solids
        .iter()
        .filter(|s| needed.contains(&s.index))
        .collect();
    let (matched, unmatched) = match_nodes(nodes, &needed_refs);
    let mut result_nodes = JsonMap::new();
    for (node_id, index) in matched {
        let solid = &solids[index];
        let file_name = format!("{}.step", solid.data_sha256);
        let file_path = out_dir.join(&file_name);
        if !file_path.exists() {
            std::fs::write(&file_path, &solid.step_bytes).map_err(|e| e.to_string())?;
        }
        let mut entry = JsonMap::new();
        entry.insert("file".to_string(), Value::String(file_name));
        entry.insert(
            "sha256".to_string(),
            Value::String(sha256_hex(&solid.step_bytes)),
        );
        entry.insert(
            "data_sha256".to_string(),
            Value::String(solid.data_sha256.clone()),
        );
        entry.insert("solid_index".to_string(), Value::from(index));
        result_nodes.insert(node_id, Value::Object(entry));
    }
    let mut out = JsonMap::new();
    out.insert("solid_count".to_string(), Value::from(solids.len()));
    out.insert("nodes".to_string(), Value::Object(result_nodes));
    out.insert(
        "unmatched".to_string(),
        Value::Array(unmatched.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "read_seconds".to_string(),
        Value::from(py_round(read_seconds, 6)),
    );
    out.insert(
        "seconds".to_string(),
        Value::from(py_round(started.elapsed().as_secs_f64(), 6)),
    );
    Ok(out)
}

// py: classifier/assembly_split.py::_near_solids @ 82420c9e5bd2
pub fn _near_solids(nodes: &[JsonMap<String, Value>], solids: &[Solid]) -> BTreeSet<usize> {
    let mut near: BTreeSet<usize> = BTreeSet::new();
    for node in nodes {
        let node_vol = node
            .get("volume_mm3")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let node_centroid: (f64, f64, f64) = node
            .get("centroid_mm")
            .and_then(Value::as_array)
            .map(|a| {
                (
                    a[0].as_f64().unwrap_or(0.0),
                    a[1].as_f64().unwrap_or(0.0),
                    a[2].as_f64().unwrap_or(0.0),
                )
            })
            .unwrap_or((0.0, 0.0, 0.0));
        let node_bbox: Vec<f64> = node
            .get("bbox_mm")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_f64).collect())
            .unwrap_or_else(|| vec![0.0; 6]);
        let diagonal = _diagonal(&node_bbox).max(1e-9);
        for solid in solids {
            if (solid.volume_mm3 - node_vol).abs()
                <= VOLUME_TOLERANCE * solid.volume_mm3.max(node_vol)
                && dist3(solid.centroid_mm, node_centroid) <= CENTROID_TOLERANCE * diagonal
            {
                near.insert(solid.index);
            }
        }
    }
    near
}
