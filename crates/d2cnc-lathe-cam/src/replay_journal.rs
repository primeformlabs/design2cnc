//! Local OCC replay checkpoints; mismatched or corrupt evidence is never resumed.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use sc_occ::occt_version;
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepTools::breptools;
use sc_occ::TopTools::TopTools_FormatVersion_VERSION_1;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sha256_hex, JsonMap, ScError, ScResult, Value};

use crate::intended_contact::ASSOCIATION_SEMANTICS;
use crate::intermediate::_volume;
use crate::preparation::digest;
use crate::stock_boolean::boolean_digest;
use crate::thread_sweep::{verifier_digest, ReplayJournalLike};
use crate::work_dir::{unique_tag, write_json};

pub fn journal_digest() -> &'static str {
    "cdb344f5efe03597f70c77781a692832d2048742425e9e462e6b1fb0c5c5b252"
}

struct TempDirGuard(PathBuf);

impl TempDirGuard {
    fn new() -> ScResult<Self> {
        let dir = std::env::temp_dir().join(format!("sc-replay-{}", unique_tag()));
        fs::create_dir_all(&dir).map_err(|e| ScError::OsError(e.to_string()))?;
        Ok(Self(dir))
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    let v = v.ok_or_else(|| ScError::KeyError("missing number".to_string()))?;
    if v.is_boolean() {
        return Err(ScError::TypeError("expected number, got bool".to_string()));
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

fn strict_nonneg_int(v: Option<&Value>) -> Option<i64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    if let Some(i) = v.as_i64() {
        return (i >= 0).then_some(i);
    }
    if let Some(u) = v.as_u64() {
        return i64::try_from(u).ok();
    }
    None
}

// py: lathe_cam/replay_journal.py::write_shape @ b69d4a29a54b
pub fn write_shape(shape: &TopoDS_Shape, path: &Path) -> ScResult<()> {
    let path_str = path.to_string_lossy();
    let ok = breptools::WriteWithVersion(
        shape,
        &path_str,
        false,
        false,
        TopTools_FormatVersion_VERSION_1,
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !ok {
        return Err(ScError::ValueError(
            "Cannot serialize replay stock".to_string(),
        ));
    }
    Ok(())
}

// py: lathe_cam/replay_journal.py::shape_digest @ 51556a1f4ad7
pub fn shape_digest(shape: &TopoDS_Shape) -> ScResult<String> {
    let directory = TempDirGuard::new()?;
    let path = directory.path().join("shape.brep");
    write_shape(shape, &path)?;
    let bytes = fs::read(&path).map_err(|e| ScError::OsError(e.to_string()))?;
    Ok(py_sha256_hex(&bytes))
}

/// Per-operation journal. No journal is shared with independent NC replay.
pub struct ReplayJournal {
    pub path: PathBuf,
    pub context: Value,
    pub identity: Option<String>,
    pub message: String,
}

impl ReplayJournal {
    // py: lathe_cam/replay_journal.py::ReplayJournal.__init__ @ 95133233ec42
    pub fn __init__(path: impl AsRef<Path>, context: Value) -> ScResult<Self> {
        let path = path.as_ref().to_path_buf();
        fs::create_dir_all(&path).map_err(|e| ScError::OsError(e.to_string()))?;
        Ok(Self {
            path,
            context,
            identity: None,
            message: "No resumable checkpoint".to_string(),
        })
    }

    // py: lathe_cam/replay_journal.py::ReplayJournal.bind @ b4213dfb033e
    pub fn bind(
        &mut self,
        ir: &JsonMap<String, Value>,
        stock: &TopoDS_Shape,
        original: &TopoDS_Shape,
        fixtures: &[TopoDS_Shape],
        settings: &JsonMap<String, Value>,
    ) -> ScResult<()> {
        if self.identity.is_some() {
            return Ok(());
        }
        let mut code = JsonMap::new();
        code.insert(
            "replay_journal.py".to_string(),
            Value::String(journal_digest().to_string()),
        );
        code.insert(
            "thread_sweep.py".to_string(),
            Value::String(verifier_digest().to_string()),
        );
        code.insert(
            "intermediate.py".to_string(),
            Value::String(
                "c4f31c6ee2ce22ccc5561d76441723c67e053a1e87dc778350a0f083d02416f1".to_string(),
            ),
        );
        code.insert(
            "thread_motion.py".to_string(),
            Value::String(
                "ef6c0f567bbd771f51e40fd519a78361813ee9da77824c6989a43831efb09a08".to_string(),
            ),
        );
        code.insert(
            "stock_boolean.py".to_string(),
            Value::String(boolean_digest().to_string()),
        );
        code.insert(
            "radial_association".to_string(),
            Value::String(ASSOCIATION_SEMANTICS.to_string()),
        );

        let mut fixture_digests = Vec::with_capacity(fixtures.len());
        for f in fixtures {
            fixture_digests.push(Value::String(shape_digest(f)?));
        }

        let mut id_map = JsonMap::new();
        id_map.insert("context".to_string(), self.context.clone());
        id_map.insert("ir".to_string(), Value::Object(ir.clone()));
        id_map.insert("settings".to_string(), Value::Object(settings.clone()));
        id_map.insert(
            "original".to_string(),
            Value::String(shape_digest(original)?),
        );
        id_map.insert("incoming".to_string(), Value::String(shape_digest(stock)?));
        id_map.insert("fixtures".to_string(), Value::Array(fixture_digests));
        id_map.insert("code".to_string(), Value::Object(code));
        id_map.insert("kernel".to_string(), Value::String(occt_version()));
        self.identity = Some(digest(&Value::Object(id_map)));
        Ok(())
    }

    // py: lathe_cam/replay_journal.py::ReplayJournal.load @ f207f088a7ba
    pub fn load(&mut self) -> Option<(JsonMap<String, Value>, TopoDS_Shape)> {
        let attempt = (|| -> ScResult<(JsonMap<String, Value>, TopoDS_Shape)> {
            let text = fs::read_to_string(self.path.join("checkpoint.json"))
                .map_err(|e| ScError::OsError(e.to_string()))?;
            let data: JsonMap<String, Value> =
                serde_json::from_str(&text).map_err(|e| ScError::ValueError(e.to_string()))?;

            let data_id = data
                .get("identity")
                .ok_or_else(|| ScError::KeyError("identity".to_string()))?;
            let expected_id = self
                .identity
                .as_deref()
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null);
            if *data_id != expected_id {
                return Err(ScError::ValueError(
                    "source/setup/tool/motion/verifier identity changed".to_string(),
                ));
            }

            let payload = data
                .get("payload")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("payload".to_string()))?
                .clone();
            let stock_sha = data
                .get("stock_sha256")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("stock_sha256".to_string()))?;
            let brep_path = self.path.join(format!("{stock_sha}.brep"));
            let raw = fs::read(&brep_path).map_err(|e| ScError::OsError(e.to_string()))?;
            if py_sha256_hex(&raw) != stock_sha {
                return Err(ScError::ValueError("stock checksum changed".to_string()));
            }
            let expected_evidence = data
                .get("evidence_sha256")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("evidence_sha256".to_string()))?;
            let actual_evidence = digest(&Value::Array(vec![
                Value::Object(payload.clone()),
                Value::String(stock_sha.to_string()),
            ]));
            if actual_evidence != expected_evidence {
                return Err(ScError::ValueError("evidence checksum changed".to_string()));
            }

            let mut shape = TopoDS_Shape::new();
            let builder = BRep_Builder::new();
            let read_ok = breptools::Read(&mut shape, &brep_path.to_string_lossy(), &builder)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            if !read_ok {
                return Err(ScError::ValueError("unreadable stock".to_string()));
            }
            if shape.IsNull()
                || !BRepCheck_Analyzer::new(&shape)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?
                    .IsValid()
            {
                return Err(ScError::ValueError("invalid stock".to_string()));
            }

            let saved_vol = val_f64(payload.get("stock_volume_mm3"))?;
            if (_volume(&shape)? - saved_vol).abs() > 1e-6 {
                return Err(ScError::ValueError("stock volume changed".to_string()));
            }

            let phase = payload
                .get("phase")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("phase".to_string()))?;
            let cursor = strict_nonneg_int(payload.get("cursor"));
            if !matches!(phase, "return" | "next" | "complete" | "cut") || cursor.is_none() {
                return Err(ScError::ValueError("invalid cursor".to_string()));
            }
            if phase == "cut" {
                if strict_nonneg_int(payload.get("segment")).is_none() {
                    return Err(ScError::ValueError("invalid cut segment".to_string()));
                }
                if strict_nonneg_int(payload.get("feed_leg")).is_none() {
                    return Err(ScError::ValueError("invalid cut feed leg".to_string()));
                }
            }
            self.message = format!("Validated replay checkpoint: {phase} {}", cursor.unwrap());
            Ok((payload, shape))
        })();

        match attempt {
            Ok(pair) => Some(pair),
            Err(exc) => {
                self.message = format!("Checkpoint not resumed: {}", exc.message());
                None
            }
        }
    }

    // py: lathe_cam/replay_journal.py::ReplayJournal.save @ 1ddf7b46a81d
    pub fn save(
        &mut self,
        cursor: usize,
        phase: &str,
        stock: &TopoDS_Shape,
        result: &JsonMap<String, Value>,
        segment: Option<usize>,
        feed_leg: Option<usize>,
    ) -> ScResult<()> {
        let temp = self.path.join("stock.pending.brep");
        write_shape(stock, &temp)?;
        let raw = fs::read(&temp).map_err(|e| ScError::OsError(e.to_string()))?;
        let sha = py_sha256_hex(&raw);
        let final_brep = self.path.join(format!("{sha}.brep"));
        fs::rename(&temp, &final_brep).map_err(|e| ScError::OsError(e.to_string()))?;

        let mut payload = JsonMap::new();
        payload.insert("cursor".to_string(), Value::from(cursor as i64));
        payload.insert("phase".to_string(), Value::String(phase.to_string()));
        payload.insert("result".to_string(), Value::Object(result.clone()));
        payload.insert("stock_volume_mm3".to_string(), Value::from(_volume(stock)?));
        if let Some(seg) = segment {
            payload.insert("segment".to_string(), Value::from(seg as i64));
        }
        if let Some(fl) = feed_leg {
            payload.insert("feed_leg".to_string(), Value::from(fl as i64));
        }

        let evidence_sha = digest(&Value::Array(vec![
            Value::Object(payload.clone()),
            Value::String(sha.clone()),
        ]));
        let mut data = JsonMap::new();
        data.insert(
            "identity".to_string(),
            self.identity
                .clone()
                .map(Value::String)
                .unwrap_or(Value::Null),
        );
        data.insert("payload".to_string(), Value::Object(payload));
        data.insert("stock_sha256".to_string(), Value::String(sha));
        data.insert("evidence_sha256".to_string(), Value::String(evidence_sha));
        write_json(&self.path.join("checkpoint.json"), &Value::Object(data))?;
        Ok(())
    }
}

impl ReplayJournalLike for ReplayJournal {
    fn path(&self) -> &Path {
        &self.path
    }

    fn message(&self) -> &str {
        &self.message
    }

    fn bind(
        &mut self,
        ir: &JsonMap<String, Value>,
        stock: &TopoDS_Shape,
        original: &TopoDS_Shape,
        fixtures: &[TopoDS_Shape],
        settings: &JsonMap<String, Value>,
    ) -> ScResult<()> {
        ReplayJournal::bind(self, ir, stock, original, fixtures, settings)
    }

    fn load(&mut self) -> ScResult<Option<(JsonMap<String, Value>, TopoDS_Shape)>> {
        Ok(ReplayJournal::load(self))
    }

    fn save(
        &mut self,
        cursor: usize,
        phase: &str,
        stock: &TopoDS_Shape,
        result: &JsonMap<String, Value>,
        segment: Option<usize>,
        feed_leg: Option<usize>,
    ) -> ScResult<()> {
        ReplayJournal::save(self, cursor, phase, stock, result, segment, feed_leg)
    }
}
