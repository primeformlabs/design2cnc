//! Content-addressed, verified B-rep stock artifacts for common StockRef records.
//! Ported 1:1 from `lathe_cam/stock_artifacts.py`.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepTools::breptools;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sha256_hex, ScError, ScResult};

use crate::cam_contracts::StockRef;
use crate::meridian_replay::{remember_read, remember_text};

#[derive(Debug, Clone)]
pub struct StockArtifacts {
    pub directory: PathBuf,
    cache: Arc<Mutex<HashMap<String, TopoDS_Shape>>>,
}

impl StockArtifacts {
    // py: lathe_cam/stock_artifacts.py::StockArtifacts.__init__ @ 974ad86a01a6
    pub fn __init__(directory: impl AsRef<Path>) -> ScResult<Self> {
        let dir = directory.as_ref();
        crate::work_dir::fs_create_dir_all(dir)?;
        let resolved = std::fs::canonicalize(dir).unwrap_or_else(|_| dir.to_path_buf());
        Ok(Self {
            directory: resolved,
            cache: Arc::new(Mutex::new(HashMap::new())),
        })
    }

    // py: lathe_cam/stock_artifacts.py::StockArtifacts.put @ 55aa9696427a
    pub fn put(
        &self,
        shape: Option<&TopoDS_Shape>,
        stock_id: &str,
        representation: &str,
        frame_id: &str,
        producer_id: Option<&str>,
        retained_component: &str,
    ) -> ScResult<StockRef> {
        let Some(shape) = shape else {
            return Err(ScError::ValueError(
                "invalid stock cannot be committed".to_string(),
            ));
        };
        if shape.IsNull()
            || !BRepCheck_Analyzer::new(shape)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .IsValid()
        {
            return Err(ScError::ValueError(
                "invalid stock cannot be committed".to_string(),
            ));
        }
        let text = breptools::WriteToString(shape)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let raw = text.as_bytes();
        let sha = py_sha256_hex(raw);
        // A revolved stock keeps its meridian section after the round trip (step-classifier#52).
        remember_text(shape, &sha);
        let path = self.directory.join(format!("{sha}.brep"));
        if crate::work_dir::fs_exists(&path) {
            if crate::work_dir::fs_read(&path)? != raw {
                return Err(ScError::ValueError(
                    "stock artifact identity collision".to_string(),
                ));
            }
        } else {
            crate::work_dir::fs_write(&path, raw)?;
        }
        if let Ok(mut guard) = self.cache.lock() {
            guard.insert(sha.clone(), shape.clone());
        }
        Ok(StockRef {
            stock_id: stock_id.to_string(),
            representation: representation.to_string(),
            frame_id: frame_id.to_string(),
            producer_id: producer_id.map(ToString::to_string),
            identity_sha256: Some(sha),
            identity_basis: "brep_checksum".to_string(),
            committed: true,
            retained_component: retained_component.to_string(),
            source_path: path.to_string_lossy().into_owned(),
        })
    }

    // py: lathe_cam/stock_artifacts.py::StockArtifacts.get @ 9983b7332985
    pub fn get(&self, r#ref: &StockRef) -> ScResult<TopoDS_Shape> {
        if !r#ref.committed || r#ref.identity_basis != "brep_checksum" {
            return Err(ScError::ValueError(
                "committed B-rep reference required".to_string(),
            ));
        }
        let sha_str = r#ref.identity_sha256.as_deref().unwrap_or("None");
        let path = self.directory.join(format!("{sha_str}.brep"));
        if path.parent() != Some(self.directory.as_path()) {
            return Err(ScError::ValueError("invalid artifact identity".to_string()));
        }
        let raw = crate::work_dir::fs_read(&path)?;
        if Some(py_sha256_hex(&raw).as_str()) != r#ref.identity_sha256.as_deref() {
            return Err(ScError::ValueError(
                "stale or corrupt stock artifact".to_string(),
            ));
        }
        if let Ok(guard) = self.cache.lock() {
            if let Some(cached) = guard.get(sha_str) {
                return Ok(cached.clone());
            }
        }
        let text = String::from_utf8(raw)
            .map_err(|e| ScError::ValueError(format!("invalid UTF-8 stock artifact: {e}")))?;
        let shape = breptools::ReadFromString(&text)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if shape.IsNull()
            || !BRepCheck_Analyzer::new(&shape)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .IsValid()
        {
            return Err(ScError::ValueError("invalid stock artifact".to_string()));
        }
        if let Some(sha) = r#ref.identity_sha256.as_deref() {
            remember_read(&shape, sha);
            if let Ok(mut guard) = self.cache.lock() {
                guard.insert(sha.to_string(), shape.clone());
            }
        }
        Ok(shape)
    }
}
