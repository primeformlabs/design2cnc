//! Atomic, directory-backed storage for v1 CAM jobs.
//! Ported 1:1 from `lathe_cam/job_store.py`.

use std::fs;
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::sync::OnceLock;
use std::thread;
use std::time::Duration;

use chrono::{SecondsFormat, Timelike, Utc};
use regex::Regex;
use sc_py::{py_json_dumps, ScError, ScResult, Value};
use sha2::{Digest, Sha256};
use uuid::Uuid;

fn job_id_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^[0-9a-f]{32}$").expect("valid job id regex"))
}

fn check_no_nan(value: &Value) -> ScResult<()> {
    match value {
        Value::Number(n) => {
            if let Some(f) = n.as_f64() {
                if !f.is_finite() {
                    return Err(ScError::ValueError(
                        "Out of range float values are not JSON compliant".to_string(),
                    ));
                }
            }
            Ok(())
        }
        Value::Array(arr) => {
            for item in arr {
                check_no_nan(item)?;
            }
            Ok(())
        }
        Value::Object(map) => {
            for v in map.values() {
                check_no_nan(v)?;
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

fn normalize_lexical(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            other => out.push(other.as_os_str()),
        }
    }
    out
}

fn resolve_path(path: &Path) -> PathBuf {
    if let Ok(canon) = fs::canonicalize(path) {
        return canon;
    }
    let abs = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir()
            .map(|cwd| cwd.join(path))
            .unwrap_or_else(|_| path.to_path_buf())
    };
    let mut existing = abs.clone();
    let mut tail = Vec::new();
    while !existing.exists() {
        if let Some(name) = existing.file_name() {
            tail.push(name.to_os_string());
        } else {
            break;
        }
        if !existing.pop() {
            break;
        }
    }
    let mut resolved = fs::canonicalize(&existing).unwrap_or_else(|_| normalize_lexical(&existing));
    for part in tail.into_iter().rev() {
        resolved.push(part);
    }
    normalize_lexical(&resolved)
}

// py: lathe_cam/job_store.py::utc_now @ 6b5581a39f91
pub fn utc_now() -> String {
    let now = Utc::now();
    let micros = now.nanosecond() / 1_000;
    let fmt = if micros == 0 {
        SecondsFormat::Secs
    } else {
        SecondsFormat::Micros
    };
    now.to_rfc3339_opts(fmt, true)
}

// py: lathe_cam/job_store.py::canonical_json @ 9edb9ddbefb8
pub fn canonical_json(value: &Value) -> ScResult<String> {
    check_no_nan(value)?;
    Ok(py_json_dumps(value, true, Some((",", ":")), false))
}

// py: lathe_cam/job_store.py::atomic_json @ ad71781073be
pub fn atomic_json(path: impl AsRef<Path>, value: &Value) -> ScResult<()> {
    let path = path.as_ref().to_path_buf();
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    let temporary = path.with_file_name(format!(".{name}.{}.tmp", Uuid::new_v4().simple()));
    let write_and_replace = (|| -> ScResult<()> {
        let payload = canonical_json(value)?;
        fs::write(&temporary, payload.as_bytes())?;
        // Windows polling readers may briefly prevent replacement.
        for attempt in 0..50 {
            match fs::rename(&temporary, &path) {
                Ok(()) => return Ok(()),
                Err(err) if err.kind() == std::io::ErrorKind::PermissionDenied => {
                    if attempt == 49 {
                        return Err(ScError::from(err));
                    }
                    thread::sleep(Duration::from_millis(10));
                }
                Err(err) => return Err(ScError::from(err)),
            }
        }
        Ok(())
    })();
    if let Err(unlink_err) = fs::remove_file(&temporary) {
        if unlink_err.kind() != std::io::ErrorKind::NotFound && write_and_replace.is_ok() {
            return Err(ScError::from(unlink_err));
        }
    }
    write_and_replace
}

// py: lathe_cam/job_store.py::file_sha256 @ 9f8619bd0e03
pub fn file_sha256(path: impl AsRef<Path>) -> ScResult<String> {
    let mut digest = Sha256::new();
    let mut source = fs::File::open(path.as_ref())?;
    let mut buf = vec![0u8; 1024 * 1024];
    loop {
        let read_n = source.read(&mut buf)?;
        if read_n == 0 {
            break;
        }
        digest.update(&buf[..read_n]);
    }
    Ok(hex::encode(digest.finalize()))
}

// py: lathe_cam/job_store.py::_redirected_directory @ 7b58be131278
pub fn _redirected_directory(path: &Path) -> bool {
    let entry = match fs::symlink_metadata(path) {
        Ok(meta) => meta,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => return false,
        Err(_) => return false,
    };
    let is_symlink = entry.file_type().is_symlink();
    #[cfg(windows)]
    let is_reparse = {
        use std::os::windows::fs::MetadataExt;
        (entry.file_attributes() & 0x400) != 0
    };
    #[cfg(not(windows))]
    let is_reparse = false;
    is_symlink || is_reparse
}

#[derive(Debug, Clone)]
pub struct JobStore {
    pub root: PathBuf,
}

impl JobStore {
    // py: lathe_cam/job_store.py::JobStore.__init__ @ 675aca538ded
    pub fn __init__(root: impl AsRef<Path>, folder: Option<&str>) -> ScResult<Self> {
        // Each job kind has its own folder (lathe_jobs, edm_jobs).
        let folder = folder.unwrap_or("lathe_jobs");
        let root_path = resolve_path(root.as_ref()).join(folder);
        fs::create_dir_all(&root_path)?;
        let canonical_root = resolve_path(&root_path);
        Ok(Self {
            root: canonical_root,
        })
    }

    // py: lathe_cam/job_store.py::JobStore.directory @ 5099eff8835c
    pub fn directory(&self, job_id: &str) -> ScResult<PathBuf> {
        if !job_id_regex().is_match(job_id) {
            return Err(ScError::KeyError(job_id.to_string()));
        }
        let directory = self.root.join(job_id);
        let resolved_parent = resolve_path(&directory).parent().map(Path::to_path_buf);
        if _redirected_directory(&directory)
            || resolved_parent.as_deref() != Some(self.root.as_path())
        {
            return Err(ScError::KeyError(job_id.to_string()));
        }
        Ok(directory)
    }

    // py: lathe_cam/job_store.py::JobStore.records @ 68f0e2515e8d
    pub fn records(&self) -> ScResult<Vec<Value>> {
        let mut entries: Vec<PathBuf> = fs::read_dir(&self.root)?
            .filter_map(|res| res.ok().map(|e| e.path()))
            .collect();
        entries.sort();
        let mut out = Vec::new();
        for directory in entries {
            let dir_name = match directory.file_name().and_then(|n| n.to_str()) {
                Some(name) => name,
                None => continue,
            };
            if !job_id_regex().is_match(dir_name) || _redirected_directory(&directory) {
                continue;
            }
            let raw = match fs::read_to_string(directory.join("job.json")) {
                Ok(text) => text,
                Err(_) => continue,
            };
            let record: Value = match serde_json::from_str(&raw) {
                Ok(val) => val,
                Err(_) => continue,
            };
            if record.get("job_id").and_then(Value::as_str) == Some(dir_name) {
                out.push(record);
            }
        }
        Ok(out)
    }

    // py: lathe_cam/job_store.py::JobStore.save @ bccb1fadeb29
    pub fn save(&self, record: &Value) -> ScResult<()> {
        let job_id = record
            .get("job_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("job_id".to_string()))?;
        let target = self.directory(job_id)?.join("job.json");
        atomic_json(target, record)
    }

    // py: lathe_cam/job_store.py::JobStore.result @ 2c7ec5e39a31
    pub fn result(&self, job_id: &str) -> ScResult<Value> {
        let path = self.directory(job_id)?.join("result.json");
        let text = fs::read_to_string(&path)?;
        let parsed: Value = serde_json::from_str(&text)?;
        Ok(parsed)
    }

    // py: lathe_cam/job_store.py::JobStore.delete @ 21a566a178a1
    pub fn delete(&self, job_id: &str) -> ScResult<()> {
        // Validate containment/symlinks before converting the recursive target.
        let mut directory = self.directory(job_id)?;
        #[cfg(windows)]
        {
            let mut absolute = resolve_path(&directory).to_string_lossy().into_owned();
            if !absolute.starts_with(r"\\?\") {
                if let Some(stripped) = absolute.strip_prefix(r"\\") {
                    absolute = format!(r"\\?\UNC\{stripped}");
                } else {
                    absolute = format!(r"\\?\{absolute}");
                }
            }
            directory = PathBuf::from(absolute);
        }
        fs::remove_dir_all(&directory)?;
        Ok(())
    }
}
