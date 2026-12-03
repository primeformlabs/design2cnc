//! Absolute work paths and retention for lathe CAM artifacts.
//! Ported 1:1 from `lathe_cam/work_dir.py`.

use std::collections::HashSet;
use std::env;
use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::RwLock;
use std::time::UNIX_EPOCH;

use sc_py::{py_json_dumps, JsonMap, ScError, ScResult, Value};

static WORK_DIR_SEQ: AtomicU64 = AtomicU64::new(0);

/// Generate a process-unique scratch suffix without depending on OS entropy (`uuid`).
pub(crate) fn unique_tag() -> String {
    let seq = WORK_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = sc_py::clock::unix_timestamp_nanos();
    format!("{}-{nanos}-{seq}", std::process::id())
}

/// Cross-target scratch filesystem helpers: direct `std::fs` on native targets,
/// thread-local in-memory VFS on `wasm32-unknown-unknown` (zero OS filesystem calls).
#[cfg(target_arch = "wasm32")]
mod wasm_vfs {
    use std::cell::RefCell;
    use std::collections::HashMap;
    use std::io;
    use std::path::{Path, PathBuf};

    thread_local! {
        static FILES: RefCell<HashMap<PathBuf, Vec<u8>>> = RefCell::new(HashMap::new());
    }

    pub fn write(path: &Path, data: &[u8]) -> io::Result<()> {
        FILES.with(|cell| {
            cell.borrow_mut().insert(path.to_path_buf(), data.to_vec());
        });
        Ok(())
    }

    pub fn read(path: &Path) -> io::Result<Vec<u8>> {
        FILES.with(|cell| {
            cell.borrow()
                .get(path)
                .cloned()
                .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, format!("missing {}", path.display())))
        })
    }

    pub fn exists(path: &Path) -> bool {
        FILES.with(|cell| cell.borrow().contains_key(path))
    }
}

pub(crate) fn fs_create_dir_all(path: &Path) -> std::io::Result<()> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        fs::create_dir_all(path)
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = path;
        Ok(())
    }
}

pub(crate) fn fs_write(path: &Path, data: &[u8]) -> std::io::Result<()> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        fs::write(path, data)
    }
    #[cfg(target_arch = "wasm32")]
    {
        wasm_vfs::write(path, data)
    }
}

pub(crate) fn fs_read(path: &Path) -> std::io::Result<Vec<u8>> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        fs::read(path)
    }
    #[cfg(target_arch = "wasm32")]
    {
        wasm_vfs::read(path)
    }
}

pub(crate) fn fs_read_to_string(path: &Path) -> std::io::Result<String> {
    let bytes = fs_read(path)?;
    String::from_utf8(bytes)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))
}

pub(crate) fn fs_exists(path: &Path) -> bool {
    #[cfg(not(target_arch = "wasm32"))]
    {
        path.exists()
    }
    #[cfg(target_arch = "wasm32")]
    {
        wasm_vfs::exists(path)
    }
}

/// Write a canonical JSON file atomically (shared across native-runtime and replay helpers).
pub(crate) fn write_json(path: &Path, value: &Value) -> ScResult<()> {
    let text = py_json_dumps(value, false, None, true);
    #[cfg(target_arch = "wasm32")]
    {
        fs_write(path, text.as_bytes()).map_err(|e| ScError::OsError(e.to_string()))?;
        return Ok(());
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let temporary = path.with_extension("tmp");
        fs::write(&temporary, text.as_bytes()).map_err(|e| ScError::OsError(e.to_string()))?;
        for attempt in 0..50 {
            match fs::rename(&temporary, path) {
                Ok(()) => return Ok(()),
                Err(err) if err.kind() == std::io::ErrorKind::PermissionDenied => {
                    if attempt == 49 {
                        return Err(ScError::PermissionError(err.to_string()));
                    }
                    std::thread::sleep(std::time::Duration::from_millis(10));
                }
                Err(err) => return Err(ScError::OsError(err.to_string())),
            }
        }
        Ok(())
    }
}

static JOB_DIRECTORY: RwLock<Option<PathBuf>> = RwLock::new(None);
pub const _SCRATCH_AREAS: [&str; 3] = ["common-cam", "common-route-search", "application-replays"];
// Allow the longest job budget (900 s) plus margin for other processes' jobs.
pub const MIN_RETENTION_HOURS: f64 = 1.0;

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

fn resolve_path(path: &Path) -> ScResult<PathBuf> {
    if let Ok(canon) = fs::canonicalize(path) {
        return Ok(canon);
    }
    let abs = if path.is_absolute() {
        path.to_path_buf()
    } else {
        env::current_dir()?.join(path)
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
    Ok(normalize_lexical(&resolved))
}

fn metadata_mtime_secs(entry: &fs::Metadata) -> ScResult<f64> {
    let modified = entry.modified()?;
    match modified.duration_since(UNIX_EPOCH) {
        Ok(dur) => Ok(dur.as_secs_f64()),
        Err(err) => Ok(-err.duration().as_secs_f64()),
    }
}

fn is_ancestor(ancestor: &Path, descendant: &Path) -> bool {
    descendant.ancestors().skip(1).any(|p| p == ancestor)
}

// py: lathe_cam/work_dir.py::_absolute @ 813ae93a5ab6
pub fn _absolute(path: impl AsRef<Path>, setting: &str) -> ScResult<PathBuf> {
    let path = path.as_ref().to_path_buf();
    if !path.is_absolute() {
        return Err(ScError::ValueError(format!(
            "{setting} must be an absolute path: {}",
            path.display()
        )));
    }
    Ok(path)
}

// py: lathe_cam/work_dir.py::work_root @ 4a327bc87e02
pub fn work_root() -> ScResult<PathBuf> {
    if let Ok(value) = env::var("LATHE_CAM_WORK_DIR") {
        return _absolute(value, "LATHE_CAM_WORK_DIR");
    }
    #[cfg(target_arch = "wasm32")]
    {
        Ok(PathBuf::from("/tmp/step-classifier-lathe"))
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        _absolute(
            env::temp_dir().join("step-classifier-lathe"),
            "tempfile.gettempdir()",
        )
    }
}

// py: lathe_cam/work_dir.py::use_job_directory @ 3b9af2937361
pub fn use_job_directory(path: impl AsRef<Path>) -> ScResult<()> {
    let abs = _absolute(path, "Job directory")?;
    let mut guard = JOB_DIRECTORY
        .write()
        .map_err(|_| ScError::RuntimeError("Job directory lock poisoned".to_string()))?;
    *guard = Some(abs);
    Ok(())
}

// py: lathe_cam/work_dir.py::area @ 6fbd414d2002
pub fn area(name: &str) -> ScResult<PathBuf> {
    if name.is_empty()
        || name == "."
        || name == ".."
        || name.chars().any(|c| matches!(c, '/' | '\\' | ':'))
    {
        return Err(ScError::ValueError(
            "Area name must be one directory name".to_string(),
        ));
    }
    let job_dir = JOB_DIRECTORY
        .read()
        .map_err(|_| ScError::RuntimeError("Job directory lock poisoned".to_string()))?
        .clone();
    if let Some(job_directory) = job_dir {
        return Ok(job_directory.join("tmp").join(name));
    }
    Ok(work_root()?.join(name))
}

// py: lathe_cam/work_dir.py::sync_job_root @ 0a3341bc16b1
pub fn sync_job_root() -> ScResult<PathBuf> {
    if let Ok(value) = env::var("LATHE_CAM_JOB_DIR") {
        return _absolute(value, "LATHE_CAM_JOB_DIR");
    }
    Ok(work_root()?.join("lathe-jobs"))
}

// py: lathe_cam/work_dir.py::probe @ 8d96f818ee3d
pub fn probe() -> JsonMap<String, Value> {
    let mut root: Option<PathBuf> = None;
    let attempt = (|| -> ScResult<()> {
        let dir = work_root()?;
        root = Some(dir.clone());
        fs::create_dir_all(&dir)?;
        let probe_path = dir.join(format!(".lathe-probe-{}", unique_tag()));
        let write_res = (|| -> std::io::Result<()> {
            let mut output = fs::File::create(&probe_path)?;
            output.write_all(b"lathe CAM storage probe\n")?;
            output.flush()?;
            Ok(())
        })();
        let _ = fs::remove_file(&probe_path);
        write_res?;
        Ok(())
    })();
    match attempt {
        Ok(()) => {
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(true));
            out.insert(
                "path".to_string(),
                Value::String(
                    root.as_ref()
                        .map(|p| p.to_string_lossy().into_owned())
                        .unwrap_or_default(),
                ),
            );
            out
        }
        Err(exc) => {
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert(
                "path".to_string(),
                Value::String(
                    root.as_ref()
                        .map(|p| p.to_string_lossy().into_owned())
                        .unwrap_or_default(),
                ),
            );
            out.insert(
                "error".to_string(),
                Value::String(exc.message().to_string()),
            );
            out
        }
    }
}

// py: lathe_cam/work_dir.py::_redirected @ 5b989b6134c6
pub fn _redirected(entry: &fs::Metadata) -> bool {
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

// py: lathe_cam/work_dir.py::_newest_mtime @ e10b5ba2d400
pub fn _newest_mtime(path: &Path) -> ScResult<f64> {
    let mut newest = metadata_mtime_secs(&fs::symlink_metadata(path)?)?;
    for child_res in fs::read_dir(path)? {
        let child = child_res?.path();
        let entry = fs::symlink_metadata(&child)?;
        let mut modified = metadata_mtime_secs(&entry)?;
        if entry.file_type().is_dir() && !_redirected(&entry) {
            modified = _newest_mtime(&child)?;
        }
        if modified > newest {
            newest = modified;
        }
    }
    Ok(newest)
}

// py: lathe_cam/work_dir.py::cleanup_old @ 5025229b2050
pub fn cleanup_old(
    max_age_hours: Option<f64>,
    active: &[PathBuf],
    shared_areas: bool,
) -> ScResult<usize> {
    let mut hours = match max_age_hours {
        Some(v) => v,
        None => {
            let raw =
                env::var("LATHE_CAM_WORK_RETENTION_HOURS").unwrap_or_else(|_| "24".to_string());
            raw.trim().parse::<f64>().map_err(|e| {
                ScError::ValueError(format!("could not convert string to float: {e}"))
            })?
        }
    };
    if !hours.is_finite() || hours < 0.0 {
        return Err(ScError::ValueError(
            "Work retention hours must be finite and nonnegative".to_string(),
        ));
    }
    if hours < MIN_RETENTION_HOURS {
        eprintln!(
            "WARNING: Work retention of {} hours is below the minimum; using {} hours",
            hours, MIN_RETENTION_HOURS
        );
    }
    hours = hours.max(MIN_RETENTION_HOURS);
    let now_secs = sc_py::clock::unix_timestamp_secs_f64();
    let cutoff = now_secs - hours * 3600.0;

    let (protected, roots) = match (|| -> ScResult<(Vec<PathBuf>, Vec<PathBuf>)> {
        let mut protected = Vec::with_capacity(active.len());
        for path in active {
            let abs = _absolute(path, "Active directory")?;
            protected.push(resolve_path(&abs)?);
        }
        let mut roots = vec![sync_job_root()?];
        if shared_areas {
            let wr = work_root()?;
            for name in _SCRATCH_AREAS {
                roots.push(wr.join(name));
            }
        }
        Ok((protected, roots))
    })() {
        Ok(pair) => pair,
        Err(err) if err.is_os_error() => return Ok(0),
        Err(err) => return Err(err),
    };

    let mut deleted = 0usize;
    let mut seen: HashSet<PathBuf> = HashSet::new();
    for root in roots {
        let (resolved_root, children) = match (|| -> ScResult<(PathBuf, Vec<PathBuf>)> {
            let meta = fs::symlink_metadata(&root)?;
            if _redirected(&meta) {
                return Err(ScError::OsError("redirected".to_string()));
            }
            let resolved_root = resolve_path(&root)?;
            let mut children = Vec::new();
            for entry in fs::read_dir(&root)? {
                children.push(entry?.path());
            }
            Ok((resolved_root, children))
        })() {
            Ok(pair) => pair,
            Err(_) => continue,
        };

        for child in children {
            let res: ScResult<()> = (|| {
                let entry = fs::symlink_metadata(&child)?;
                if !entry.file_type().is_dir() || _redirected(&entry) {
                    return Ok(());
                }
                let resolved = resolve_path(&child)?;
                // Verify the absolute target before recursive deletion on Windows.
                if resolved.parent() != Some(resolved_root.as_path()) || seen.contains(&resolved) {
                    return Ok(());
                }
                seen.insert(resolved.clone());
                if protected.iter().any(|path| {
                    &resolved == path
                        || is_ancestor(&resolved, path)
                        || is_ancestor(path, &resolved)
                }) {
                    return Ok(());
                }
                if _newest_mtime(&child)? < cutoff {
                    fs::remove_dir_all(&resolved)?;
                    deleted += 1;
                }
                Ok(())
            })();
            if res.is_err() {
                continue;
            }
        }
    }
    Ok(deleted)
}
