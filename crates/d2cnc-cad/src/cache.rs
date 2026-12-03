//! Bounded, memory-budgeted, single-flight SHA-256 cache for parsed [`OcctDocument`]s.
//!
//! Ensures an uploaded STEP file is parsed **once** into SolidCore/OCCT and shared across
//! `step_read`, `display_mesh`, `extract_part`, `powder_geometry`, `laser_geometry`,
//! `thumbnail`, `milling`, and `welding` without repeated parsing or cold-start stampedes.

use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};

#[cfg(not(target_arch = "wasm32"))]
use parking_lot::{Condvar, Mutex};
#[cfg(target_arch = "wasm32")]
mod wasm_sync {
    pub struct Mutex<T>(std::sync::Mutex<T>);
    impl<T> Mutex<T> {
        pub fn new(value: T) -> Self {
            Self(std::sync::Mutex::new(value))
        }
        pub fn lock(&self) -> std::sync::MutexGuard<'_, T> {
            self.0.lock().unwrap_or_else(|e| e.into_inner())
        }
    }
    pub struct Condvar;
    impl Condvar {
        pub fn new() -> Self {
            Self
        }
        pub fn wait<T>(&self, _guard: &mut std::sync::MutexGuard<'_, T>) {}
        pub fn notify_all(&self) {}
    }
}
#[cfg(target_arch = "wasm32")]
use wasm_sync::{Condvar, Mutex};
use sha2::{Digest, Sha256};

use crate::{OcctDocument, OcctError, Result};

/// Default memory budget for cached parsed STEP documents (256 MiB).
///
/// Overridable via `D2O_GEOMETRY_CACHE_MB` (`0` disables caching). Kept conservative for unified
/// single-binary mode (`--mode all`) where embedded workers process thousands of unique bodies
/// alongside SolidCore lazy B-rep/mesh/topology `OnceLock`s and `MfgModelCache`.
const DEFAULT_CACHE_BUDGET_BYTES: usize = 256 * 1024 * 1024;
/// Default maximum number of cached parsed STEP documents (overridable via `D2O_GEOMETRY_CACHE_MAX_ENTRIES`).
const DEFAULT_MAX_ENTRIES: usize = 64;
/// Conservative memory multiplier from raw STEP bytes to in-memory B-rep + lazy `placed_brep`,
/// `merged_brep_cache`, `default_mesh`, and `topology_cache` `OnceLock`s.
const ESTIMATED_EXPANSION_FACTOR: usize = 12;
/// Floor weight per cached document so small STEP files with tessellated meshes are counted realistically.
const MIN_ENTRY_WEIGHT_BYTES: usize = 512 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum CacheBackend {
    Default,
    #[cfg(feature = "solidcore")]
    SolidCore,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct CacheKey {
    sha256: [u8; 32],
    backend: CacheBackend,
}

/// Snapshot of process-wide [`OcctDocument`] cache statistics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct DocumentCacheStats {
    pub hits: u64,
    pub misses: u64,
    pub coalesced: u64,
    pub evictions: u64,
    pub entries: usize,
    pub estimated_bytes: usize,
    pub budget_bytes: usize,
}

struct CacheEntry {
    doc: Arc<OcctDocument>,
    weight_bytes: usize,
    generation: u64,
}

type InFlightSlot = Arc<(Mutex<Option<std::result::Result<Arc<OcctDocument>, String>>>, Condvar)>;

struct CacheInner {
    entries: HashMap<CacheKey, CacheEntry>,
    /// FIFO/LRU touch queue of `(key, generation)` pairs.
    lru: VecDeque<(CacheKey, u64)>,
    in_flight: HashMap<CacheKey, InFlightSlot>,
    estimated_bytes: usize,
    generation: u64,
}

struct DocumentCache {
    inner: Mutex<CacheInner>,
    budget_bytes: usize,
    max_entries: usize,
    hits: AtomicU64,
    misses: AtomicU64,
    coalesced: AtomicU64,
    evictions: AtomicU64,
}

impl DocumentCache {
    fn from_env() -> Self {
        let budget_mb = std::env::var("D2O_GEOMETRY_CACHE_MB")
            .ok()
            .and_then(|v| v.trim().parse::<usize>().ok());
        let budget_bytes = match budget_mb {
            Some(0) => 0,
            Some(mb) => mb.saturating_mul(1024 * 1024),
            None => DEFAULT_CACHE_BUDGET_BYTES,
        };
        let max_entries = std::env::var("D2O_GEOMETRY_CACHE_MAX_ENTRIES")
            .ok()
            .and_then(|v| v.trim().parse::<usize>().ok())
            .unwrap_or(DEFAULT_MAX_ENTRIES);
        Self {
            inner: Mutex::new(CacheInner {
                entries: HashMap::new(),
                lru: VecDeque::new(),
                in_flight: HashMap::new(),
                estimated_bytes: 0,
                generation: 0,
            }),
            budget_bytes,
            max_entries,
            hits: AtomicU64::new(0),
            misses: AtomicU64::new(0),
            coalesced: AtomicU64::new(0),
            evictions: AtomicU64::new(0),
        }
    }

    fn enabled(&self) -> bool {
        self.budget_bytes > 0 && self.max_entries > 0
    }

    fn get_or_load<F>(&self, bytes: &[u8], backend: CacheBackend, loader: F) -> Result<Arc<OcctDocument>>
    where
        F: FnOnce(&[u8]) -> Result<OcctDocument>,
    {
        if !self.enabled() {
            self.misses.fetch_add(1, Ordering::Relaxed);
            return loader(bytes).map(Arc::new);
        }

        let key = CacheKey {
            sha256: sha256_digest(bytes),
            backend,
        };

        let existing_slot = {
            let mut guard = self.inner.lock();
            if guard.entries.contains_key(&key) {
                let gen = guard.generation.wrapping_add(1);
                guard.generation = gen;
                let doc = {
                    let entry = guard.entries.get_mut(&key).expect("key exists");
                    entry.generation = gen;
                    Arc::clone(&entry.doc)
                };
                guard.lru.push_back((key, gen));
                self.hits.fetch_add(1, Ordering::Relaxed);
                return Ok(doc);
            }
            if let Some(slot) = guard.in_flight.get(&key) {
                Some(Arc::clone(slot))
            } else {
                let slot: InFlightSlot = Arc::new((Mutex::new(None), Condvar::new()));
                guard.in_flight.insert(key, Arc::clone(&slot));
                drop(guard);
                self.misses.fetch_add(1, Ordering::Relaxed);
                return self.load_leader(key, bytes, slot, loader);
            }
        };

        if let Some(slot) = existing_slot {
            self.coalesced.fetch_add(1, Ordering::Relaxed);
            let (lock, cvar) = &*slot;
            let mut result_guard = lock.lock();
            while result_guard.is_none() {
                cvar.wait(&mut result_guard);
            }
            return match result_guard.as_ref().expect("in-flight result populated") {
                Ok(doc) => Ok(Arc::clone(doc)),
                Err(msg) => Err(OcctError::InvalidStep(msg.clone())),
            };
        }

        unreachable!("either hit, leader, or follower returned")
    }

    fn load_leader<F>(
        &self,
        key: CacheKey,
        bytes: &[u8],
        slot: InFlightSlot,
        loader: F,
    ) -> Result<Arc<OcctDocument>>
    where
        F: FnOnce(&[u8]) -> Result<OcctDocument>,
    {
        // Guard against panics in the loader so followers never deadlock.
        struct PanicCleanup<'a> {
            cache: &'a DocumentCache,
            key: CacheKey,
            slot: InFlightSlot,
            completed: bool,
        }
        impl Drop for PanicCleanup<'_> {
            fn drop(&mut self) {
                if !self.completed {
                    self.cache.inner.lock().in_flight.remove(&self.key);
                    let (lock, cvar) = &*self.slot;
                    *lock.lock() = Some(Err("STEP document load panicked".into()));
                    cvar.notify_all();
                }
            }
        }

        let mut cleanup = PanicCleanup {
            cache: self,
            key,
            slot: Arc::clone(&slot),
            completed: false,
        };

        let load_res = loader(bytes).map(Arc::new);
        let weight_bytes = estimate_weight(bytes.len());

        {
            let mut guard = self.inner.lock();
            guard.in_flight.remove(&key);
            if let Ok(ref doc) = load_res {
                if weight_bytes <= self.budget_bytes {
                    self.evict_for_space(&mut guard, weight_bytes);
                    guard.generation = guard.generation.wrapping_add(1);
                    let gen = guard.generation;
                    if let Some(prev) = guard.entries.insert(
                        key,
                        CacheEntry {
                            doc: Arc::clone(doc),
                            weight_bytes,
                            generation: gen,
                        },
                    ) {
                        guard.estimated_bytes =
                            guard.estimated_bytes.saturating_sub(prev.weight_bytes);
                    }
                    guard.estimated_bytes = guard.estimated_bytes.saturating_add(weight_bytes);
                    guard.lru.push_back((key, gen));
                }
            }
        }

        let (lock, cvar) = &*slot;
        *lock.lock() = Some(match &load_res {
            Ok(doc) => Ok(Arc::clone(doc)),
            Err(err) => Err(err.to_string()),
        });
        cvar.notify_all();
        cleanup.completed = true;
        load_res
    }

    fn evict_for_space(&self, guard: &mut CacheInner, incoming_bytes: usize) {
        while (guard.entries.len() >= self.max_entries
            || guard.estimated_bytes.saturating_add(incoming_bytes) > self.budget_bytes)
            && !guard.lru.is_empty()
        {
            let Some((old_key, old_gen)) = guard.lru.pop_front() else {
                break;
            };
            let is_live = guard
                .entries
                .get(&old_key)
                .is_some_and(|e| e.generation == old_gen);
            if is_live {
                if let Some(removed) = guard.entries.remove(&old_key) {
                    guard.estimated_bytes =
                        guard.estimated_bytes.saturating_sub(removed.weight_bytes);
                    self.evictions.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        // Compact stale LRU markers if the queue grew much larger than live entries.
        if guard.lru.len() > guard.entries.len().saturating_mul(4).max(64) {
            let live_gens: HashMap<CacheKey, u64> = guard
                .entries
                .iter()
                .map(|(k, e)| (*k, e.generation))
                .collect();
            guard
                .lru
                .retain(|(k, g)| live_gens.get(k).copied() == Some(*g));
        }
    }

    fn stats(&self) -> DocumentCacheStats {
        let guard = self.inner.lock();
        DocumentCacheStats {
            hits: self.hits.load(Ordering::Relaxed),
            misses: self.misses.load(Ordering::Relaxed),
            coalesced: self.coalesced.load(Ordering::Relaxed),
            evictions: self.evictions.load(Ordering::Relaxed),
            entries: guard.entries.len(),
            estimated_bytes: guard.estimated_bytes,
            budget_bytes: self.budget_bytes,
        }
    }

    fn clear(&self) {
        let mut guard = self.inner.lock();
        guard.entries.clear();
        guard.lru.clear();
        guard.estimated_bytes = 0;
        self.hits.store(0, Ordering::Relaxed);
        self.misses.store(0, Ordering::Relaxed);
        self.coalesced.store(0, Ordering::Relaxed);
        self.evictions.store(0, Ordering::Relaxed);
    }
}

fn global_cache() -> &'static DocumentCache {
    static CACHE: OnceLock<DocumentCache> = OnceLock::new();
    CACHE.get_or_init(DocumentCache::from_env)
}

fn sha256_digest(bytes: &[u8]) -> [u8; 32] {
    let mut hasher = Sha256::new();
    hasher.update(bytes);
    let digest = hasher.finalize();
    let mut out = [0u8; 32];
    out.copy_from_slice(&digest);
    out
}

fn estimate_weight(step_len: usize) -> usize {
    step_len
        .saturating_mul(ESTIMATED_EXPANSION_FACTOR)
        .max(MIN_ENTRY_WEIGHT_BYTES)
}

/// Load a STEP document through the process-wide SHA-256 single-flight cache.
pub(crate) fn load_cached_default(bytes: &[u8]) -> Result<Arc<OcctDocument>> {
    global_cache().get_or_load(bytes, CacheBackend::Default, OcctDocument::from_step_bytes)
}

/// Load a SolidCore STEP document through the process-wide SHA-256 single-flight cache.
#[cfg(feature = "solidcore")]
pub(crate) fn load_cached_solidcore(bytes: &[u8]) -> Result<Arc<OcctDocument>> {
    // When SolidCore is the default backend, share the exact same cache slot as `Default`!
    let backend = if cfg!(feature = "solidcore") {
        CacheBackend::Default
    } else {
        CacheBackend::SolidCore
    };
    global_cache().get_or_load(bytes, backend, OcctDocument::from_step_bytes_solidcore)
}

/// Return current process-wide STEP document cache metrics.
pub fn document_cache_stats() -> DocumentCacheStats {
    global_cache().stats()
}

/// Clear all entries and reset counters in the process-wide STEP document cache.
pub fn clear_document_cache() {
    global_cache().clear();
}

/// Zero-copy convenience accessor: retrieve a shared `Arc<solidcore_record::brep::Brep>` and its
/// placement matrix from the process-wide SHA-256 `DocumentCache` without re-parsing STEP.
#[cfg(feature = "solidcore")]
pub fn cached_solidcore_node_brep_arc(
    step_bytes: &[u8],
    node_id: Option<&str>,
) -> Result<(Arc<solidcore_record::brep::Brep>, [[f64; 4]; 4])> {
    let doc = load_cached_solidcore(step_bytes)?;
    doc.solidcore_node_brep_arc(node_id)
}

/// Zero-copy convenience accessor: retrieve the two-stage [`crate::SolidFingerprint`]
/// (`pricing_key`, `manufacturing_key`, etc.) for `node_id` via the process-wide `DocumentCache`.
#[cfg(feature = "solidcore")]
pub fn cached_solidcore_node_fingerprint(
    step_bytes: &[u8],
    node_id: &str,
) -> Result<crate::SolidFingerprint> {
    let doc = load_cached_solidcore(step_bytes)?;
    doc.solidcore_node_fingerprint(node_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_cache_budget_and_weight_estimator_are_tightly_bounded() {
        assert_eq!(DEFAULT_CACHE_BUDGET_BYTES, 256 * 1024 * 1024);
        assert_eq!(DEFAULT_MAX_ENTRIES, 64);
        assert_eq!(ESTIMATED_EXPANSION_FACTOR, 12);
        assert_eq!(MIN_ENTRY_WEIGHT_BYTES, 512 * 1024);

        // Small STEP files are bounded below by MIN_ENTRY_WEIGHT_BYTES.
        assert_eq!(estimate_weight(1024), MIN_ENTRY_WEIGHT_BYTES);
        // Larger STEP files account for lazy B-rep + mesh + topology expansion.
        assert_eq!(estimate_weight(1024 * 1024), 12 * 1024 * 1024);
    }
}
