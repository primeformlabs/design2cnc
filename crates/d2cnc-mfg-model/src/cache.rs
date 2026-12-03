//! Process-wide bounded, single-flight cache for [`MfgPartModel`] plus compact additive summary
//! projections for geometry payloads, classification responses, and telemetry.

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
use serde::{Deserialize, Serialize};
use solidcore_record::brep::Brep;

use crate::error::Result;
use crate::model::MfgPartModel;
use crate::tier1::FeatureRelationKind;

/// Default maximum number of cached unique `MfgPartModel` entries in process memory.
/// Kept conservative (overridable via `D2O_MFG_MODEL_CACHE_MAX_ENTRIES`) so unified single-binary
/// mode (`--mode all`) does not retain dozens of large B-rep + BVH + tessellation models at once.
const DEFAULT_MAX_MODELS: usize = 32;

/// Runtime statistics for [`MfgModelCache`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct MfgModelCacheStats {
    pub hits: u64,
    pub misses: u64,
    pub coalesced: u64,
    pub evictions: u64,
    pub entries: usize,
    pub max_entries: usize,
}

/// Compact, additive summary of a part's Layer 2 [`MfgPartModel`] suitable for attaching to
/// classification or geometry records without breaking any legacy schema fields.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MfgModelSummary {
    pub face_count: usize,
    pub edge_count: usize,
    pub symmetry_plane_count: usize,
    pub coaxial_family_count: usize,
    pub primary_coaxial_area_fraction: f64,
    pub sheet_dominant_thickness_mm: Option<f64>,
    pub sheet_bend_count: usize,
    pub total_features: usize,
    pub unclassified_face_count: usize,
    pub relation_counts: RelationCountsSummary,
    pub unique_feature_prototypes: usize,
    pub total_feature_placements: usize,
    pub mirrored_feature_placements: usize,
    pub obstructed_feature_placements: usize,
    pub feature_dedup_ratio: f64,
}

/// Counts of the four canonical Feature Graph relationship kinds.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RelationCountsSummary {
    pub contains: usize,
    pub intersects: usize,
    pub proximity: usize,
    pub datum_symmetry_pattern: usize,
}

impl MfgModelSummary {
    /// Build a compact summary from an evaluated [`MfgPartModel`].
    ///
    /// Evaluates Tier 1 (`feature_graph` + `feature_dedup`) on demand when `include_tier1` is
    /// `true`; when `false`, reports Tier 0 metrics and any already-computed Tier 1 state without
    /// triggering lazy BVH construction.
    pub fn from_model(model: &MfgPartModel, include_tier1: bool) -> Self {
        let topo = model.topology();
        let sym = model.symmetry();
        let coax = model.coaxial_atlas();
        let primary_coaxial_area_fraction = coax
            .families
            .first()
            .map(|f| f.coaxial_area_fraction)
            .unwrap_or(0.0);

        let (sheet_dominant_thickness_mm, sheet_bend_count) = if include_tier1 || model.is_sheet_computed() {
            match model.sheet_wall_graph() {
                Some(sw) => (Some(sw.dominant_thickness_mm), sw.bends.len()),
                None => (None, 0),
            }
        } else {
            (None, 0)
        };

        let mut relation_counts = RelationCountsSummary::default();
        let (total_features, unclassified_face_count) = if include_tier1 || model.is_feature_graph_computed() {
            let fg = model.feature_graph();
            for rel in &fg.relations {
                match rel.kind {
                    FeatureRelationKind::Contains => relation_counts.contains += 1,
                    FeatureRelationKind::Intersects => relation_counts.intersects += 1,
                    FeatureRelationKind::Proximity { .. } => relation_counts.proximity += 1,
                    FeatureRelationKind::DatumSymmetryPattern { .. } => {
                        relation_counts.datum_symmetry_pattern += 1
                    }
                }
            }
            (fg.features.len(), fg.unclassified_faces.len())
        } else {
            (0, 0)
        };

        let (
            unique_feature_prototypes,
            total_feature_placements,
            mirrored_feature_placements,
            obstructed_feature_placements,
            feature_dedup_ratio,
        ) = if include_tier1 || model.is_feature_dedup_computed() {
            let dedup = model.feature_dedup();
            let unique = dedup.prototypes.len();
            let mut total_pl = 0usize;
            let mut mirrored = 0usize;
            let mut obstructed = 0usize;
            for proto in &dedup.prototypes {
                for pl in &proto.placements {
                    total_pl += 1;
                    if pl.is_mirrored {
                        mirrored += 1;
                    }
                    if !pl.local_clearance.is_clear {
                        obstructed += 1;
                    }
                }
            }
            let ratio = if total_pl > 0 {
                1.0 - (unique as f64 / total_pl as f64)
            } else {
                0.0
            };
            (unique, total_pl, mirrored, obstructed, ratio)
        } else {
            (0, 0, 0, 0, 0.0)
        };

        Self {
            face_count: topo.faces.len(),
            edge_count: topo.edges.len(),
            symmetry_plane_count: sym.planes.len(),
            coaxial_family_count: coax.families.len(),
            primary_coaxial_area_fraction,
            sheet_dominant_thickness_mm,
            sheet_bend_count,
            total_features,
            unclassified_face_count,
            relation_counts,
            unique_feature_prototypes,
            total_feature_placements,
            mirrored_feature_placements,
            obstructed_feature_placements,
            feature_dedup_ratio,
        }
    }
}

type InFlightSlot = Arc<(Mutex<Option<std::result::Result<Arc<MfgPartModel>, String>>>, Condvar)>;

struct CacheEntry {
    model: Arc<MfgPartModel>,
    generation: u64,
}

struct CacheInner {
    entries: HashMap<String, CacheEntry>,
    /// Secondary pointer index from `Arc::as_ptr(entry.model.brep())` -> canonical cache key.
    /// Sound and ABA-free because every live `CacheEntry` holds a strong `Arc<MfgPartModel>`
    /// (which owns the `Arc<Brep>`) and lookups double-check `Arc::ptr_eq`.
    by_brep_ptr: HashMap<usize, String>,
    lru: VecDeque<(String, u64)>,
    in_flight: HashMap<String, InFlightSlot>,
    generation: u64,
}

/// Bounded single-flight cache sharing one immutable `Arc<MfgPartModel>` per unique solid key
/// (typically `SolidFingerprint::manufacturing_key` or content/pointer key).
pub struct MfgModelCache {
    inner: Mutex<CacheInner>,
    max_entries: usize,
    hits: AtomicU64,
    misses: AtomicU64,
    coalesced: AtomicU64,
    evictions: AtomicU64,
}

impl MfgModelCache {
    /// Construct a cache with an explicit entry cap.
    pub fn with_capacity(max_entries: usize) -> Self {
        Self {
            inner: Mutex::new(CacheInner {
                entries: HashMap::new(),
                by_brep_ptr: HashMap::new(),
                lru: VecDeque::new(),
                in_flight: HashMap::new(),
                generation: 0,
            }),
            max_entries,
            hits: AtomicU64::new(0),
            misses: AtomicU64::new(0),
            coalesced: AtomicU64::new(0),
            evictions: AtomicU64::new(0),
        }
    }

    /// Process-wide singleton `MfgModelCache`.
    pub fn global() -> &'static Self {
        static GLOBAL: OnceLock<MfgModelCache> = OnceLock::new();
        GLOBAL.get_or_init(|| {
            let cap = std::env::var("D2O_MFG_MODEL_CACHE_MAX_ENTRIES")
                .ok()
                .and_then(|v| v.trim().parse::<usize>().ok())
                .unwrap_or(DEFAULT_MAX_MODELS);
            Self::with_capacity(cap)
        })
    }

    /// Retrieve an existing `Arc<MfgPartModel>` for `key` or build it once (single-flight) from
    /// the zero-copy `Arc<Brep>`.
    pub fn get_or_build(&self, key: &str, brep: Arc<Brep>) -> Result<Arc<MfgPartModel>> {
        if self.max_entries == 0 {
            self.misses.fetch_add(1, Ordering::Relaxed);
            return MfgPartModel::from_brep(brep);
        }

        let brep_ptr = Arc::as_ptr(&brep) as usize;
        let wait_slot = {
            let mut guard = self.inner.lock();
            let hit_key = if guard.entries.contains_key(key) {
                Some(key.to_string())
            } else {
                guard.by_brep_ptr.get(&brep_ptr).and_then(|existing_key| {
                    guard
                        .entries
                        .get(existing_key)
                        .filter(|e| Arc::ptr_eq(e.model.brep(), &brep))
                        .map(|_| existing_key.clone())
                })
            };
            if let Some(resolved_key) = hit_key {
                let next_gen = guard.generation.wrapping_add(1);
                guard.generation = next_gen;
                let model = {
                    let entry = guard.entries.get_mut(&resolved_key).expect("key exists");
                    entry.generation = next_gen;
                    Arc::clone(&entry.model)
                };
                guard.lru.push_back((resolved_key, next_gen));
                self.hits.fetch_add(1, Ordering::Relaxed);
                return Ok(model);
            }
            if let Some(slot) = guard.in_flight.get(key) {
                self.coalesced.fetch_add(1, Ordering::Relaxed);
                Some(Arc::clone(slot))
            } else {
                let slot: InFlightSlot = Arc::new((Mutex::new(None), Condvar::new()));
                guard.in_flight.insert(key.to_string(), Arc::clone(&slot));
                self.misses.fetch_add(1, Ordering::Relaxed);
                None
            }
        };

        if let Some(slot) = wait_slot {
            let (lock, cvar) = &*slot;
            let mut result_guard = lock.lock();
            while result_guard.is_none() {
                cvar.wait(&mut result_guard);
            }
            return match result_guard.as_ref().expect("populated") {
                Ok(model) => Ok(Arc::clone(model)),
                Err(msg) => Err(crate::error::MfgModelError::Geometry(msg.clone())),
            };
        }

        // Guard against panics in the builder so single-flight followers never deadlock.
        struct PanicCleanup<'a> {
            cache: &'a MfgModelCache,
            key: &'a str,
            completed: bool,
        }
        impl Drop for PanicCleanup<'_> {
            fn drop(&mut self) {
                if !self.completed {
                    let slot_opt = self.cache.inner.lock().in_flight.remove(self.key);
                    if let Some(slot) = slot_opt {
                        let (lock, cvar) = &*slot;
                        *lock.lock() = Some(Err("MfgPartModel build panicked".into()));
                        cvar.notify_all();
                    }
                }
            }
        }
        let mut cleanup = PanicCleanup {
            cache: self,
            key,
            completed: false,
        };

        let built = MfgPartModel::from_brep(brep);
        let slot_opt = {
            let mut guard = self.inner.lock();
            let slot = guard.in_flight.remove(key);
            if let Ok(ref model) = built {
                let next_gen = guard.generation.wrapping_add(1);
                guard.generation = next_gen;
                let model_ptr = Arc::as_ptr(model.brep()) as usize;
                if let Some(prev) = guard.entries.insert(
                    key.to_string(),
                    CacheEntry {
                        model: Arc::clone(model),
                        generation: next_gen,
                    },
                ) {
                    let prev_ptr = Arc::as_ptr(prev.model.brep()) as usize;
                    if guard.by_brep_ptr.get(&prev_ptr).map(String::as_str) == Some(key) {
                        guard.by_brep_ptr.remove(&prev_ptr);
                    }
                }
                guard.by_brep_ptr.insert(model_ptr, key.to_string());
                guard.lru.push_back((key.to_string(), next_gen));
                while guard.entries.len() > self.max_entries {
                    let Some((old_key, old_gen)) = guard.lru.pop_front() else {
                        break;
                    };
                    let is_current = guard
                        .entries
                        .get(&old_key)
                        .map(|e| e.generation == old_gen)
                        .unwrap_or(false);
                    if is_current {
                        if let Some(removed) = guard.entries.remove(&old_key) {
                            let removed_ptr = Arc::as_ptr(removed.model.brep()) as usize;
                            if guard.by_brep_ptr.get(&removed_ptr) == Some(&old_key) {
                                guard.by_brep_ptr.remove(&removed_ptr);
                            }
                            self.evictions.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
            }
            slot
        };

        if let Some(slot) = slot_opt {
            let (lock, cvar) = &*slot;
            let mut res_guard = lock.lock();
            *res_guard = Some(match &built {
                Ok(m) => Ok(Arc::clone(m)),
                Err(e) => Err(e.to_string()),
            });
            cvar.notify_all();
        }
        cleanup.completed = true;

        built
    }

    /// Key derived from an `Arc<Brep>`'s stable pointer address (useful when callers share an
    /// already-deduplicated `Arc<Brep>` from `d2o-occt::DocumentCache` without a separate key).
    pub fn key_for_brep_arc(brep: &Arc<Brep>) -> String {
        format!("brep-ptr:{:x}", Arc::as_ptr(brep) as usize)
    }

    /// Current cache telemetry snapshot.
    pub fn stats(&self) -> MfgModelCacheStats {
        let guard = self.inner.lock();
        MfgModelCacheStats {
            hits: self.hits.load(Ordering::Relaxed),
            misses: self.misses.load(Ordering::Relaxed),
            coalesced: self.coalesced.load(Ordering::Relaxed),
            evictions: self.evictions.load(Ordering::Relaxed),
            entries: guard.entries.len(),
            max_entries: self.max_entries,
        }
    }

    /// Clear all cached models (primarily for deterministic tests).
    pub fn clear(&self) {
        let mut guard = self.inner.lock();
        guard.entries.clear();
        guard.by_brep_ptr.clear();
        guard.lru.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Barrier;

    use solidcore_ops::boolean::{boolean, BooleanOp};
    use solidcore_ops::{make_box, make_cylinder};

    fn make_box_brep(dims: [f64; 3]) -> Arc<Brep> {
        let body = make_box([0.0, 0.0, 0.0], dims).expect("make_box");
        let (record, _) = body.to_record().expect("to_record");
        Arc::new(record)
    }

    fn make_holed_block_with_wall_brep() -> Arc<Brep> {
        let base = make_box([0.0, 0.0, 0.0], [100.0, 60.0, 20.0]).expect("base");
        let wall = make_box([0.0, 0.0, 18.0], [12.0, 26.0, 27.0]).expect("wall");
        let mut part = boolean(base, wall, BooleanOp::Union)
            .expect("union")
            .expect("union body");
        for &(x, y) in &[(18.0, 15.0), (50.0, 15.0), (82.0, 15.0), (50.0, 45.0)] {
            let drill = make_cylinder([x, y, -2.0], 3.0, 24.0).expect("drill");
            part = boolean(part, drill, BooleanOp::Subtract)
                .expect("subtract")
                .expect("subtract body");
        }
        let (record, _) = part.to_record().expect("to_record");
        Arc::new(record)
    }

    #[test]
    fn cache_hits_and_ptr_eq_across_same_and_aliased_brep_keys() {
        let cache = MfgModelCache::with_capacity(16);
        let brep = make_box_brep([40.0, 20.0, 10.0]);

        let m1 = cache
            .get_or_build("step:abc:0.0", Arc::clone(&brep))
            .expect("first build");
        let m2 = cache
            .get_or_build("step:abc:0.0", Arc::clone(&brep))
            .expect("second hit");
        assert!(Arc::ptr_eq(&m1, &m2));

        // Cross-key lookup for the exact same `Arc<Brep>` (e.g. `solidcore_mesh` using
        // `key_for_brep_arc` after ingestion keyed by `step:sha:node`) also hits zero-copy!
        let ptr_key = MfgModelCache::key_for_brep_arc(&brep);
        let m3 = cache
            .get_or_build(&ptr_key, Arc::clone(&brep))
            .expect("aliased brep ptr hit");
        assert!(Arc::ptr_eq(&m1, &m3));

        let stats = cache.stats();
        assert_eq!(stats.misses, 1);
        assert_eq!(stats.hits, 2);
        assert_eq!(stats.entries, 1);
        assert_eq!(stats.evictions, 0);
    }

    #[test]
    fn cache_single_flight_coalesces_concurrent_builders() {
        let cache = Arc::new(MfgModelCache::with_capacity(16));
        let brep = make_holed_block_with_wall_brep();
        let threads = 6usize;
        let barrier = Arc::new(Barrier::new(threads));

        let handles: Vec<_> = (0..threads)
            .map(|_| {
                let cache = Arc::clone(&cache);
                let brep = Arc::clone(&brep);
                let barrier = Arc::clone(&barrier);
                std::thread::spawn(move || {
                    barrier.wait();
                    cache
                        .get_or_build("concurrent-key", brep)
                        .expect("concurrent get_or_build")
                })
            })
            .collect();

        let models: Vec<Arc<MfgPartModel>> =
            handles.into_iter().map(|h| h.join().expect("join")).collect();
        for m in &models[1..] {
            assert!(
                Arc::ptr_eq(&models[0], m),
                "all concurrent callers must receive the exact same Arc<MfgPartModel>"
            );
        }

        let stats = cache.stats();
        assert_eq!(stats.misses, 1, "solid must be built exactly once");
        assert_eq!(stats.hits + stats.coalesced, (threads - 1) as u64);
        assert_eq!(stats.entries, 1);
    }

    #[test]
    fn cache_lru_eviction_and_zero_capacity_bypass() {
        let cache = MfgModelCache::with_capacity(1);
        let brep_a = make_box_brep([20.0, 20.0, 10.0]);
        let brep_b = make_box_brep([30.0, 15.0, 8.0]);

        let ma = cache.get_or_build("solid-a", Arc::clone(&brep_a)).unwrap();
        let mb = cache.get_or_build("solid-b", Arc::clone(&brep_b)).unwrap();
        assert!(!Arc::ptr_eq(&ma, &mb));
        let stats = cache.stats();
        assert_eq!(stats.entries, 1);
        assert_eq!(stats.evictions, 1);

        let disabled = MfgModelCache::with_capacity(0);
        let d1 = disabled.get_or_build("k", Arc::clone(&brep_a)).unwrap();
        let d2 = disabled.get_or_build("k", Arc::clone(&brep_a)).unwrap();
        assert!(!Arc::ptr_eq(&d1, &d2));
        assert_eq!(disabled.stats().entries, 0);
        assert_eq!(disabled.stats().misses, 2);
    }

    #[test]
    fn summary_respects_lazy_tier1_and_counts_obstructed_placements() {
        let brep = make_holed_block_with_wall_brep();
        let model = MfgPartModel::from_brep(brep).expect("from_brep");

        let tier0_only = MfgModelSummary::from_model(&model, false);
        assert!(tier0_only.face_count >= 10);
        assert!(tier0_only.edge_count >= 20);
        assert_eq!(tier0_only.total_features, 0);
        assert!(!model.is_feature_graph_computed());
        assert!(!model.is_bvh_computed());

        let full = MfgModelSummary::from_model(&model, true);
        assert!(model.is_feature_graph_computed());
        assert!(model.is_bvh_computed());
        assert!(full.total_features >= 4);
        assert!(full.unique_feature_prototypes >= 1);
        assert!(full.total_feature_placements >= 4);
        assert!(full.obstructed_feature_placements >= 1);
        assert!(full.feature_dedup_ratio > 0.0);
    }
}
