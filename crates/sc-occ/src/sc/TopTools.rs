//! Pure-Rust `OCC.Core.TopTools` (`TopTools_IndexedMapOfShape`,
//! `TopTools_IndexedDataMapOfShapeListOfShape`, `TopTools_ListOfShape`,
//! `TopTools_ListIteratorOfListOfShape`, `TopTools_FormatVersion_VERSION_1`).

#![allow(
    non_camel_case_types,
    non_upper_case_globals,
    non_snake_case,
    dead_code
)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::TopoDS::{TShapeId, TopoDS_Shape};
use std::collections::HashMap;
use std::hash::{Hash, Hasher};

pub const TopTools_FormatVersion_VERSION_1: i32 = 1;

/// Lookup key matching OCCT's `IsSame` semantics (`tshape_id` + quantized `location`).
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
struct SameKey {
    id: TShapeId,
    loc_hash: u64,
}

impl SameKey {
    fn of(s: &TopoDS_Shape) -> Self {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        s.Location().hash_quantized(&mut h);
        Self {
            id: s.tshape_id(),
            loc_hash: h.finish(),
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct TopTools_IndexedMapOfShape {
    items: Vec<TopoDS_Shape>,
    buckets: HashMap<SameKey, Vec<usize>>,
}

impl TopTools_IndexedMapOfShape {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn Size(&self) -> i32 {
        self.items.len() as i32
    }

    pub fn Extent(&self) -> i32 {
        self.Size()
    }

    pub fn Add(&mut self, s: &TopoDS_Shape) -> OccResult<i32> {
        let key = SameKey::of(s);
        if let Some(idxs) = self.buckets.get(&key) {
            for &i in idxs {
                if self.items[i].IsSame(s) {
                    return Ok((i + 1) as i32);
                }
            }
        }
        let idx = self.items.len();
        self.items.push(s.clone());
        self.buckets.entry(key).or_default().push(idx);
        Ok((idx + 1) as i32)
    }

    pub fn FindKey(&self, idx: i32) -> OccResult<TopoDS_Shape> {
        if idx < 1 || (idx as usize) > self.items.len() {
            return Err(OccError::Runtime(format!(
                "TopTools_IndexedMapOfShape::FindKey index {idx} out of range 1..={}",
                self.items.len()
            )));
        }
        Ok(self.items[(idx - 1) as usize].clone())
    }

    pub fn FindIndex(&self, s: &TopoDS_Shape) -> i32 {
        let key = SameKey::of(s);
        if let Some(idxs) = self.buckets.get(&key) {
            for &i in idxs {
                if self.items[i].IsSame(s) {
                    return (i + 1) as i32;
                }
            }
        }
        0
    }

    pub fn Contains(&self, s: &TopoDS_Shape) -> bool {
        self.FindIndex(s) > 0
    }

    pub(crate) fn as_slice(&self) -> &[TopoDS_Shape] {
        &self.items
    }
}

#[derive(Debug, Clone, Default)]
pub struct TopTools_IndexedDataMapOfShapeListOfShape {
    entries: Vec<(TopoDS_Shape, TopTools_ListOfShape)>,
    buckets: HashMap<SameKey, Vec<usize>>,
}

impl TopTools_IndexedDataMapOfShapeListOfShape {
    pub fn new() -> Self {
        Self::default()
    }

    pub(crate) fn add_pair(&mut self, key_shape: &TopoDS_Shape, value_shape: &TopoDS_Shape) {
        let key = SameKey::of(key_shape);
        if let Some(idxs) = self.buckets.get(&key) {
            for &i in idxs {
                if self.entries[i].0.IsSame(key_shape) {
                    self.entries[i].1.items.push(value_shape.clone());
                    return;
                }
            }
        }
        let idx = self.entries.len();
        let mut list = TopTools_ListOfShape::new();
        list.items.push(value_shape.clone());
        self.entries.push((key_shape.clone(), list));
        self.buckets.entry(key).or_default().push(idx);
    }

    pub(crate) fn ensure_key(&mut self, key_shape: &TopoDS_Shape) {
        let key = SameKey::of(key_shape);
        if let Some(idxs) = self.buckets.get(&key) {
            for &i in idxs {
                if self.entries[i].0.IsSame(key_shape) {
                    return;
                }
            }
        }
        let idx = self.entries.len();
        self.entries.push((key_shape.clone(), TopTools_ListOfShape::new()));
        self.buckets.entry(key).or_default().push(idx);
    }

    pub fn Size(&self) -> i32 {
        self.entries.len() as i32
    }

    pub fn FindKey(&self, idx: i32) -> OccResult<TopoDS_Shape> {
        if idx < 1 || (idx as usize) > self.entries.len() {
            return Err(OccError::Runtime(format!(
                "TopTools_IndexedDataMapOfShapeListOfShape::FindKey index {idx} out of range 1..={}",
                self.entries.len()
            )));
        }
        Ok(self.entries[(idx - 1) as usize].0.clone())
    }

    pub fn FindIndex(&self, s: &TopoDS_Shape) -> i32 {
        let key = SameKey::of(s);
        if let Some(idxs) = self.buckets.get(&key) {
            for &i in idxs {
                if self.entries[i].0.IsSame(s) {
                    return (i + 1) as i32;
                }
            }
        }
        0
    }

    pub fn FindFromIndex(&self, idx: i32) -> OccResult<TopTools_ListOfShape> {
        if idx < 1 || (idx as usize) > self.entries.len() {
            return Err(OccError::Runtime(format!(
                "TopTools_IndexedDataMapOfShapeListOfShape::FindFromIndex index {idx} out of range 1..={}",
                self.entries.len()
            )));
        }
        Ok(self.entries[(idx - 1) as usize].1.clone())
    }

    pub fn FindFromKey(&self, s: &TopoDS_Shape) -> OccResult<TopTools_ListOfShape> {
        let idx = self.FindIndex(s);
        if idx <= 0 {
            return Err(OccError::Runtime(
                "TopTools_IndexedDataMapOfShapeListOfShape::FindFromKey: key not found".into(),
            ));
        }
        self.FindFromIndex(idx)
    }
}

#[derive(Debug, Clone, Default)]
pub struct TopTools_ListOfShape {
    pub(crate) items: Vec<TopoDS_Shape>,
}

impl TopTools_ListOfShape {
    pub fn new() -> Self {
        Self::default()
    }

    pub(crate) fn from_vec(items: Vec<TopoDS_Shape>) -> Self {
        Self { items }
    }

    pub(crate) fn as_slice(&self) -> &[TopoDS_Shape] {
        &self.items
    }

    pub fn Size(&self) -> i32 {
        self.items.len() as i32
    }

    pub fn Append(&mut self, s: &TopoDS_Shape) -> OccResult<()> {
        self.items.push(s.clone());
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub struct TopTools_ListIteratorOfListOfShape {
    items: Vec<TopoDS_Shape>,
    index: usize,
}

impl TopTools_ListIteratorOfListOfShape {
    pub fn new(list: &TopTools_ListOfShape) -> Self {
        Self {
            items: list.items.clone(),
            index: 0,
        }
    }

    pub fn More(&self) -> bool {
        self.index < self.items.len()
    }

    pub fn Next(&mut self) {
        if self.index < self.items.len() {
            self.index += 1;
        }
    }

    pub fn Value(&self) -> OccResult<TopoDS_Shape> {
        self.items.get(self.index).cloned().ok_or_else(|| {
            OccError::Runtime("TopTools_ListIteratorOfListOfShape::Value: no more elements".into())
        })
    }
}
