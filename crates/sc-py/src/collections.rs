//! Python collection, ordering, slicing, range, and string helpers (see rust/PLAN.md section 8):
//! `max/min(..., key=)`, `sorted`, `py_idx`, `py_slice`, `py_range`, `py_split`, `py_strip`.

use crate::error::{ScError, ScResult};
use std::cmp::Ordering;

/// Wrapper for `f64` enabling total ordering matching Python numeric sort order
/// (`-0.0 == 0.0`, NaN ordered last to avoid panics).
#[derive(Debug, Copy, Clone)]
pub struct PyFloat(pub f64);

impl PartialEq for PyFloat {
    fn eq(&self, other: &Self) -> bool {
        if self.0.is_nan() && other.0.is_nan() {
            true
        } else {
            self.0 == other.0
        }
    }
}

impl Eq for PyFloat {}

impl PartialOrd for PyFloat {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for PyFloat {
    fn cmp(&self, other: &Self) -> Ordering {
        if self.0.is_nan() && other.0.is_nan() {
            Ordering::Equal
        } else if self.0.is_nan() {
            Ordering::Greater
        } else if other.0.is_nan() {
            Ordering::Less
        } else if self.0 < other.0 {
            Ordering::Less
        } else if self.0 > other.0 {
            Ordering::Greater
        } else {
            // Note: -0.0 and +0.0 compare Equal, matching Python!
            Ordering::Equal
        }
    }
}

/// Python `max(iterable, key=f)`: returns the **FIRST** element attaining the maximum key.
/// (Rust's `Iterator::max_by_key` returns the *last* element on ties, which silently differs!)
pub fn py_max_by_key<T, K, F, I>(iter: I, mut key_fn: F) -> Option<T>
where
    I: IntoIterator<Item = T>,
    K: Ord,
    F: FnMut(&T) -> K,
{
    let mut it = iter.into_iter();
    let mut best = it.next()?;
    let mut best_key = key_fn(&best);
    for item in it {
        let k = key_fn(&item);
        if k > best_key {
            best = item;
            best_key = k;
        }
    }
    Some(best)
}

/// Python `min(iterable, key=f)`: returns the **FIRST** element attaining the minimum key.
pub fn py_min_by_key<T, K, F, I>(iter: I, mut key_fn: F) -> Option<T>
where
    I: IntoIterator<Item = T>,
    K: Ord,
    F: FnMut(&T) -> K,
{
    let mut it = iter.into_iter();
    let mut best = it.next()?;
    let mut best_key = key_fn(&best);
    for item in it {
        let k = key_fn(&item);
        if k < best_key {
            best = item;
            best_key = k;
        }
    }
    Some(best)
}

/// Python `max(iterable, key=f)` returning `ValueError` on empty sequence.
pub fn py_max_by_key_or_err<T, K, F, I>(iter: I, key_fn: F) -> ScResult<T>
where
    I: IntoIterator<Item = T>,
    K: Ord,
    F: FnMut(&T) -> K,
{
    py_max_by_key(iter, key_fn)
        .ok_or_else(|| ScError::ValueError("max() arg is an empty sequence".into()))
}

/// Python `min(iterable, key=f)` returning `ValueError` on empty sequence.
pub fn py_min_by_key_or_err<T, K, F, I>(iter: I, key_fn: F) -> ScResult<T>
where
    I: IntoIterator<Item = T>,
    K: Ord,
    F: FnMut(&T) -> K,
{
    py_min_by_key(iter, key_fn)
        .ok_or_else(|| ScError::ValueError("min() arg is an empty sequence".into()))
}

/// Python `list.sort(key=f, reverse=...)` — guaranteed stable (`sort_by`).
/// Computes keys once (Schwartzian transform), matching Python's `list.sort`.
pub fn py_sort_by_key<T, K, F>(slice: &mut [T], mut key_fn: F, reverse: bool)
where
    K: Ord,
    F: FnMut(&T) -> K,
{
    let mut keyed: Vec<(K, usize)> = slice
        .iter()
        .enumerate()
        .map(|(idx, item)| (key_fn(item), idx))
        .collect();
    if reverse {
        // Stable reverse sort: higher keys first, preserving original order on equal keys!
        keyed.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
    } else {
        keyed.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    }
    // Apply permutation in place
    let mut visited = vec![false; slice.len()];
    for start in 0..slice.len() {
        if visited[start] || keyed[start].1 == start {
            visited[start] = true;
            continue;
        }
        let mut cur = start;
        while !visited[cur] {
            visited[cur] = true;
            let next = keyed[cur].1;
            if !visited[next] {
                slice.swap(cur, next);
            }
            cur = next;
        }
    }
}

/// Python `sorted(iterable, key=f, reverse=...)` — guaranteed stable.
pub fn py_sorted_by_key<T, K, F, I>(iter: I, key_fn: F, reverse: bool) -> Vec<T>
where
    I: IntoIterator<Item = T>,
    K: Ord,
    F: FnMut(&T) -> K,
{
    let mut v: Vec<T> = iter.into_iter().collect();
    py_sort_by_key(&mut v, key_fn, reverse);
    v
}

/// Python `sorted(iterable, reverse=...)` — guaranteed stable.
pub fn py_sorted<T: Ord, I: IntoIterator<Item = T>>(iter: I, reverse: bool) -> Vec<T> {
    let mut v: Vec<T> = iter.into_iter().collect();
    if reverse {
        v.sort_by(|a, b| b.cmp(a));
    } else {
        v.sort();
    }
    v
}

/// Python `a[idx]` index normalization supporting negative indices (`a[-1]`).
#[inline]
pub fn py_idx(len: usize, idx: isize) -> ScResult<usize> {
    let adjusted = if idx < 0 { (len as isize) + idx } else { idx };
    if adjusted < 0 || (adjusted as usize) >= len {
        return Err(ScError::IndexError(format!(
            "list index {idx} out of range (len {len})"
        )));
    }
    Ok(adjusted as usize)
}

/// Python `a[idx]` borrow helper.
#[inline]
pub fn py_get<T>(slice: &[T], idx: isize) -> ScResult<&T> {
    let i = py_idx(slice.len(), idx)?;
    Ok(&slice[i])
}

/// Python `a[idx]` mutable borrow helper.
#[inline]
pub fn py_get_mut<T>(slice: &mut [T], idx: isize) -> ScResult<&mut T> {
    let i = py_idx(slice.len(), idx)?;
    Ok(&mut slice[i])
}

/// Python slice `a[start:stop:step]` matching CPython `PySlice_AdjustIndices`.
pub fn py_slice<T: Clone>(
    slice: &[T],
    start: Option<isize>,
    stop: Option<isize>,
    step: Option<isize>,
) -> ScResult<Vec<T>> {
    let step = step.unwrap_or(1);
    if step == 0 {
        return Err(ScError::ValueError("slice step cannot be zero".into()));
    }
    let len = slice.len() as isize;

    let (mut cur, bound) = if step > 0 {
        let mut s = start.unwrap_or(0);
        let mut e = stop.unwrap_or(len);
        if s < 0 {
            s += len;
            if s < 0 {
                s = 0;
            }
        } else if s > len {
            s = len;
        }
        if e < 0 {
            e += len;
            if e < 0 {
                e = 0;
            }
        } else if e > len {
            e = len;
        }
        (s, e)
    } else {
        let mut s = start.unwrap_or(len - 1);
        let mut e = stop.unwrap_or(-len - 1);
        if s < 0 {
            s += len;
            if s < -1 {
                s = -1;
            }
        } else if s >= len {
            s = len - 1;
        }
        if e < 0 {
            e += len;
            if e < -1 {
                e = -1;
            }
        } else if e >= len {
            e = len - 1;
        }
        (s, e)
    };

    let mut out = Vec::new();
    if step > 0 {
        while cur < bound {
            out.push(slice[cur as usize].clone());
            cur += step;
        }
    } else {
        while cur > bound {
            out.push(slice[cur as usize].clone());
            cur += step;
        }
    }
    Ok(out)
}

/// Python `range(start, stop, step)` supporting both positive and negative steps.
pub fn py_range(start: i64, stop: i64, step: i64) -> ScResult<Vec<i64>> {
    if step == 0 {
        return Err(ScError::ValueError("range() arg 3 must not be zero".into()));
    }
    let mut out = Vec::new();
    let mut cur = start;
    if step > 0 {
        while cur < stop {
            out.push(cur);
            cur = match cur.checked_add(step) {
                Some(v) => v,
                None => break,
            };
        }
    } else {
        while cur > stop {
            out.push(cur);
            cur = match cur.checked_add(step) {
                Some(v) => v,
                None => break,
            };
        }
    }
    Ok(out)
}

/// Python `str.split(sep=None, maxsplit=-1)`.
///
/// - `sep == None`: splits on runs of Unicode whitespace and ignores leading/trailing whitespace.
/// - `sep == Some("")`: returns `ValueError("empty separator")`.
/// - `sep == Some(p)`: literal delimiter split preserving empty segments.
pub fn py_split(s: &str, sep: Option<&str>, maxsplit: Option<isize>) -> ScResult<Vec<String>> {
    let limit = maxsplit.unwrap_or(-1);
    match sep {
        None => {
            if limit == 0 {
                let trimmed = s.trim();
                return Ok(if trimmed.is_empty() {
                    Vec::new()
                } else {
                    vec![trimmed.to_string()]
                });
            }
            if limit < 0 {
                return Ok(s.split_whitespace().map(str::to_string).collect());
            }
            let max_s = limit as usize;
            let mut out = Vec::new();
            let mut rest = s.trim_start();
            let mut splits = 0usize;
            while !rest.is_empty() {
                if splits == max_s {
                    out.push(rest.to_string());
                    break;
                }
                match rest.find(char::is_whitespace) {
                    Some(idx) => {
                        out.push(rest[..idx].to_string());
                        rest = rest[idx..].trim_start();
                        splits += 1;
                    }
                    None => {
                        out.push(rest.to_string());
                        break;
                    }
                }
            }
            Ok(out)
        }
        Some("") => Err(ScError::ValueError("empty separator".into())),
        Some(p) => {
            if limit < 0 {
                Ok(s.split(p).map(str::to_string).collect())
            } else {
                Ok(s.splitn((limit as usize) + 1, p)
                    .map(str::to_string)
                    .collect())
            }
        }
    }
}

/// Python `str.strip(chars=None)`.
pub fn py_strip<'a>(s: &'a str, chars: Option<&str>) -> &'a str {
    match chars {
        None => s.trim(),
        Some(cs) => s.trim_matches(|c| cs.contains(c)),
    }
}

/// Python `str.lstrip(chars=None)`.
pub fn py_lstrip<'a>(s: &'a str, chars: Option<&str>) -> &'a str {
    match chars {
        None => s.trim_start(),
        Some(cs) => s.trim_start_matches(|c| cs.contains(c)),
    }
}

/// Python `str.rstrip(chars=None)`.
pub fn py_rstrip<'a>(s: &'a str, chars: Option<&str>) -> &'a str {
    match chars {
        None => s.trim_end(),
        Some(cs) => s.trim_end_matches(|c| cs.contains(c)),
    }
}

/// Python `str.lower()`.
pub fn py_lower(s: &str) -> String {
    s.to_lowercase()
}

/// Python `str.upper()`.
pub fn py_upper(s: &str) -> String {
    s.to_uppercase()
}

/// Python `str.casefold()` (handles Unicode sharp-s `ß` -> `ss` plus lowercase).
pub fn py_casefold(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            'ß' | 'ẞ' => out.push_str("ss"),
            'İ' => out.push_str("i\u{0307}"),
            'ς' => out.push('σ'),
            _ => {
                for lc in ch.to_lowercase() {
                    out.push(lc);
                }
            }
        }
    }
    out
}
