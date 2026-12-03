//! Cross-target monotonic timer and wall-clock helpers that never panic on `wasm32-unknown-unknown`.
//!
//! On native targets, [`MonotonicTimer`] wraps [`std::time::Instant`] and the Unix timestamp helpers
//! delegate to [`std::time::SystemTime::now`]. On `wasm32`, where `std::time::Instant::now()` and
//! `std::time::SystemTime::now()` panic at runtime because there is no ambient OS clock, these
//! helpers compile to zero-cost deterministic stubs returning zero durations/timestamps.

use std::time::Duration;

/// Lightweight monotonic stopwatch safe on both native targets and `wasm32-unknown-unknown`.
#[derive(Debug, Clone, Copy)]
pub struct MonotonicTimer {
    #[cfg(not(target_arch = "wasm32"))]
    started: std::time::Instant,
}

impl MonotonicTimer {
    /// Start a new monotonic timer.
    #[inline]
    pub fn now() -> Self {
        Self {
            #[cfg(not(target_arch = "wasm32"))]
            started: std::time::Instant::now(),
        }
    }

    /// Alias for [`MonotonicTimer::now`].
    #[inline]
    pub fn start() -> Self {
        Self::now()
    }

    /// Elapsed duration since this timer was created (`Duration::ZERO` on `wasm32`).
    #[inline]
    pub fn elapsed(&self) -> Duration {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.started.elapsed()
        }
        #[cfg(target_arch = "wasm32")]
        {
            Duration::ZERO
        }
    }

    /// Elapsed seconds as `f64` (`0.0` on `wasm32`).
    #[inline]
    pub fn elapsed_secs_f64(&self) -> f64 {
        self.elapsed().as_secs_f64()
    }

    /// Elapsed milliseconds as `f64` (`0.0` on `wasm32`).
    #[inline]
    pub fn elapsed_ms(&self) -> f64 {
        self.elapsed().as_secs_f64() * 1000.0
    }

    /// Returns `true` if `self.elapsed() >= budget` (always `false` on `wasm32`).
    #[inline]
    pub fn exceeded(&self, budget: Duration) -> bool {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.started.elapsed() >= budget
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = budget;
            false
        }
    }

    /// Create a deadline `budget` after `now` (never expires on `wasm32`).
    #[inline]
    pub fn deadline(budget: Duration) -> MonotonicDeadline {
        MonotonicDeadline::after(budget)
    }
}

/// Cross-target monotonic deadline that never panics on `wasm32-unknown-unknown`.
#[derive(Debug, Clone, Copy)]
pub struct MonotonicDeadline {
    #[cfg(not(target_arch = "wasm32"))]
    deadline: std::time::Instant,
}

impl MonotonicDeadline {
    /// Create a deadline `budget` from now.
    #[inline]
    pub fn after(budget: Duration) -> Self {
        #[cfg(target_arch = "wasm32")]
        let _ = budget;
        Self {
            #[cfg(not(target_arch = "wasm32"))]
            deadline: std::time::Instant::now() + budget,
        }
    }

    /// Create a deadline `budget_secs` seconds from now (clamped to `>= 0.0`).
    #[inline]
    pub fn after_secs_f64(budget_secs: f64) -> Self {
        Self::after(Duration::from_secs_f64(budget_secs.max(0.0)))
    }

    /// Returns `true` when the deadline has been reached (`false` on `wasm32`).
    #[inline]
    pub fn is_expired(&self) -> bool {
        #[cfg(not(target_arch = "wasm32"))]
        {
            std::time::Instant::now() >= self.deadline
        }
        #[cfg(target_arch = "wasm32")]
        {
            false
        }
    }
}

/// Current Unix epoch time in seconds (`0.0` on `wasm32`).
#[inline]
pub fn unix_timestamp_secs_f64() -> f64 {
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0)
    }
    #[cfg(target_arch = "wasm32")]
    {
        0.0
    }
}

/// Current Unix epoch time in microseconds (`0` on `wasm32`).
#[inline]
pub fn unix_timestamp_micros() -> i64 {
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_micros() as i64)
            .unwrap_or(0)
    }
    #[cfg(target_arch = "wasm32")]
    {
        0
    }
}

/// Current Unix epoch time in nanoseconds (`0` on `wasm32`).
#[inline]
pub fn unix_timestamp_nanos() -> u128 {
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    }
    #[cfg(target_arch = "wasm32")]
    {
        0
    }
}
