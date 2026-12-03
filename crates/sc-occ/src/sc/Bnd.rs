//! Pure-Rust `OCC.Core.Bnd` (`Bnd_Box`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::gp_Pnt;

#[derive(Debug, Clone)]
pub struct Bnd_Box {
    pub(crate) void: bool,
    pub(crate) min: [f64; 3],
    pub(crate) max: [f64; 3],
    pub(crate) gap: f64,
}

impl Default for Bnd_Box {
    fn default() -> Self {
        Self::new()
    }
}

impl Bnd_Box {
    pub fn new() -> Self {
        Self {
            void: true,
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
            gap: 0.0,
        }
    }

    pub fn IsVoid(&self) -> bool {
        self.void
    }

    pub fn Enlarge(&mut self, tol: f64) {
        let t = tol.abs();
        if t.is_finite() && t > self.gap {
            self.gap = t;
        }
    }

    pub fn SetGap(&mut self, tol: f64) {
        let t = tol.abs();
        if t.is_finite() {
            self.gap = t;
        }
    }

    pub fn Add(&mut self, p: &gp_Pnt) {
        self.add_xyz(p.as_array());
    }

    pub(crate) fn add_xyz(&mut self, p: [f64; 3]) {
        if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return;
        }
        if self.void {
            self.void = false;
            self.min = p;
            self.max = p;
        } else {
            for i in 0..3 {
                if p[i] < self.min[i] {
                    self.min[i] = p[i];
                }
                if p[i] > self.max[i] {
                    self.max[i] = p[i];
                }
            }
        }
    }

    pub(crate) fn add_bounds(&mut self, min: [f64; 3], max: [f64; 3]) {
        self.add_xyz(min);
        self.add_xyz(max);
    }

    pub(crate) fn add_box(&mut self, other: &Bnd_Box) {
        if other.void {
            return;
        }
        self.add_xyz([
            other.min[0] - other.gap,
            other.min[1] - other.gap,
            other.min[2] - other.gap,
        ]);
        self.add_xyz([
            other.max[0] + other.gap,
            other.max[1] + other.gap,
            other.max[2] + other.gap,
        ]);
    }

    pub fn IsOut(&self, other: &Bnd_Box) -> bool {
        if self.void || other.void {
            return true;
        }
        for i in 0..3 {
            if self.max[i] + self.gap < other.min[i] - other.gap
                || other.max[i] + other.gap < self.min[i] - self.gap
            {
                return true;
            }
        }
        false
    }

    pub fn IsOutPoint(&self, p: &gp_Pnt) -> bool {
        if self.void {
            return true;
        }
        let xyz = p.as_array();
        for i in 0..3 {
            if xyz[i] < self.min[i] - self.gap || xyz[i] > self.max[i] + self.gap {
                return true;
            }
        }
        false
    }

    pub fn Get(&self) -> OccResult<(f64, f64, f64, f64, f64, f64)> {
        if self.void {
            return Err(OccError::Runtime("Bnd_Box::Get: box is void".into()));
        }
        Ok((
            self.min[0] - self.gap,
            self.min[1] - self.gap,
            self.min[2] - self.gap,
            self.max[0] + self.gap,
            self.max[1] + self.gap,
            self.max[2] + self.gap,
        ))
    }
}
