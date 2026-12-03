//! Pure-Rust `OCC.Core.GeomLProp` (`GeomLProp_SLProps`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Dir, gp_Pnt, v3_cross, v3_norm};
use crate::sc::Geom::Geom_Surface;

#[derive(Debug, Clone)]
pub struct GeomLProp_SLProps {
    val: gp_Pnt,
    normal: Option<gp_Dir>,
}

impl GeomLProp_SLProps {
    pub fn new(surf: &Geom_Surface, u: f64, v: f64, _n: i32, res: f64) -> OccResult<Self> {
        let (p, du, dv) = surf.eval_point_and_derivs(u, v)?;
        let n = v3_cross(du, dv);
        let normal = if v3_norm(n) > res.max(1e-15) {
            gp_Dir::from_array(n).ok()
        } else {
            None
        };
        Ok(Self {
            val: gp_Pnt::from_array(p),
            normal,
        })
    }

    pub fn IsNormalDefined(&mut self) -> bool {
        self.normal.is_some()
    }

    pub fn Normal(&mut self) -> OccResult<gp_Dir> {
        self.normal
            .ok_or_else(|| OccError::Runtime("GeomLProp_SLProps::Normal: undefined normal".into()))
    }

    pub fn Value(&self) -> OccResult<gp_Pnt> {
        Ok(self.val)
    }
}
