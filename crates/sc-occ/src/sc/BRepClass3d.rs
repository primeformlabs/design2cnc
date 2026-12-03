//! Pure-Rust SolidCore implementation of `OCC.Core.BRepClass3d` (`BRepClass3d_SolidClassifier`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, gp_Trsf};
use crate::sc::TopAbs::{TopAbs_IN, TopAbs_ON, TopAbs_OUT, TopAbs_State, TopAbs_UNKNOWN};
use crate::sc::TopoDS::{ShapeBody, TopoDS_Shape};
use solidcore_ops::measure::PointClass;
use std::sync::Arc;

struct SolidEntry {
    body: Arc<ShapeBody>,
    inv_trsf: Option<gp_Trsf>,
    bounds: Option<([f64; 3], [f64; 3])>,
    all_faces: Vec<usize>,
}

pub struct BRepClass3d_SolidClassifier {
    entries: Vec<SolidEntry>,
    state: TopAbs_State,
}

impl BRepClass3d_SolidClassifier {
    pub fn new(shape: &TopoDS_Shape) -> OccResult<Self> {
        let mut raw = Vec::new();
        shape.collect_bodies(&mut raw);
        let mut entries = Vec::with_capacity(raw.len());
        for (body, loc) in raw {
            let inv_trsf = if loc.IsIdentity() {
                None
            } else {
                Some(loc.Transformation().Inverted()?)
            };
            let bounds = body
                .body_and_order()
                .ok()
                .and_then(|(b, _)| b.bounds().ok());
            let all_faces = (0..body.brep.faces.len()).collect();
            entries.push(SolidEntry {
                body,
                inv_trsf,
                bounds,
                all_faces,
            });
        }
        Ok(Self {
            entries,
            state: TopAbs_OUT,
        })
    }

    pub fn new_with_point(shape: &TopoDS_Shape, pnt: &gp_Pnt, tol: f64) -> OccResult<Self> {
        let mut clf = Self::new(shape)?;
        clf.Perform(pnt, tol)?;
        Ok(clf)
    }

    pub fn Perform(&mut self, pnt: &gp_Pnt, tol: f64) -> OccResult<()> {
        let p = pnt.as_array();
        if !p.iter().all(|x| x.is_finite()) {
            return Err(OccError::Runtime(
                "BRepClass3d_SolidClassifier::Perform: non-finite point".into(),
            ));
        }
        let tol = if tol.is_finite() && tol > 0.0 {
            tol
        } else {
            1e-7
        };
        let mut state = TopAbs_OUT;
        for entry in &self.entries {
            let lp = match &entry.inv_trsf {
                Some(inv) => inv.apply_point(p),
                None => p,
            };
            if let Some((lo, hi)) = entry.bounds {
                if (0..3).any(|i| lp[i] < lo[i] - tol || lp[i] > hi[i] + tol) {
                    continue;
                }
            }
            let (sc_body, order) = entry.body.body_and_order()?;
            // Boundary check within caller's `tol` first.
            if !entry.all_faces.is_empty() {
                if let Ok(Some(closest)) =
                    sc_body.closest_to_point(order, &entry.all_faces, &[], lp)
                {
                    if closest.distance <= tol {
                        state = TopAbs_ON;
                        continue;
                    }
                }
            }
            if entry.body.has_closed_solid() {
                match sc_body.classify_point(lp) {
                    Ok(PointClass::Inside) => {
                        self.state = TopAbs_IN;
                        return Ok(());
                    }
                    Ok(PointClass::OnBoundary) => {
                        state = TopAbs_ON;
                    }
                    Ok(PointClass::Outside) => {}
                    Err(_) => {
                        if state == TopAbs_OUT {
                            state = TopAbs_UNKNOWN;
                        }
                    }
                }
            }
        }
        self.state = state;
        Ok(())
    }

    pub fn State(&self) -> TopAbs_State {
        self.state
    }
}
