//! Pure-Rust `OCC.Core.GProp` (`GProp_GProps`, `GProp_PrincipalProps`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, gp_Vec, v3_cross};
use solidcore::geom::matrix::Matrix as EigenMatrix;

#[derive(Debug, Clone)]
pub struct GProp_GProps {
    pub(crate) mass: f64,
    pub(crate) com: [f64; 3],
    /// Symmetric 3x3 inertia tensor about the centre of mass.
    pub(crate) inertia: [[f64; 3]; 3],
}

impl Default for GProp_GProps {
    fn default() -> Self {
        Self::new()
    }
}

impl GProp_GProps {
    pub fn new() -> Self {
        Self {
            mass: 0.0,
            com: [0.0; 3],
            inertia: [[0.0; 3]; 3],
        }
    }

    pub(crate) fn set(&mut self, mass: f64, com: [f64; 3], inertia: [[f64; 3]; 3]) {
        self.mass = mass;
        self.com = com;
        self.inertia = inertia;
    }

    /// Combine another body's properties into `self` using the parallel-axis theorem.
    pub(crate) fn combine(&mut self, mass: f64, com: [f64; 3], inertia: [[f64; 3]; 3]) {
        if !mass.is_finite() || mass.abs() <= 0.0 {
            return;
        }
        if self.mass.abs() <= 0.0 {
            self.set(mass, com, inertia);
            return;
        }
        let total = self.mass + mass;
        if total.abs() <= 1e-30 {
            return;
        }
        let new_com = [
            (self.mass * self.com[0] + mass * com[0]) / total,
            (self.mass * self.com[1] + mass * com[1]) / total,
            (self.mass * self.com[2] + mass * com[2]) / total,
        ];
        let shift = |m: f64, c: [f64; 3], mut i_mat: [[f64; 3]; 3]| -> [[f64; 3]; 3] {
            let d = [c[0] - new_com[0], c[1] - new_com[1], c[2] - new_com[2]];
            let d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
            for r in 0..3 {
                for col in 0..3 {
                    let delta = if r == col { d2 } else { 0.0 } - d[r] * d[col];
                    i_mat[r][col] += m * delta;
                }
            }
            i_mat
        };
        let i1 = shift(self.mass, self.com, self.inertia);
        let i2 = shift(mass, com, inertia);
        let mut out = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = i1[r][c] + i2[r][c];
            }
        }
        self.mass = total;
        self.com = new_com;
        self.inertia = out;
    }

    pub fn Mass(&self) -> f64 {
        self.mass
    }

    pub fn CentreOfMass(&self) -> OccResult<gp_Pnt> {
        Ok(gp_Pnt::from_array(self.com))
    }

    pub fn PrincipalProperties(&self) -> OccResult<GProp_PrincipalProps> {
        let flat: Vec<f64> = self.inertia.iter().flatten().copied().collect();
        if flat.iter().all(|v| v.abs() <= 1e-30) {
            return Ok(GProp_PrincipalProps {
                moments: [0.0, 0.0, 0.0],
                axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            });
        }
        let (values, vectors) = EigenMatrix::from_row_major(3, 3, flat)
            .and_then(|mut m| m.compute_3x3_eigen_vectors())
            .map_err(|e| OccError::Runtime(format!("PrincipalProperties eigen failed: {e}")))?;
        let mut order = [0usize, 1, 2];
        order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
        let mut axes = order.map(|i| [vectors[i].x, vectors[i].y, vectors[i].z]);
        axes[2] = v3_cross(axes[0], axes[1]);
        Ok(GProp_PrincipalProps {
            moments: [values[order[0]], values[order[1]], values[order[2]]],
            axes,
        })
    }
}

#[derive(Debug, Clone)]
pub struct GProp_PrincipalProps {
    moments: [f64; 3],
    axes: [[f64; 3]; 3],
}

impl GProp_PrincipalProps {
    pub fn Moments(&self) -> OccResult<(f64, f64, f64)> {
        Ok((self.moments[0], self.moments[1], self.moments[2]))
    }
    pub fn FirstAxisOfInertia(&self) -> gp_Vec {
        gp_Vec::from_array(self.axes[0])
    }
    pub fn SecondAxisOfInertia(&self) -> gp_Vec {
        gp_Vec::from_array(self.axes[1])
    }
    pub fn ThirdAxisOfInertia(&self) -> gp_Vec {
        gp_Vec::from_array(self.axes[2])
    }
}
