//! Tier 0 `MassAndFrame`: exact mass properties, principal inertia frame, OBB, and stock frame.

use d2cnc_cad::types::{BoundingBox, OrientedBoundingBox, StockFrame, Vec3};
use serde::{Deserialize, Serialize};
use solidcore::topology::brep::p2::is_manifold_solid;
use solidcore_ops::Body;
use solidcore_record::brep::{Brep, Shell};

use crate::error::{MfgModelError, Result};
use crate::math::{dot, frame_matrix, invert_orthogonal_mat4, sub, symmetric_eigen_3x3, IDENTITY_MAT4};

const MASS_ACCURACY: f64 = 1e-7;

/// Exact mass properties, principal axes, local AABB, OBB, and canonical stock frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MassAndFrame {
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub center_of_mass_mm: Vec3,
    pub principal_moments_mm5: [f64; 3],
    pub principal_axes: [Vec3; 3],
    pub local_aabb_mm: BoundingBox,
    pub oriented_bbox_mm: OrientedBoundingBox,
    pub stock_frame: StockFrame,
    pub closed_shells: bool,
    pub valid_solid: bool,
}

impl MassAndFrame {
    /// Compute exact Tier 0 mass properties and bounding frames directly from Layer 1.
    pub(crate) fn compute(body: &Body, brep: &Brep) -> Result<Self> {
        let (min, max) = body
            .bounds()
            .map_err(|e| MfgModelError::Geometry(format!("bounds: {e}")))?;
        let local_aabb_mm = BoundingBox::new(min, max);

        let closed_shells = brep.regions.len() > 1
            && brep
                .shells
                .iter()
                .any(|s| matches!(s, Shell::Faces { faces, .. } if !faces.is_empty()));

        let valid_solid = closed_shells
            && is_manifold_solid(&body.kernel()).unwrap_or(false);

        let (volume_mm3, surface_area_mm2, center_of_mass_mm, principal_moments_mm5, principal_axes) =
            if closed_shells {
                match body.mass_properties(MASS_ACCURACY) {
                    Ok(props) => {
                        let (moments, axes) = symmetric_eigen_3x3(props.inertia_tensor());
                        (
                            props.volume.abs(),
                            props.area.abs(),
                            props.centroid,
                            moments,
                            axes,
                        )
                    }
                    Err(_) => {
                        let area = body.area(MASS_ACCURACY).unwrap_or(0.0).abs();
                        (
                            0.0,
                            area,
                            local_aabb_mm.center(),
                            [0.0; 3],
                            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                        )
                    }
                }
            } else {
                let area = body.area(MASS_ACCURACY).unwrap_or(0.0).abs();
                (
                    0.0,
                    area,
                    local_aabb_mm.center(),
                    [0.0; 3],
                    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                )
            };

        let oriented_bbox_mm = compute_obb(brep, local_aabb_mm, principal_axes);
        let stock_frame = build_stock_frame(local_aabb_mm, &oriented_bbox_mm);

        Ok(Self {
            volume_mm3,
            surface_area_mm2,
            center_of_mass_mm,
            principal_moments_mm5,
            principal_axes,
            local_aabb_mm,
            oriented_bbox_mm,
            stock_frame,
            closed_shells,
            valid_solid,
        })
    }
}

fn compute_obb(brep: &Brep, local_aabb: BoundingBox, principal_axes: [Vec3; 3]) -> OrientedBoundingBox {
    let query = solidcore_ops::query::Query::new(brep);
    let mut pts: Vec<Vec3> = brep.vertices.iter().map(|v| v.point).collect();
    for (ei, edge) in brep.edges.iter().enumerate() {
        let [lo, hi] = edge.interval;
        for step in 1..8 {
            let t = lo + (hi - lo) * (step as f64 / 8.0);
            if let Some((p, _)) = query.edge_at(ei, t) {
                pts.push([p.x, p.y, p.z]);
            }
        }
    }

    let aabb_obb = obb_from_axes(&local_aabb.center(), [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], &local_aabb);
    if pts.is_empty() {
        return aabb_obb;
    }

    let origin = local_aabb.center();
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for p in &pts {
        let rel = sub(*p, origin);
        for k in 0..3 {
            let proj = dot(rel, principal_axes[k]);
            if proj < min_p[k] {
                min_p[k] = proj;
            }
            if proj > max_p[k] {
                max_p[k] = proj;
            }
        }
    }

    if !min_p.iter().chain(&max_p).all(|x| x.is_finite()) {
        return aabb_obb;
    }

    let extents = [
        (max_p[0] - min_p[0]).max(0.0),
        (max_p[1] - min_p[1]).max(0.0),
        (max_p[2] - min_p[2]).max(0.0),
    ];
    let half_extents = extents.map(|e| e * 0.5);
    let vol = extents[0] * extents[1] * extents[2];
    if vol < aabb_obb.volume_mm3 * 0.999 {
        let mid_local = [
            0.5 * (min_p[0] + max_p[0]),
            0.5 * (min_p[1] + max_p[1]),
            0.5 * (min_p[2] + max_p[2]),
        ];
        let mut center = origin;
        for k in 0..3 {
            for j in 0..3 {
                center[j] += principal_axes[k][j] * mid_local[k];
            }
        }
        OrientedBoundingBox {
            center,
            axes: principal_axes,
            half_extents,
            extents,
            volume_mm3: vol,
        }
    } else {
        aabb_obb
    }
}

fn obb_from_axes(center: &Vec3, axes: [Vec3; 3], aabb: &BoundingBox) -> OrientedBoundingBox {
    let extents = aabb.extents();
    OrientedBoundingBox {
        center: *center,
        axes,
        half_extents: extents.map(|e| e * 0.5),
        extents,
        volume_mm3: aabb.volume(),
    }
}

fn build_stock_frame(local_aabb: BoundingBox, obb: &OrientedBoundingBox) -> StockFrame {
    let use_obb = obb.volume_mm3 < local_aabb.volume() * 0.95;
    if use_obb {
        let stock_to_world = frame_matrix(obb.center, obb.axes[0], obb.axes[1], obb.axes[2]);
        let assembly_to_stock = invert_orthogonal_mat4(&stock_to_world);
        StockFrame {
            schema: 1,
            source: "principal_axes".into(),
            units: "mm".into(),
            assembly_to_stock,
            finished_bounds_mm: BoundingBox::new(
                obb.half_extents.map(|x| -x),
                obb.half_extents,
            ),
        }
    } else {
        let center = local_aabb.center();
        let half = local_aabb.extents().map(|x| x * 0.5);
        let mut mat = IDENTITY_MAT4;
        for i in 0..3 {
            mat[i][3] = -center[i];
        }
        StockFrame {
            schema: 1,
            source: "part_step_axes".into(),
            units: "mm".into(),
            assembly_to_stock: mat,
            finished_bounds_mm: BoundingBox::new(half.map(|x| -x), half),
        }
    }
}
