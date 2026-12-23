//! Tier 0 `CoaxialAtlas`: clusters concentric cylinders, cones, tori, and revolved faces
//! into ranked [`AxisFamily`] groups, merging split cylindrical arcs (e.g. interrupted
//! turned journals or split cross-holes) into unified radius buckets.

use d2cnc_cad::types::Vec3;
use serde::{Deserialize, Serialize};

use crate::ids::{AxisFamilyId, FaceId};
use crate::math::{
    canonical_axis, canonical_line_origin, dot, point_to_line_distance, project_bbox,
};
use crate::tier0::mass::MassAndFrame;
use crate::tier0::topology::{FaceAdjacencyGraph, MaterialSide, SurfaceClass};

const AXIS_PARALLEL_DOT: f64 = 0.999;
const AXIS_COLLINEAR_TOL_MM: f64 = 0.05;
const RADIUS_MERGE_TOL_MM: f64 = 0.02;

/// One coaxial radius bucket inside an [`AxisFamily`] (merges split cylindrical arcs!).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CoaxialRadiusBucket {
    pub radius_mm: f64,
    pub material_side: MaterialSide,
    pub face_ids: Vec<FaceId>,
    pub combined_angular_span_deg: f64,
    pub axial_range_mm: [f64; 2],
    pub total_area_mm2: f64,
    /// True when the cylindrical surface is split across multiple faces or interrupted (< 355°).
    pub is_interrupted: bool,
}

/// One ranked coaxial axis family of concentric surfaces of revolution.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AxisFamily {
    pub id: AxisFamilyId,
    /// Canonical point on the axis closest to the world origin.
    pub origin: Vec3,
    /// Canonical unit axis direction.
    pub direction: Vec3,
    pub member_faces: Vec<FaceId>,
    pub external_faces: Vec<FaceId>,
    pub internal_faces: Vec<FaceId>,
    pub concentric_radii_mm: Vec<f64>,
    pub radius_buckets: Vec<CoaxialRadiusBucket>,
    pub axial_range_mm: [f64; 2],
    pub axial_span_mm: f64,
    pub total_area_mm2: f64,
    /// Fraction of the solid's total surface area accounted for by coaxial faces on this axis.
    pub coaxial_area_fraction: f64,
}

/// Complete coaxial axis atlas for a solid.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CoaxialAtlas {
    /// Ranked descending by `total_area_mm2`, then `axial_span_mm`.
    pub families: Vec<AxisFamily>,
    /// Indexed strictly by canonical `FaceId.index()`.
    pub face_to_axis: Vec<Option<AxisFamilyId>>,
}

impl CoaxialAtlas {
    /// Build the `CoaxialAtlas` directly from the Tier 0 `FaceAdjacencyGraph`.
    pub(crate) fn build(mass: &MassAndFrame, topo: &FaceAdjacencyGraph) -> Self {
        struct DraftFamily {
            origin: Vec3,
            direction: Vec3,
            faces: Vec<FaceId>,
        }

        let mut drafts: Vec<DraftFamily> = Vec::new();
        // Spatial hash bucket keyed by quantized canonical direction + origin cell (0.2 mm)
        // so thousands of non-coaxial cylinders (e.g. perforated sheet corner fillets) build in O(C).
        let mut spatial_buckets: std::collections::HashMap<([i64; 3], [i64; 3]), Vec<usize>> =
            std::collections::HashMap::new();
        let cell_size = 0.2_f64;
        for f in &topo.faces {
            if !matches!(
                f.surface_class,
                SurfaceClass::Cylinder
                    | SurfaceClass::Cone
                    | SurfaceClass::Torus
                    | SurfaceClass::Revolved
            ) {
                continue;
            }
            let (Some(raw_origin), Some(raw_axis)) = (f.analytic.origin, f.analytic.axis_or_normal)
            else {
                continue;
            };
            let Some(dir) = canonical_axis(raw_axis) else {
                continue;
            };
            let canon_origin = canonical_line_origin(raw_origin, dir);
            let dir_key = [
                (dir[0] * 20.0).round() as i64,
                (dir[1] * 20.0).round() as i64,
                (dir[2] * 20.0).round() as i64,
            ];
            let orig_cell = [
                (canon_origin[0] / cell_size).floor() as i64,
                (canon_origin[1] / cell_size).floor() as i64,
                (canon_origin[2] / cell_size).floor() as i64,
            ];

            let mut matched_idx = None;
            'search: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let key = (
                            dir_key,
                            [orig_cell[0] + dx, orig_cell[1] + dy, orig_cell[2] + dz],
                        );
                        if let Some(indices) = spatial_buckets.get(&key) {
                            for &idx in indices {
                                let fam = &drafts[idx];
                                if dot(fam.direction, dir).abs() >= AXIS_PARALLEL_DOT
                                    && point_to_line_distance(
                                        canon_origin,
                                        fam.origin,
                                        fam.direction,
                                    ) <= AXIS_COLLINEAR_TOL_MM
                                {
                                    matched_idx = Some(idx);
                                    break 'search;
                                }
                            }
                        }
                    }
                }
            }

            if let Some(idx) = matched_idx {
                drafts[idx].faces.push(f.id);
            } else {
                let idx = drafts.len();
                drafts.push(DraftFamily {
                    origin: canon_origin,
                    direction: dir,
                    faces: vec![f.id],
                });
                spatial_buckets
                    .entry((dir_key, orig_cell))
                    .or_default()
                    .push(idx);
            }
        }

        let total_part_area = mass.surface_area_mm2.max(1e-6);
        let mut families: Vec<AxisFamily> = Vec::with_capacity(drafts.len());

        for draft in drafts {
            let mut external_faces = Vec::new();
            let mut internal_faces = Vec::new();
            let mut total_area = 0.0;
            let mut ax_lo = f64::INFINITY;
            let mut ax_hi = f64::NEG_INFINITY;

            // Group cylinders by (radius, material_side) to merge interrupted arcs!
            let mut buckets: Vec<CoaxialRadiusBucket> = Vec::new();

            for &fid in &draft.faces {
                let f = topo.face(fid);
                total_area += f.area_mm2;
                let [flo, fhi] = project_bbox(&f.aabb_mm, draft.direction);
                if flo < ax_lo {
                    ax_lo = flo;
                }
                if fhi > ax_hi {
                    ax_hi = fhi;
                }
                match f.material_side {
                    MaterialSide::External => external_faces.push(fid),
                    MaterialSide::Internal => internal_faces.push(fid),
                    MaterialSide::Planar => {}
                }

                if f.surface_class == SurfaceClass::Cylinder {
                    if let Some(radius) = f.analytic.radius_mm {
                        let span = f.analytic.angular_span_deg.unwrap_or(0.0);
                        if let Some(bucket) = buckets.iter_mut().find(|b| {
                            b.material_side == f.material_side
                                && (b.radius_mm - radius).abs() <= RADIUS_MERGE_TOL_MM
                                // Merge segments that overlap axially or sit at the same journal radius
                                && (flo <= b.axial_range_mm[1] + 0.1
                                    && fhi >= b.axial_range_mm[0] - 0.1)
                        }) {
                            bucket.face_ids.push(fid);
                            bucket.combined_angular_span_deg =
                                (bucket.combined_angular_span_deg + span).min(360.0);
                            bucket.axial_range_mm[0] = bucket.axial_range_mm[0].min(flo);
                            bucket.axial_range_mm[1] = bucket.axial_range_mm[1].max(fhi);
                            bucket.total_area_mm2 += f.area_mm2;
                        } else {
                            buckets.push(CoaxialRadiusBucket {
                                radius_mm: radius,
                                material_side: f.material_side,
                                face_ids: vec![fid],
                                combined_angular_span_deg: span.min(360.0),
                                axial_range_mm: [flo, fhi],
                                total_area_mm2: f.area_mm2,
                                is_interrupted: false,
                            });
                        }
                    }
                }
            }

            for b in &mut buckets {
                b.face_ids.sort();
                let axial_len = (b.axial_range_mm[1] - b.axial_range_mm[0]).max(0.0);
                let full_area = 2.0 * std::f64::consts::PI * b.radius_mm * axial_len;
                let area_interrupted = full_area > 1e-3 && b.total_area_mm2 < full_area * 0.96;
                b.is_interrupted =
                    b.face_ids.len() > 1 || b.combined_angular_span_deg < 355.0 || area_interrupted;
            }
            buckets.sort_by(|a, b| {
                a.radius_mm
                    .total_cmp(&b.radius_mm)
                    .then_with(|| a.axial_range_mm[0].total_cmp(&b.axial_range_mm[0]))
            });

            let mut concentric_radii_mm: Vec<f64> = Vec::new();
            for b in &buckets {
                if concentric_radii_mm
                    .last()
                    .is_none_or(|&prev| (prev - b.radius_mm).abs() > RADIUS_MERGE_TOL_MM)
                {
                    concentric_radii_mm.push(b.radius_mm);
                }
            }

            let axial_range_mm = if ax_lo <= ax_hi {
                [ax_lo, ax_hi]
            } else {
                [0.0, 0.0]
            };
            let axial_span_mm = (axial_range_mm[1] - axial_range_mm[0]).max(0.0);

            families.push(AxisFamily {
                id: AxisFamilyId(0),
                origin: draft.origin,
                direction: draft.direction,
                member_faces: draft.faces,
                external_faces,
                internal_faces,
                concentric_radii_mm,
                radius_buckets: buckets,
                axial_range_mm,
                axial_span_mm,
                total_area_mm2: total_area,
                coaxial_area_fraction: (total_area / total_part_area).clamp(0.0, 1.0),
            });
        }

        // Rank descending by total coaxial area, then axial span, then face count.
        families.sort_by(|a, b| {
            b.total_area_mm2
                .total_cmp(&a.total_area_mm2)
                .then_with(|| b.axial_span_mm.total_cmp(&a.axial_span_mm))
                .then_with(|| b.member_faces.len().cmp(&a.member_faces.len()))
        });

        let mut face_to_axis = vec![None; topo.faces.len()];
        for (idx, fam) in families.iter_mut().enumerate() {
            let id = AxisFamilyId(idx as u32);
            fam.id = id;
            for &fid in &fam.member_faces {
                face_to_axis[fid.index()] = Some(id);
            }
        }

        Self {
            families,
            face_to_axis,
        }
    }

    /// Return the primary turning axis candidate if this solid has substantial external coaxiality.
    pub fn primary_turning_axis(&self) -> Option<&AxisFamily> {
        self.families.first().filter(|fam| {
            !fam.external_faces.is_empty() && fam.coaxial_area_fraction >= 0.25
        })
    }

    /// Look up an axis family by ID.
    #[inline]
    pub fn family(&self, id: AxisFamilyId) -> &AxisFamily {
        &self.families[id.index()]
    }
}
