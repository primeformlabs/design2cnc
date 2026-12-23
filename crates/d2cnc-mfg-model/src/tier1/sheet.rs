//! Tier 1 `SheetWallGraph`: opposing planar skins, concentric bend cylinders, dominant sheet
//! thickness, coverage ratio, and cut-edge wall classification built directly on
//! `solidcore_ops::face_pair::{facing_planes, facing_cylinders}`.

use std::collections::BTreeSet;

use d2cnc_cad::types::Vec3;
use serde::{Deserialize, Serialize};
use solidcore_ops::face_pair::{facing_cylinders, facing_planes, CylinderFace, OutwardPlane};

use crate::ids::FaceId;
use crate::math::{dot, orthonormal_basis, project_bbox};
use crate::tier0::mass::MassAndFrame;
use crate::tier0::topology::{FaceAdjacencyGraph, MaterialSide, SurfaceClass};

const MIN_SHEET_THICKNESS_MM: f64 = 0.05;
const MAX_SHEET_THICKNESS_MM: f64 = 20.0;
const THICKNESS_BUCKET_TOL_MM: f64 = 0.08;

/// Opposing parallel planar skin pair detected via `solidcore_ops::face_pair::facing_planes`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OpposingPlanePair {
    pub face_a: FaceId,
    pub face_b: FaceId,
    pub thickness_mm: f64,
    pub mid_point: Vec3,
    pub normal: Vec3,
    pub overlap_area_mm2: f64,
}

/// Connected planar sheet panel formed by one opposing skin pair.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SheetPanel {
    pub id: u32,
    pub face_a: FaceId,
    pub face_b: FaceId,
    pub thickness_mm: f64,
    pub normal: Vec3,
    pub area_mm2: f64,
}

/// Concentric cylindrical bend pair detected via `solidcore_ops::face_pair::facing_cylinders`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SheetBend {
    pub id: u32,
    pub inner_face: FaceId,
    pub outer_face: FaceId,
    pub inner_radius_mm: f64,
    pub outer_radius_mm: f64,
    pub thickness_mm: f64,
    pub angle_deg: f64,
    pub axis_origin: Vec3,
    pub axis_dir: Vec3,
}

/// Structural developability verdict for a sheet-like solid.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DevelopableVerdict {
    FlatCut,
    BentSheet,
    RolledShell,
    NotSheet,
}

/// Structural thin-wall / sheet-metal graph extracted from Layer 1 `face_pair` primitives.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SheetWallGraph {
    pub skin_pairs: Vec<OpposingPlanePair>,
    pub panels: Vec<SheetPanel>,
    pub bends: Vec<SheetBend>,
    pub cut_edge_walls: Vec<FaceId>,
    pub dominant_thickness_mm: f64,
    pub thickness_coverage_ratio: f64,
    pub thickness_variation_mm: f64,
    pub verdict: DevelopableVerdict,
}

impl SheetWallGraph {
    /// Detect opposing skins and concentric bends; returns `None` when the solid is not thin-walled.
    pub(crate) fn detect(mass: &MassAndFrame, topo: &FaceAdjacencyGraph) -> Option<Self> {
        // Group planar faces by canonical normal direction and sweep along plane offset so
        // opposing-skin detection stays near-O(F log F) on densely perforated panels.
        let mut planar_groups: Vec<(Vec3, Vec<usize>)> = Vec::new();
        for (i, f) in topo.faces.iter().enumerate() {
            if f.surface_class != SurfaceClass::Plane || f.area_mm2 <= 1.0 {
                continue;
            }
            let Some(cn) = crate::math::canonical_axis(f.outward_normal) else {
                continue;
            };
            if let Some(group) = planar_groups
                .iter_mut()
                .find(|(ax, _)| dot(*ax, cn).abs() >= 0.995)
            {
                group.1.push(i);
            } else {
                planar_groups.push((cn, vec![i]));
            }
        }

        let mut raw_plane_pairs: Vec<OpposingPlanePair> = Vec::new();
        for (canon_n, mut group) in planar_groups {
            if group.len() < 2 {
                continue;
            }
            // Split into positive-facing vs negative-facing halves along `canon_n` and sort each
            // by plane offset `dot(centroid, canon_n)`. Opposing skins must lie in opposite halves
            // with `0.05 <= offset_pos - offset_neg <= 20.0` (outward normals face away from material).
            let mut pos_faces: Vec<(f64, usize)> = Vec::new();
            let mut neg_faces: Vec<(f64, usize)> = Vec::new();
            for &fi in &group {
                let f = &topo.faces[fi];
                let off = dot(f.centroid_mm, canon_n);
                if dot(f.outward_normal, canon_n) >= 0.0 {
                    pos_faces.push((off, fi));
                } else {
                    neg_faces.push((off, fi));
                }
            }
            group.clear();
            if pos_faces.is_empty() || neg_faces.is_empty() {
                continue;
            }
            pos_faces.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
            neg_faces.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

            let mut neg_lo = 0usize;
            for &(off_p, fi_a) in &pos_faces {
                // Opposing material thickness is `off_p - off_n in [MIN, MAX]`, so
                // `off_n in [off_p - MAX - 0.05, off_p - MIN + 0.05]`.
                let min_off_n = off_p - MAX_SHEET_THICKNESS_MM - 0.05;
                let max_off_n = off_p - MIN_SHEET_THICKNESS_MM + 0.05;
                while neg_lo < neg_faces.len() && neg_faces[neg_lo].0 < min_off_n {
                    neg_lo += 1;
                }
                let fa = &topo.faces[fi_a];
                let pa = OutwardPlane {
                    point: fa.centroid_mm,
                    outward: fa.outward_normal,
                };
                for &(off_n, fi_b) in &neg_faces[neg_lo..] {
                    if off_n > max_off_n {
                        break;
                    }
                    let fb = &topo.faces[fi_b];
                    if dot(fa.outward_normal, fb.outward_normal) > -0.99 {
                        continue;
                    }
                    // Fast projected overlap check BEFORE invoking kernel `facing_planes`.
                    let overlap = projected_bbox_overlap_area(&fa.aabb_mm, &fb.aabb_mm, fa.outward_normal);
                    let min_area = fa.area_mm2.min(fb.area_mm2);
                    if overlap < 0.25 * min_area {
                        continue;
                    }
                    let pb = OutwardPlane {
                        point: fb.centroid_mm,
                        outward: fb.outward_normal,
                    };
                    let Ok(Some(fp)) = facing_planes(&pa, &pb) else {
                        continue;
                    };
                    if fp.thickness < MIN_SHEET_THICKNESS_MM
                        || fp.thickness > MAX_SHEET_THICKNESS_MM
                    {
                        continue;
                    }
                    let (f_first, f_second) = if fi_a < fi_b { (fa, fb) } else { (fb, fa) };
                    raw_plane_pairs.push(OpposingPlanePair {
                        face_a: f_first.id,
                        face_b: f_second.id,
                        thickness_mm: fp.thickness,
                        mid_point: fp.mid_point,
                        normal: fp.toward_first,
                        overlap_area_mm2: overlap,
                    });
                }
            }
        }

        // Detect concentric cylindrical bend pairs via `solidcore_ops::face_pair::facing_cylinders`.
        // Group cylinders by canonical axis direction and sweep by transverse origin so thousands
        // of vertical cutout corner fillets don't trigger O(C^2) pairwise checks.
        let mut cyl_groups: Vec<(Vec3, Vec<usize>)> = Vec::new();
        for (i, f) in topo.faces.iter().enumerate() {
            if f.surface_class != SurfaceClass::Cylinder
                || f.analytic.origin.is_none()
                || f.analytic.axis_or_normal.is_none()
                || f.analytic.radius_mm.is_none()
            {
                continue;
            }
            let Some(ax) = crate::math::canonical_axis(f.analytic.axis_or_normal.unwrap()) else {
                continue;
            };
            if let Some(group) = cyl_groups
                .iter_mut()
                .find(|(g_ax, _)| dot(*g_ax, ax).abs() >= 0.995)
            {
                group.1.push(i);
            } else {
                cyl_groups.push((ax, vec![i]));
            }
        }

        let mut raw_bends: Vec<SheetBend> = Vec::new();
        for (ax, group) in cyl_groups {
            if group.len() < 2 {
                continue;
            }
            let (u_dir, v_dir) = orthonormal_basis(ax);
            let mut ext_cyls: Vec<(f64, f64, usize)> = Vec::new();
            let mut int_cyls: Vec<(f64, f64, usize)> = Vec::new();
            for &ci in &group {
                let f = &topo.faces[ci];
                let o = f.analytic.origin.unwrap();
                let u = dot(o, u_dir);
                let v = dot(o, v_dir);
                match f.material_side {
                    MaterialSide::External => ext_cyls.push((u, v, ci)),
                    MaterialSide::Internal => int_cyls.push((u, v, ci)),
                    MaterialSide::Planar => {}
                }
            }
            if ext_cyls.is_empty() || int_cyls.is_empty() {
                continue;
            }
            ext_cyls.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.2.cmp(&b.2)));
            int_cyls.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.2.cmp(&b.2)));
            let coax_tol = 0.25_f64;
            let mut int_lo = 0usize;
            for &(ue, ve, fi_e) in &ext_cyls {
                while int_lo < int_cyls.len() && int_cyls[int_lo].0 < ue - coax_tol {
                    int_lo += 1;
                }
                let fa = &topo.faces[fi_e];
                let ca = CylinderFace {
                    axis_point: fa.analytic.origin.unwrap(),
                    axis: fa.analytic.axis_or_normal.unwrap(),
                    radius: fa.analytic.radius_mm.unwrap(),
                    material_toward_axis: true,
                };
                for &(ui, vi, fi_i) in &int_cyls[int_lo..] {
                    if ui > ue + coax_tol {
                        break;
                    }
                    if (vi - ve).abs() > coax_tol {
                        continue;
                    }
                    let fb = &topo.faces[fi_i];
                    let cb = CylinderFace {
                        axis_point: fb.analytic.origin.unwrap(),
                        axis: fb.analytic.axis_or_normal.unwrap(),
                        radius: fb.analytic.radius_mm.unwrap(),
                        material_toward_axis: false,
                    };
                    let Ok(Some(fc)) = facing_cylinders(&ca, &cb) else {
                        continue;
                    };
                    if fc.thickness < MIN_SHEET_THICKNESS_MM
                        || fc.thickness > MAX_SHEET_THICKNESS_MM
                    {
                        continue;
                    }
                    let [a0, a1] = project_bbox(&fa.aabb_mm, fc.axis);
                    let [b0, b1] = project_bbox(&fb.aabb_mm, fc.axis);
                    let ax_overlap = (a1.min(b1) - a0.max(b0)).max(0.0);
                    let min_len = (a1 - a0).min(b1 - b0).max(1e-6);
                    if ax_overlap < 0.5 * min_len {
                        continue;
                    }
                    let angle_deg = fb
                        .analytic
                        .angular_span_deg
                        .or(fa.analytic.angular_span_deg)
                        .unwrap_or(90.0);
                    raw_bends.push(SheetBend {
                        id: 0,
                        inner_face: fb.id,
                        outer_face: fa.id,
                        inner_radius_mm: fb.analytic.radius_mm.unwrap_or(0.0),
                        outer_radius_mm: fa.analytic.radius_mm.unwrap_or(0.0),
                        thickness_mm: fc.thickness,
                        angle_deg,
                        axis_origin: fc.axis_point,
                        axis_dir: fc.axis,
                    });
                }
            }
        }

        if raw_plane_pairs.is_empty() && raw_bends.is_empty() {
            return None;
        }

        // Cluster thickness votes weighted by skin area to find dominant thickness.
        let mut votes: Vec<(f64, f64)> = Vec::new();
        for p in &raw_plane_pairs {
            let w = topo.face(p.face_a).area_mm2 + topo.face(p.face_b).area_mm2;
            votes.push((p.thickness_mm, w));
        }
        for b in &raw_bends {
            let w = topo.face(b.inner_face).area_mm2 + topo.face(b.outer_face).area_mm2;
            votes.push((b.thickness_mm, w));
        }

        let mut best_thickness = 0.0;
        let mut best_weight = 0.0;
        for &(t, _) in &votes {
            let tol = (t * 0.05).max(THICKNESS_BUCKET_TOL_MM);
            let mut w_sum = 0.0;
            let mut t_sum = 0.0;
            for &(t2, w2) in &votes {
                if (t2 - t).abs() <= tol {
                    w_sum += w2;
                    t_sum += t2 * w2;
                }
            }
            if w_sum > best_weight {
                best_weight = w_sum;
                best_thickness = t_sum / w_sum;
            }
        }

        if best_thickness <= MIN_SHEET_THICKNESS_MM {
            return None;
        }

        // Thinness aspect check: sheet thickness must be substantially smaller than part span.
        let mut extents = mass.oriented_bbox_mm.extents;
        extents.sort_by(f64::total_cmp);
        let max_span = extents[2];
        let mid_span = extents[1];
        if max_span < best_thickness * 3.0 || mid_span < best_thickness * 2.0 {
            return None;
        }

        let tol = (best_thickness * 0.08).max(0.15);
        // Greedily select disjoint panels matching dominant thickness, largest overlap first.
        raw_plane_pairs.sort_by(|a, b| b.overlap_area_mm2.total_cmp(&a.overlap_area_mm2));
        let mut used_faces: BTreeSet<FaceId> = BTreeSet::new();
        let mut skin_pairs = Vec::new();
        let mut panels = Vec::new();
        let mut min_t = f64::INFINITY;
        let mut max_t = 0.0f64;

        for p in raw_plane_pairs {
            if (p.thickness_mm - best_thickness).abs() > tol {
                continue;
            }
            if used_faces.contains(&p.face_a) || used_faces.contains(&p.face_b) {
                continue;
            }
            used_faces.insert(p.face_a);
            used_faces.insert(p.face_b);
            min_t = min_t.min(p.thickness_mm);
            max_t = max_t.max(p.thickness_mm);
            let area = 0.5 * (topo.face(p.face_a).area_mm2 + topo.face(p.face_b).area_mm2);
            panels.push(SheetPanel {
                id: panels.len() as u32,
                face_a: p.face_a,
                face_b: p.face_b,
                thickness_mm: p.thickness_mm,
                normal: p.normal,
                area_mm2: area,
            });
            skin_pairs.push(p);
        }

        let mut bends = Vec::new();
        for mut b in raw_bends {
            if (b.thickness_mm - best_thickness).abs() > tol {
                continue;
            }
            if used_faces.contains(&b.inner_face) || used_faces.contains(&b.outer_face) {
                continue;
            }
            used_faces.insert(b.inner_face);
            used_faces.insert(b.outer_face);
            min_t = min_t.min(b.thickness_mm);
            max_t = max_t.max(b.thickness_mm);
            b.id = bends.len() as u32;
            bends.push(b);
        }

        let skin_area: f64 = used_faces.iter().map(|&fid| topo.face(fid).area_mm2).sum();
        let thickness_coverage_ratio = (skin_area / mass.surface_area_mm2.max(1e-6)).clamp(0.0, 1.0);
        if thickness_coverage_ratio < 0.45 {
            return None;
        }

        // Remaining faces whose extent across a neighboring panel normal matches thickness are cut edges.
        let mut cut_edge_walls = Vec::new();
        for f in &topo.faces {
            if used_faces.contains(&f.id) {
                continue;
            }
            let touches_skin = f.adjacent_faces.iter().any(|af| used_faces.contains(af));
            if touches_skin {
                cut_edge_walls.push(f.id);
            }
        }

        let verdict = if !bends.is_empty() && !panels.is_empty() {
            DevelopableVerdict::BentSheet
        } else if !bends.is_empty() && panels.is_empty() {
            DevelopableVerdict::RolledShell
        } else if !panels.is_empty() {
            DevelopableVerdict::FlatCut
        } else {
            DevelopableVerdict::NotSheet
        };

        let thickness_variation_mm = if min_t <= max_t { max_t - min_t } else { 0.0 };

        Some(Self {
            skin_pairs,
            panels,
            bends,
            cut_edge_walls,
            dominant_thickness_mm: best_thickness,
            thickness_coverage_ratio,
            thickness_variation_mm,
            verdict,
        })
    }
}

fn projected_bbox_overlap_area(
    a: &d2cnc_cad::types::BoundingBox,
    b: &d2cnc_cad::types::BoundingBox,
    normal: Vec3,
) -> f64 {
    let (u, v) = orthonormal_basis(normal);
    let [au0, au1] = project_bbox(a, u);
    let [bu0, bu1] = project_bbox(b, u);
    let [av0, av1] = project_bbox(a, v);
    let [bv0, bv1] = project_bbox(b, v);
    let du = (au1.min(bu1) - au0.max(bu0)).max(0.0);
    let dv = (av1.min(bv1) - av0.max(bv0)).max(0.0);
    du * dv
}
