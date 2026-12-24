//! Op 1 datum frame selection, stock sizing, 5-axis workholding, safety sphere, and travel validation.

use std::sync::Arc;

use d2cnc_mfg_model::{MaterialSide, MfgPartModel, SurfaceClass};

use crate::kinematics::{cross3, dot3, norm3, r4, tilted_bbox_machine_span, unit3};
use crate::types::{
    Mill5DatumSpec, Mill5PlanError, Mill5PlanRequest, Mill5SafetySpec, Mill5StockForm,
    Mill5StockSpec, Mill5WorkholdingKind, Mill5WorkholdingSpec,
};

/// Resolved Op 1 coordinate frame mapping part-local CAD coordinates -> Op 1 stock-top-center coordinates.
#[derive(Clone, Debug)]
pub struct Op1Frame {
    /// Unit Op 1 X axis expressed in part-local CAD coordinates.
    pub x_axis: [f64; 3],
    /// Unit Op 1 Y axis expressed in part-local CAD coordinates.
    pub y_axis: [f64; 3],
    /// Unit Op 1 Z axis (`+Z` spindle approach) expressed in part-local CAD coordinates.
    pub z_axis: [f64; 3],
    /// Op 1 origin `(0, 0, 0)` (stock top-center) expressed in part-local CAD coordinates.
    pub origin_in_part: [f64; 3],
    /// Row-major 3x4 affine transform (`part -> Op 1`).
    pub transform: [[f64; 4]; 3],
    /// Finished part `[min, max]` AABB in Op 1 coordinates (mm).
    pub part_bounds_op1: [[f64; 3]; 2],
    /// Max radial extent of part vertices from the Op 1 Z axis (mm).
    pub part_max_radius_xy: f64,
    /// True if a dominant coaxial rotational axis was aligned with Op 1 `+Z`.
    pub is_rotational: bool,
    /// Detected coaxial through-bore diameter (mm) if present along Op 1 Z.
    pub coaxial_bore_dia_mm: Option<f64>,
}

impl Op1Frame {
    /// Transform a 3D point from part-local CAD coordinates into Op 1 stock-top-center coordinates.
    #[inline]
    pub fn point_to_op1(&self, p: [f64; 3]) -> [f64; 3] {
        let m = &self.transform;
        [
            m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
            m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
            m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
        ]
    }

    /// Transform a 3D direction vector from part-local CAD coordinates into Op 1 coordinates.
    #[inline]
    pub fn dir_to_op1(&self, d: [f64; 3]) -> [f64; 3] {
        [
            dot3(self.x_axis, d),
            dot3(self.y_axis, d),
            dot3(self.z_axis, d),
        ]
    }

    /// Transform a 3D point from Op 1 coordinates back into part-local CAD coordinates.
    #[inline]
    pub fn point_to_part(&self, p: [f64; 3]) -> [f64; 3] {
        [
            self.origin_in_part[0]
                + self.x_axis[0] * p[0]
                + self.y_axis[0] * p[1]
                + self.z_axis[0] * p[2],
            self.origin_in_part[1]
                + self.x_axis[1] * p[0]
                + self.y_axis[1] * p[1]
                + self.z_axis[1] * p[2],
            self.origin_in_part[2]
                + self.x_axis[2] * p[0]
                + self.y_axis[2] * p[1]
                + self.z_axis[2] * p[2],
        ]
    }

    /// Transform a 3D direction vector from Op 1 coordinates back into part-local CAD coordinates.
    #[inline]
    pub fn dir_to_part(&self, d: [f64; 3]) -> [f64; 3] {
        [
            self.x_axis[0] * d[0] + self.y_axis[0] * d[1] + self.z_axis[0] * d[2],
            self.x_axis[1] * d[0] + self.y_axis[1] * d[1] + self.z_axis[1] * d[2],
            self.x_axis[2] * d[0] + self.y_axis[2] * d[1] + self.z_axis[2] * d[2],
        ]
    }
}

/// Complete Op 1 setup frame, stock, workholding, datum, and safety envelope.
#[derive(Clone, Debug)]
pub struct Op1Setup {
    pub frame: Op1Frame,
    pub stock: Mill5StockSpec,
    pub workholding: Mill5WorkholdingSpec,
    pub datum: Mill5DatumSpec,
    pub safety: Mill5SafetySpec,
    pub warnings: Vec<String>,
}

/// Snap a unit vector to an exact cardinal axis if within `1.0°`.
fn snap_cardinal(v: [f64; 3]) -> [f64; 3] {
    let cos_tol = 1.0_f64.to_radians().cos();
    for axis in [
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -1.0],
    ] {
        if dot3(v, axis) >= cos_tol {
            return axis;
        }
    }
    v
}

/// Complete a right-handed orthonormal frame `(x, y, z)` from a desired `z_axis` and optional `x_hint`.
fn build_frame_axes(z_raw: [f64; 3], x_hint: Option<[f64; 3]>) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let z = snap_cardinal(unit3(z_raw).unwrap_or([0.0, 0.0, 1.0]));
    let seed = x_hint
        .and_then(|h| {
            let proj = [
                h[0] - z[0] * dot3(h, z),
                h[1] - z[1] * dot3(h, z),
                h[2] - z[2] * dot3(h, z),
            ];
            unit3(proj)
        })
        .unwrap_or_else(|| {
            let ref_ax = if z[0].abs() < 0.9 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            };
            let proj = [
                ref_ax[0] - z[0] * dot3(ref_ax, z),
                ref_ax[1] - z[1] * dot3(ref_ax, z),
                ref_ax[2] - z[2] * dot3(ref_ax, z),
            ];
            unit3(proj).unwrap_or([1.0, 0.0, 0.0])
        });
    let x = snap_cardinal(seed);
    let y = unit3(cross3(z, x)).unwrap_or([0.0, 1.0, 0.0]);
    let x = unit3(cross3(y, z)).unwrap_or(x);
    (x, y, z)
}

/// Compute Op 1 datum frame, stock sizing, workholding, safety sphere, and travel check.
pub fn compute_op1_setup(
    model: &Arc<MfgPartModel>,
    req: &Mill5PlanRequest,
) -> Result<Op1Setup, Mill5PlanError> {
    let topo = model.topology();
    if topo.faces.is_empty() {
        return Err(Mill5PlanError::EmptyModel);
    }

    let mass = model.mass_and_frame();
    let atlas = model.coaxial_atlas();
    let mut warnings = Vec::new();

    // 1. Choose Op 1 +Z axis (and clamping base orientation).
    let (z_raw, x_hint, is_rotational, coaxial_bore_dia_mm) = select_op1_axes(model, req);
    let (x_axis, y_axis, z_axis) = build_frame_axes(z_raw, x_hint);

    // 2. Project exact B-Rep vertices + edge midpoints into (x_axis, y_axis, z_axis).
    let brep = model.brep();
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    let mut accum = |pt: [f64; 3]| {
        let px = dot3(pt, x_axis);
        let py = dot3(pt, y_axis);
        let pz = dot3(pt, z_axis);
        if px.is_finite() && py.is_finite() && pz.is_finite() {
            min_p[0] = min_p[0].min(px);
            min_p[1] = min_p[1].min(py);
            min_p[2] = min_p[2].min(pz);
            max_p[0] = max_p[0].max(px);
            max_p[1] = max_p[1].max(py);
            max_p[2] = max_p[2].max(pz);
        }
    };

    for v in &brep.vertices {
        accum(v.point);
    }
    for e in &topo.edges {
        accum(e.mid);
    }
    for f in &topo.faces {
        for &x in &[f.aabb_mm.min[0], f.aabb_mm.max[0]] {
            for &y in &[f.aabb_mm.min[1], f.aabb_mm.max[1]] {
                for &z in &[f.aabb_mm.min[2], f.aabb_mm.max[2]] {
                    accum([x, y, z]);
                }
            }
        }
    }

    if !min_p.iter().chain(&max_p).all(|v| v.is_finite()) {
        return Err(Mill5PlanError::Geometry(
            "part bounds are non-finite".to_string(),
        ));
    }

    let part_dx = (max_p[0] - min_p[0]).max(1.0);
    let part_dy = (max_p[1] - min_p[1]).max(1.0);
    let part_dz = (max_p[2] - min_p[2]).max(1.0);

    // If rotational, center XY on the dominant coaxial axis origin; otherwise on bbox center.
    let (cx, cy) = if is_rotational {
        if let Some(dom) = atlas.families.first() {
            (dot3(dom.origin, x_axis), dot3(dom.origin, y_axis))
        } else {
            (0.5 * (min_p[0] + max_p[0]), 0.5 * (min_p[1] + max_p[1]))
        }
    } else {
        (0.5 * (min_p[0] + max_p[0]), 0.5 * (min_p[1] + max_p[1]))
    };

    let top_allow = req.top_allowance_mm.clamp(0.0, 10.0);
    let xy_allow = req.stock_allowance_mm.clamp(0.5, 15.0);
    let grip_stub = req.grip_stub_mm.clamp(6.0, 25.0);

    let top_z_part = max_p[2] + top_allow;
    let origin_in_part = [
        x_axis[0] * cx + y_axis[0] * cy + z_axis[0] * top_z_part,
        x_axis[1] * cx + y_axis[1] * cy + z_axis[1] * top_z_part,
        x_axis[2] * cx + y_axis[2] * cy + z_axis[2] * top_z_part,
    ];

    let tx = -dot3(x_axis, origin_in_part);
    let ty = -dot3(y_axis, origin_in_part);
    let tz = -dot3(z_axis, origin_in_part);
    let transform = [
        [r4(x_axis[0]), r4(x_axis[1]), r4(x_axis[2]), r4(tx)],
        [r4(y_axis[0]), r4(y_axis[1]), r4(y_axis[2]), r4(ty)],
        [r4(z_axis[0]), r4(z_axis[1]), r4(z_axis[2]), r4(tz)],
    ];

    let part_bounds_op1 = [
        [
            r4(min_p[0] - cx),
            r4(min_p[1] - cy),
            r4(min_p[2] - top_z_part),
        ],
        [
            r4(max_p[0] - cx),
            r4(max_p[1] - cy),
            r4(max_p[2] - top_z_part),
        ],
    ];

    // Max XY radius from Op 1 Z axis
    let mut part_max_radius_xy = 0.5 * part_dx.hypot(part_dy);
    if !brep.vertices.is_empty() {
        let mut r_max = 0.0_f64;
        for v in &brep.vertices {
            let rx = dot3(v.point, x_axis) - cx;
            let ry = dot3(v.point, y_axis) - cy;
            r_max = r_max.max(rx.hypot(ry));
        }
        for e in &topo.edges {
            let rx = dot3(e.mid, x_axis) - cx;
            let ry = dot3(e.mid, y_axis) - cy;
            r_max = r_max.max(rx.hypot(ry));
        }
        if r_max > 0.5 {
            part_max_radius_xy = r_max;
        }
    }

    let frame = Op1Frame {
        x_axis,
        y_axis,
        z_axis,
        origin_in_part,
        transform,
        part_bounds_op1,
        part_max_radius_xy,
        is_rotational,
        coaxial_bore_dia_mm,
    };

    // 3. Size stock (block / dovetail_block / cylinder / tube).
    let half_x = part_bounds_op1[0][0]
        .abs()
        .max(part_bounds_op1[1][0].abs());
    let half_y = part_bounds_op1[0][1]
        .abs()
        .max(part_bounds_op1[1][1].abs());
    let sx = ((2.0 * half_x + 2.0 * xy_allow).ceil()).max(10.0);
    let sy = ((2.0 * half_y + 2.0 * xy_allow).ceil()).max(10.0);
    let sz = ((top_allow + part_dz + grip_stub).ceil()).max(15.0);

    let od = ((2.0 * part_max_radius_xy + 2.0 * xy_allow).ceil()).max(12.0);
    let aspect_xy = part_dx.min(part_dy) / part_dx.max(part_dy).max(1e-6);

    let chosen_form = match req.stock_form {
        Mill5StockForm::Auto => {
            if is_rotational && aspect_xy >= 0.80 {
                if let Some(bore_d) = coaxial_bore_dia_mm {
                    let pre_bore = (bore_d - 2.0 * xy_allow).floor();
                    if pre_bore >= 6.0 && bore_d >= 0.25 * od && pre_bore <= od - 8.0 {
                        Mill5StockForm::Tube
                    } else {
                        Mill5StockForm::Cylinder
                    }
                } else {
                    Mill5StockForm::Cylinder
                }
            } else {
                Mill5StockForm::DovetailBlock
            }
        }
        other => other,
    };

    let stock = match chosen_form {
        Mill5StockForm::Block => Mill5StockSpec::Block {
            size_mm: [sx, sy, sz],
        },
        Mill5StockForm::DovetailBlock | Mill5StockForm::Auto => {
            // ClearNC CNC-5X04: 0 < dovetail_height < Z
            let dt_h = (grip_stub * 0.8).clamp(4.0, (sz * 0.35).min(10.0));
            Mill5StockSpec::DovetailBlock {
                size_mm: [sx, sy, sz],
                dovetail_height_mm: r4(dt_h),
                dovetail_angle_deg: 45.0,
            }
        }
        Mill5StockForm::Cylinder => Mill5StockSpec::Cylinder {
            dia_mm: od,
            height_mm: sz,
            axis: "z".to_string(),
        },
        Mill5StockForm::Tube => {
            let bore_raw = coaxial_bore_dia_mm.unwrap_or(od * 0.35);
            let id = (bore_raw - 2.0 * xy_allow).floor().clamp(4.0, od - 6.0);
            if id < od - 2.0 && id > 0.0 {
                Mill5StockSpec::Tube {
                    od_mm: od,
                    id_mm: id,
                    length_mm: sz,
                    axis: "z".to_string(),
                }
            } else {
                Mill5StockSpec::Cylinder {
                    dia_mm: od,
                    height_mm: sz,
                    axis: "z".to_string(),
                }
            }
        }
    };

    // 4. Workholding & riser height (ensuring grip sits cleanly in the bottom stub below the part).
    let stock_h = stock.height_mm();
    let grip_z_mm = r4(-(stock_h - grip_stub).max(top_allow + part_dz));
    let vise_top_z_mm = grip_z_mm;
    let wh_kind = match stock {
        Mill5StockSpec::DovetailBlock { .. } => Mill5WorkholdingKind::DovetailVise,
        Mill5StockSpec::Block { .. } => Mill5WorkholdingKind::FiveAxisVise,
        Mill5StockSpec::Cylinder { .. } | Mill5StockSpec::Tube { .. } => {
            Mill5WorkholdingKind::ZeroPointChuck
        }
    };

    // Pick a sensible riser height that respects CNC-5X06 machine travel envelope under tilt.
    let [bsx, bsy, bsz] = stock.bounding_size_mm();
    let mut riser_height_mm = 35.0_f64;
    let worst_tilt = {
        let [t0, t1] = req.machine.primary_tilt_limits_deg();
        let a_or_b = t0.abs().max(t1.abs()).min(90.0);
        if req.machine.kinematics.uses_b_axis() {
            (0.0, a_or_b)
        } else {
            (a_or_b, 0.0)
        }
    };
    while riser_height_mm > 0.0 {
        let span0 = tilted_bbox_machine_span(
            -0.5 * bsx,
            0.5 * bsx,
            -0.5 * bsy,
            0.5 * bsy,
            -(bsz + riser_height_mm),
            0.0,
            0.0,
            0.0,
            0.0,
        );
        let span_t = tilted_bbox_machine_span(
            -0.5 * bsx,
            0.5 * bsx,
            -0.5 * bsy,
            0.5 * bsy,
            -(bsz + riser_height_mm),
            0.0,
            worst_tilt.0,
            worst_tilt.1,
            45.0,
        );
        let fits = (0..3).all(|k| {
            span0[k] <= req.machine.travels_mm[k] - 5.0
                && span_t[k] <= req.machine.travels_mm[k] - 5.0
        });
        if fits {
            break;
        }
        riser_height_mm = (riser_height_mm - 10.0).max(0.0);
    }

    // Final travel envelope check (CNC-5X06).
    let span_zero = tilted_bbox_machine_span(
        -0.5 * bsx,
        0.5 * bsx,
        -0.5 * bsy,
        0.5 * bsy,
        -(bsz + riser_height_mm),
        0.0,
        0.0,
        0.0,
        0.0,
    );
    if span_zero[0] > req.machine.travels_mm[0]
        || span_zero[1] > req.machine.travels_mm[1]
        || span_zero[2] > req.machine.travels_mm[2]
    {
        return Err(Mill5PlanError::TravelExceeded(format!(
            "stock ({bsx:.1}x{bsy:.1}x{bsz:.1}mm) + riser ({riser_height_mm:.1}mm) exceeds {} travels ({:.0}x{:.0}x{:.0}mm)",
            req.machine.controller,
            req.machine.travels_mm[0],
            req.machine.travels_mm[1],
            req.machine.travels_mm[2],
        )));
    }
    let span_tilted = tilted_bbox_machine_span(
        -0.5 * bsx,
        0.5 * bsx,
        -0.5 * bsy,
        0.5 * bsy,
        -(bsz + riser_height_mm),
        0.0,
        worst_tilt.0,
        worst_tilt.1,
        45.0,
    );
    if span_tilted[0] > req.machine.travels_mm[0]
        || span_tilted[1] > req.machine.travels_mm[1]
        || span_tilted[2] > req.machine.travels_mm[2]
    {
        warnings.push(format!(
            "High-tilt swing ({:.1}x{:.1}x{:.1}mm) approaches {} travels ({:.0}x{:.0}x{:.0}mm); tilt angles will be travel-checked per workplane.",
            span_tilted[0],
            span_tilted[1],
            span_tilted[2],
            req.machine.controller,
            req.machine.travels_mm[0],
            req.machine.travels_mm[1],
            req.machine.travels_mm[2],
        ));
    }

    let workholding = Mill5WorkholdingSpec {
        kind: wh_kind,
        grip_z_mm,
        vise_top_z_mm,
        riser_height_mm: r4(riser_height_mm),
    };

    // 5. Mandatory ClearNC mill_5axis datum (CNC-M15 rejects edge XY datums).
    let datum = Mill5DatumSpec {
        work_offset: if req.work_offset.trim().is_empty() {
            "G54".to_string()
        } else {
            req.work_offset.trim().to_string()
        },
        x_zero: "stock_center".to_string(),
        y_zero: "stock_center".to_string(),
        z_zero: "stock_top".to_string(),
    };

    // 6. Safety sphere & retract (CNC-5X02: retract_z >= 30mm, clearance_sphere_rad >= max(0.5*diag+35, 0.65*stock_rad)).
    let stock_diag = stock.diagonal_mm();
    let stock_rad = stock.bounding_radius_mm();
    let clearance_sphere_rad_mm = (0.5 * stock_diag + 35.0)
        .max(0.65 * stock_rad)
        .ceil()
        .max(80.0);
    let retract_z_mm = (stock_h * 0.35).ceil().clamp(30.0, 80.0);

    let safety = Mill5SafetySpec {
        retract_z_mm,
        clearance_z_mm: 2.0,
        clearance_sphere_rad_mm,
        cut_direction: "climb".to_string(),
    };

    let _ = mass; // kept available if needed for future mass-balance checks

    Ok(Op1Setup {
        frame,
        stock,
        workholding,
        datum,
        safety,
        warnings,
    })
}

/// Choose the Op 1 `+Z` axis, optional `X` hint, rotational flag, and coaxial through-bore diameter.
fn select_op1_axes(
    model: &Arc<MfgPartModel>,
    req: &Mill5PlanRequest,
) -> ([f64; 3], Option<[f64; 3]>, bool, Option<f64>) {
    let topo = model.topology();
    let mass = model.mass_and_frame();
    let atlas = model.coaxial_atlas();

    // Check dominant coaxial family (impellers, rotary housings, hubs, manifolds).
    if let Some(dom) = atlas.families.first() {
        let force_rot = matches!(
            req.stock_form,
            Mill5StockForm::Cylinder | Mill5StockForm::Tube
        );
        if force_rot || (dom.coaxial_area_fraction >= 0.22 && dom.member_faces.len() >= 2) {
            let dir = orient_z_with_base_down(model, dom.direction);
            // Check for a coaxial through-bore along this dominant axis.
            let mut bore_dia: Option<f64> = None;
            let span_thresh = 0.75 * dom.axial_span_mm.max(1.0);
            for bucket in &dom.radius_buckets {
                if bucket.material_side == MaterialSide::Internal
                    && bucket.combined_angular_span_deg >= 270.0
                    && (bucket.axial_range_mm[1] - bucket.axial_range_mm[0]) >= span_thresh
                {
                    let d = 2.0 * bucket.radius_mm;
                    bore_dia = Some(bore_dia.map_or(d, |prev| prev.min(d)));
                }
            }
            return (dir, None, true, bore_dia);
        }
    }

    // Prismatic / sculpted part: score candidate axes (OBB axes + world axes) by planar clamping
    // support on one extreme face and compact Z height.
    let obb = &mass.oriented_bbox_mm;
    let mut best_axis = [0.0, 0.0, 1.0];
    let mut best_x_hint: Option<[f64; 3]> = None;
    let mut best_score = f64::NEG_INFINITY;

    let candidates: Vec<([f64; 3], Option<[f64; 3]>)> = vec![
        (obb.axes[2], Some(obb.axes[0])),
        (obb.axes[1], Some(obb.axes[0])),
        (obb.axes[0], Some(obb.axes[1])),
        ([0.0, 0.0, 1.0], Some([1.0, 0.0, 0.0])),
        ([0.0, 1.0, 0.0], Some([1.0, 0.0, 0.0])),
        ([1.0, 0.0, 0.0], Some([0.0, 1.0, 0.0])),
    ];

    for (raw_ax, xh) in candidates {
        let Some(ax) = unit3(raw_ax) else { continue };
        let z_dir = orient_z_with_base_down(model, ax);
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for f in &topo.faces {
            for &x in &[f.aabb_mm.min[0], f.aabb_mm.max[0]] {
                for &y in &[f.aabb_mm.min[1], f.aabb_mm.max[1]] {
                    for &z in &[f.aabb_mm.min[2], f.aabb_mm.max[2]] {
                        let p = dot3([x, y, z], z_dir);
                        min_z = min_z.min(p);
                        max_z = max_z.max(p);
                    }
                }
            }
        }
        let height = (max_z - min_z).max(1.0);
        // Planar area sitting near the bottom (`min_z`) facing `-z_dir` makes a great clamping datum.
        let mut bottom_area = 0.0;
        let mut top_area = 0.0;
        for f in &topo.faces {
            if f.surface_class != SurfaceClass::Plane {
                continue;
            }
            let d = dot3(f.outward_normal, z_dir);
            let fz = dot3(f.centroid_mm, z_dir);
            if d <= -0.995 && (fz - min_z).abs() <= 1.0 {
                bottom_area += f.area_mm2;
            } else if d >= 0.995 && (max_z - fz).abs() <= 1.0 {
                top_area += f.area_mm2;
            }
        }
        // Favor large stable base area + shorter Z height (less overhang in 5-axis vise).
        let diag = mass.local_aabb_mm.diagonal().max(1.0);
        let height_bonus = (1.0 - (height / diag).clamp(0.0, 1.0)) * 500.0;
        // Slight preference for existing CAD +Z when scores are close.
        let cad_z_tie = if dot3(z_dir, [0.0, 0.0, 1.0]).abs() > 0.99 {
            25.0
        } else {
            0.0
        };
        let score = bottom_area + 0.25 * top_area + height_bonus + cad_z_tie;
        if score > best_score {
            best_score = score;
            best_axis = z_dir;
            best_x_hint = xh;
        }
    }

    (best_axis, best_x_hint, false, None)
}

/// Choose between `+axis` and `-axis` so the larger planar base / center of mass sits toward `-Z`
/// (closer to the 5-axis vise/chuck for maximum rigidity).
fn orient_z_with_base_down(model: &Arc<MfgPartModel>, axis: [f64; 3]) -> [f64; 3] {
    let Some(ax) = unit3(axis) else {
        return [0.0, 0.0, 1.0];
    };
    let topo = model.topology();
    let mass = model.mass_and_frame();

    let mut min_p = f64::INFINITY;
    let mut max_p = f64::NEG_INFINITY;
    for f in &topo.faces {
        let p = dot3(f.centroid_mm, ax);
        min_p = min_p.min(p);
        max_p = max_p.max(p);
    }
    if !min_p.is_finite() || !max_p.is_finite() || (max_p - min_p) < 1e-6 {
        return ax;
    }

    let mut neg_end_planar = 0.0;
    let mut pos_end_planar = 0.0;
    for f in &topo.faces {
        if f.surface_class != SurfaceClass::Plane {
            continue;
        }
        let d = dot3(f.outward_normal, ax);
        let p = dot3(f.centroid_mm, ax);
        if d <= -0.98 && (p - min_p).abs() <= 2.0 {
            neg_end_planar += f.area_mm2;
        } else if d >= 0.98 && (max_p - p).abs() <= 2.0 {
            pos_end_planar += f.area_mm2;
        }
    }

    // Center of mass bias: prefer COM below midpoint so heavy base is in the chuck/vise.
    let mid = 0.5 * (min_p + max_p);
    let com_p = dot3(mass.center_of_mass_mm, ax);
    let neg_score = neg_end_planar + if com_p <= mid { 50.0 } else { 0.0 };
    let pos_score = pos_end_planar + if com_p > mid { 50.0 } else { 0.0 };

    if pos_score > neg_score + 1.0 {
        let neg = [-ax[0], -ax[1], -ax[2]];
        if norm3(neg) > 0.5 {
            return neg;
        }
    }
    ax
}
