//! Standalone pure-Rust STEP De-Feature-to-Stock Analysis & HTTP Server.
//!
//! Run:
//!   cargo run -p design2cnc --example defeature_server
//!   cargo run -p design2cnc --example defeature_server -- --port 8780
//!   cargo run -p design2cnc --example defeature_server -- --analyze-file "C:\Users\Rajesh\Downloads\The Part - @emm0sh.step"
//!
//! Serves static frontend files from `tools/defeature-studio/` and exposes:
//!   - `GET  /api/samples`
//!   - `POST /api/analyze`

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::env;
use std::f64::consts::PI;
use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::{Arc, RwLock};
use std::thread;
use std::time::Instant;

use d2cnc_mfg_model::{
    ConvexityBand, MfgFace, MfgPartModel, SurfaceClass, MaterialSide,
};
use design2cnc::cad_mesh::base64_encode;
use design2cnc::{detect_five_axis_from_mfg_model, FiveAxisMode, StepSession};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

// ---------------------------------------------------------------------------
// API Response Types (exact contract shared with defeature-ui)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize)]
struct SamplesResponse {
    default_sample_id: Option<String>,
    samples: Vec<SampleEntry>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct SampleEntry {
    id: String,
    name: String,
    filename: String,
    size_bytes: u64,
    is_default: bool,
    #[serde(skip_serializing)]
    path: PathBuf,
}

#[derive(Clone, Debug, Deserialize)]
struct AnalyzeJsonRequest {
    sample_id: Option<String>,
    stock_form: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct BboxMm {
    min: [f64; 3],
    max: [f64; 3],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct DimsMm {
    x: f64,
    y: f64,
    z: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct AnalyzeResponse {
    part_name: String,
    sha256: String,
    cached: bool,
    summary: AnalyzeSummary,
    stock: StockSpec,
    part_mesh: PartMeshPayload,
    features: Vec<FeatureGroupPayload>,
    timings_ms: TimingsMs,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct AnalyzeSummary {
    part_volume_mm3: f64,
    part_volume_cm3: f64,
    stock_volume_mm3: f64,
    stock_volume_cm3: f64,
    delta_volume_mm3: f64,
    delta_volume_cm3: f64,
    part_volume_pct: f64,
    removable_stock_pct: f64,
    total_face_count: usize,
    feature_group_count: usize,
    total_instance_count: usize,
    unique_prototype_count: usize,
    symmetry_compression_ratio: f64,
    symmetric_group_count: usize,
    dominant_polar_counts: Vec<usize>,
    mirror_plane_count: usize,
    voxel_grid_dims: [usize; 3],
    voxel_size_mm: f64,
    five_axis_mode: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct StockSpec {
    form: String,           // "cylinder" | "block"
    requested_form: String, // "auto" | "cylinder" | "block"
    is_rotational: bool,
    volume_mm3: f64,
    dimensions_mm: DimsMm,
    diameter_mm: Option<f64>,
    radius_mm: Option<f64>,
    height_mm: f64,
    center_mm: [f64; 3],
    bbox_mm: BboxMm,
    margin_mm: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct PartMeshPayload {
    format: String,
    positions_f32_b64: String,
    normals_f32_b64: String,
    indices_u32_b64: String,
    tri_face_ids_u32_b64: String,
    edges_f32_b64: Option<String>,
    vertex_count: usize,
    triangle_count: usize,
    edge_segment_count: usize,
    bbox_mm: BboxMm,
    dimensions_mm: DimsMm,
    frame: String,
    units: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct FillMeshPayload {
    format: String,
    positions_f32_b64: String,
    normals_f32_b64: String,
    indices_u32_b64: String,
    vertex_count: usize,
    triangle_count: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct FeatureGroupPayload {
    id: String,
    order: usize,
    name: String,
    category: String,
    category_label: String,
    process_hint: String,
    color_hex: String,
    description: String,
    ordering_rationale: String,
    is_symmetric: bool,
    symmetry_kind: String, // "polar" | "mirror" | "linear" | "unique"
    instance_count: usize,
    angular_pitch_deg: Option<f64>,
    symmetry_axis: Option<[f64; 3]>,
    prototype_face_count: usize,
    total_face_count: usize,
    face_ids: Vec<u32>,
    prototype_face_ids: Vec<u32>,
    centroid_mm: [f64; 3],
    bbox_mm: BboxMm,
    fill_volume_mm3: f64,
    fill_volume_cm3: f64,
    fill_volume_pct: f64,
    cumulative_stock_pct: f64,
    voxel_count: usize,
    fill_mesh: Option<FillMeshPayload>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct TimingsMs {
    load_ms: u64,
    recognize_ms: u64,
    voxelize_ms: u64,
    mesh_ms: u64,
    total_ms: u64,
}

// ---------------------------------------------------------------------------
// Math & Geometry Helpers
// ---------------------------------------------------------------------------

type V3 = [f64; 3];

#[inline]
fn dot3(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn sub3(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn norm3(a: V3) -> f64 {
    dot3(a, a).sqrt()
}

#[inline]
fn unit3(a: V3) -> Option<V3> {
    let n = norm3(a);
    if n.is_finite() && n > 1e-12 {
        Some([a[0] / n, a[1] / n, a[2] / n])
    } else {
        None
    }
}

#[inline]
fn r2(v: f64) -> f64 {
    if v.is_finite() {
        let out = (v * 100.0).round() / 100.0;
        if out == 0.0 { 0.0 } else { out }
    } else {
        0.0
    }
}

#[inline]
fn r3(v: f64) -> f64 {
    if v.is_finite() {
        let out = (v * 1000.0).round() / 1000.0;
        if out == 0.0 { 0.0 } else { out }
    } else {
        0.0
    }
}

#[inline]
fn r4(v: f64) -> f64 {
    if v.is_finite() {
        let out = (v * 10_000.0).round() / 10_000.0;
        if out == 0.0 { 0.0 } else { out }
    } else {
        0.0
    }
}

fn snap_cardinal(v: V3) -> V3 {
    let cos_tol = 1.5_f64.to_radians().cos();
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

fn build_orthonormal_frame(z_raw: V3, x_hint: Option<V3>) -> (V3, V3, V3) {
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

#[derive(Clone, Debug)]
struct CenteredFrame {
    x_axis: V3,
    y_axis: V3,
    z_axis: V3,
    origin_in_part: V3,
    is_rotational: bool,
    dominant_axis_id: Option<u32>,
    part_min: V3,
    part_max: V3,
    part_max_r_xy: f64,
}

impl CenteredFrame {
    #[inline]
    fn pt(&self, p: V3) -> V3 {
        let d = sub3(p, self.origin_in_part);
        [dot3(d, self.x_axis), dot3(d, self.y_axis), dot3(d, self.z_axis)]
    }

    #[inline]
    fn dir(&self, v: V3) -> V3 {
        [dot3(v, self.x_axis), dot3(v, self.y_axis), dot3(v, self.z_axis)]
    }
}

fn compute_centered_frame(
    model: &MfgPartModel,
    raw_positions: &[V3],
) -> CenteredFrame {
    let atlas = model.coaxial_atlas();
    let mass = model.mass_and_frame();

    // Detect if there is a strong dominant rotational axis
    let mut is_rotational = false;
    let mut dominant_axis_id: Option<u32> = None;
    let mut z_raw = [0.0, 0.0, 1.0];
    let mut x_hint: Option<V3> = None;
    let mut axis_origin_hint: Option<V3> = None;

    if let Some(dom) = atlas.families.first() {
        // Compute radial aspect around dom.direction
        let (tx, ty, tz) = build_orthonormal_frame(dom.direction, None);
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for &p in raw_positions {
            let px = dot3(p, tx);
            let py = dot3(p, ty);
            let pz = dot3(p, tz);
            lo[0] = lo[0].min(px);
            lo[1] = lo[1].min(py);
            lo[2] = lo[2].min(pz);
            hi[0] = hi[0].max(px);
            hi[1] = hi[1].max(py);
            hi[2] = hi[2].max(pz);
        }
        let dx = (hi[0] - lo[0]).max(1e-3);
        let dy = (hi[1] - lo[1]).max(1e-3);
        let aspect_xy = dx.min(dy) / dx.max(dy);

        // Also check total angular span of coaxial faces
        let max_span = dom
            .radius_buckets
            .iter()
            .map(|b| b.combined_angular_span_deg)
            .fold(0.0_f64, f64::max);

        if dom.coaxial_area_fraction >= 0.12
            || (aspect_xy >= 0.85 && (dom.member_faces.len() >= 3 || max_span >= 180.0))
        {
            is_rotational = true;
            dominant_axis_id = Some(dom.id.0);
            z_raw = dom.direction;
            axis_origin_hint = Some(dom.origin);
        }
    }

    if !is_rotational {
        // Use OBB if meaningfully tighter than AABB, else world axes; align shortest axis to +Z
        let obb = &mass.oriented_bbox_mm;
        let aabb = &mass.local_aabb_mm;
        let axes = if obb.volume_mm3 < aabb.volume() * 0.92 {
            obb.axes
        } else {
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        };
        let mut exts = [0.0_f64; 3];
        for k in 0..3 {
            let mut mn = f64::INFINITY;
            let mut mx = f64::NEG_INFINITY;
            for &p in raw_positions {
                let pr = dot3(p, axes[k]);
                mn = mn.min(pr);
                mx = mx.max(pr);
            }
            exts[k] = (mx - mn).max(0.0);
        }
        // Pick shortest axis as Z for prismatic parts (plates/blocks)
        let mut order = [0usize, 1, 2];
        order.sort_by(|&a, &b| exts[a].total_cmp(&exts[b]));
        z_raw = axes[order[0]];
        x_hint = Some(axes[order[2]]);
    }

    let (x_axis, y_axis, z_axis) = build_orthonormal_frame(z_raw, x_hint);

    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for &p in raw_positions {
        let px = dot3(p, x_axis);
        let py = dot3(p, y_axis);
        let pz = dot3(p, z_axis);
        min_p[0] = min_p[0].min(px);
        min_p[1] = min_p[1].min(py);
        min_p[2] = min_p[2].min(pz);
        max_p[0] = max_p[0].max(px);
        max_p[1] = max_p[1].max(py);
        max_p[2] = max_p[2].max(pz);
    }

    let (cx, cy) = if let Some(orig) = axis_origin_hint {
        (dot3(orig, x_axis), dot3(orig, y_axis))
    } else {
        (0.5 * (min_p[0] + max_p[0]), 0.5 * (min_p[1] + max_p[1]))
    };
    let cz = 0.5 * (min_p[2] + max_p[2]);

    let origin_in_part = [
        x_axis[0] * cx + y_axis[0] * cy + z_axis[0] * cz,
        x_axis[1] * cx + y_axis[1] * cy + z_axis[1] * cz,
        x_axis[2] * cx + y_axis[2] * cy + z_axis[2] * cz,
    ];

    let part_min = [min_p[0] - cx, min_p[1] - cy, min_p[2] - cz];
    let part_max = [max_p[0] - cx, max_p[1] - cy, max_p[2] - cz];

    let mut part_max_r_xy = 0.0_f64;
    for &p in raw_positions {
        let px = dot3(p, x_axis) - cx;
        let py = dot3(p, y_axis) - cy;
        part_max_r_xy = part_max_r_xy.max(px.hypot(py));
    }

    CenteredFrame {
        x_axis,
        y_axis,
        z_axis,
        origin_in_part,
        is_rotational,
        dominant_axis_id,
        part_min,
        part_max,
        part_max_r_xy,
    }
}

fn compute_stock(frame: &CenteredFrame, requested_form: &str) -> StockSpec {
    let part_dx = (frame.part_max[0] - frame.part_min[0]).max(1.0);
    let part_dy = (frame.part_max[1] - frame.part_min[1]).max(1.0);
    let part_dz = (frame.part_max[2] - frame.part_min[2]).max(1.0);
    let diag = (part_dx * part_dx + part_dy * part_dy + part_dz * part_dz).sqrt();

    let raw_margin = (diag * 0.012).clamp(0.5, 2.0);
    let margin_mm = (raw_margin * 2.0).round() / 2.0; // clean 0.5 mm increments

    let aspect_xy = part_dx.min(part_dy) / part_dx.max(part_dy).max(1e-6);
    let form = match requested_form {
        "cylinder" => "cylinder",
        "block" => "block",
        _ => {
            if frame.is_rotational && aspect_xy >= 0.80 {
                "cylinder"
            } else {
                "block"
            }
        }
    };

    if form == "cylinder" {
        let radius = r3(frame.part_max_r_xy + margin_mm);
        let dia = r3(radius * 2.0);
        let height = r3(part_dz + 2.0 * margin_mm);
        let half_h = height * 0.5;
        let vol = PI * radius * radius * height;
        StockSpec {
            form: "cylinder".to_string(),
            requested_form: requested_form.to_string(),
            is_rotational: frame.is_rotational,
            volume_mm3: r2(vol),
            dimensions_mm: DimsMm {
                x: dia,
                y: dia,
                z: height,
            },
            diameter_mm: Some(dia),
            radius_mm: Some(radius),
            height_mm: height,
            center_mm: [0.0, 0.0, 0.0],
            bbox_mm: BboxMm {
                min: [r4(-radius), r4(-radius), r4(-half_h)],
                max: [r4(radius), r4(radius), r4(half_h)],
            },
            margin_mm,
        }
    } else {
        let half_x = frame.part_min[0].abs().max(frame.part_max[0].abs()) + margin_mm;
        let half_y = frame.part_min[1].abs().max(frame.part_max[1].abs()) + margin_mm;
        let half_z = 0.5 * part_dz + margin_mm;
        let sx = r3(half_x * 2.0);
        let sy = r3(half_y * 2.0);
        let sz = r3(half_z * 2.0);
        let vol = sx * sy * sz;
        StockSpec {
            form: "block".to_string(),
            requested_form: requested_form.to_string(),
            is_rotational: frame.is_rotational,
            volume_mm3: r2(vol),
            dimensions_mm: DimsMm {
                x: sx,
                y: sy,
                z: sz,
            },
            diameter_mm: None,
            radius_mm: None,
            height_mm: sz,
            center_mm: [0.0, 0.0, 0.0],
            bbox_mm: BboxMm {
                min: [r4(-half_x), r4(-half_y), r4(-half_z)],
                max: [r4(half_x), r4(half_y), r4(half_z)],
            },
            margin_mm,
        }
    }
}

// ---------------------------------------------------------------------------
// Feature Recognition + Symmetry Grouping Engine
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum FeatCat {
    EdgeBreaksBlends,
    CrossHoles,
    AngledHoles,
    AxialHoles,
    TiltedPocketsBosses,
    SculptedVanesFreeform,
    ExternalGearsLobes,
    MainBoresCavities,
    OuterEnvelopeShoulders,
}

impl FeatCat {
    fn key(self) -> &'static str {
        match self {
            Self::EdgeBreaksBlends => "edge_breaks_blends",
            Self::CrossHoles => "cross_holes",
            Self::AngledHoles => "angled_holes",
            Self::AxialHoles => "axial_holes",
            Self::TiltedPocketsBosses => "tilted_pockets_bosses",
            Self::SculptedVanesFreeform => "sculpted_vanes_freeform",
            Self::ExternalGearsLobes => "external_gears_lobes",
            Self::MainBoresCavities => "main_bores_cavities",
            Self::OuterEnvelopeShoulders => "outer_envelope_shoulders",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::EdgeBreaksBlends => "Edge Breaks",
            Self::CrossHoles => "Cross Holes",
            Self::AngledHoles => "Angled Holes",
            Self::AxialHoles => "Axial Holes",
            Self::TiltedPocketsBosses => "Tilted Pockets & Bosses",
            Self::SculptedVanesFreeform => "Sculpted Vanes",
            Self::ExternalGearsLobes => "Gears & Lobes",
            Self::MainBoresCavities => "Main Bores",
            Self::OuterEnvelopeShoulders => "Outer Envelope",
        }
    }

    fn default_process(self, is_rotational: bool) -> &'static str {
        match self {
            Self::EdgeBreaksBlends => "Edge Break",
            Self::CrossHoles | Self::AngledHoles => "3+2 Indexed",
            Self::AxialHoles => "3-Axis",
            Self::TiltedPocketsBosses => "3+2 Indexed",
            Self::SculptedVanesFreeform => "5-Axis Simultaneous",
            Self::ExternalGearsLobes => "3+2 Indexed",
            Self::MainBoresCavities => if is_rotational { "Turning" } else { "3-Axis" },
            Self::OuterEnvelopeShoulders => if is_rotational { "Turning" } else { "3-Axis" },
        }
    }

    fn color(self, variant: usize) -> &'static str {
        match self {
            Self::EdgeBreaksBlends => "#94a3b8",
            Self::CrossHoles => if variant % 2 == 0 { "#38bdf8" } else { "#0ea5e9" },
            Self::AngledHoles => if variant % 2 == 0 { "#22d3ee" } else { "#06b6d4" },
            Self::AxialHoles => if variant % 2 == 0 { "#60a5fa" } else { "#3b82f6" },
            Self::TiltedPocketsBosses => match variant % 3 {
                0 => "#fbbf24",
                1 => "#f59e0b",
                _ => "#fb923c",
            },
            Self::SculptedVanesFreeform => match variant % 2 {
                0 => "#c084fc",
                _ => "#a855f7",
            },
            Self::ExternalGearsLobes => match variant % 2 {
                0 => "#34d399",
                _ => "#10b981",
            },
            Self::MainBoresCavities => match variant % 2 {
                0 => "#f472b6",
                _ => "#ec4899",
            },
            Self::OuterEnvelopeShoulders => "#64748b",
        }
    }

    fn order_rank(self) -> usize {
        match self {
            Self::EdgeBreaksBlends => 1,
            Self::CrossHoles => 2,
            Self::AngledHoles => 3,
            Self::AxialHoles => 4,
            Self::TiltedPocketsBosses => 5,
            Self::SculptedVanesFreeform => 6,
            Self::ExternalGearsLobes => 7,
            Self::MainBoresCavities => 8,
            Self::OuterEnvelopeShoulders => 9,
        }
    }

    fn rationale(self) -> &'static str {
        match self {
            Self::EdgeBreaksBlends =>
                "Suppressed 1st (machined last): tiny fillets, chamfers, and corner blends are finishing passes applied after all primary geometry exists.",
            Self::CrossHoles =>
                "Suppressed early (machined near end): radial cross-drilled holes penetrate finished walls and require indexed rotary positioning.",
            Self::AngledHoles =>
                "Suppressed early (machined near end): tilted/compound-angle holes require 3+2 indexed setups after primary surfaces are established.",
            Self::AxialHoles =>
                "Suppressed before bulk pockets: axial bolt circles and drilled holes are quick point-to-point operations after planar faces are cleared.",
            Self::TiltedPocketsBosses =>
                "Suppressed mid-sequence: 3+2 indexed pockets, slots, pads, and radial bosses remove localized material from the roughed profile.",
            Self::SculptedVanesFreeform =>
                "Suppressed mid-to-late: sculpted freeform vanes and curved cavities require 5-axis simultaneous surfacing between the hub and outer shroud.",
            Self::ExternalGearsLobes =>
                "Suppressed late: periodic outer gear teeth, flutes, or scalloped lobes are cut into the roughed outer cylindrical profile.",
            Self::MainBoresCavities =>
                "Suppressed near stock closure: large coaxial bores and deep internal cavities remove major internal billet mass early in machining.",
            Self::OuterEnvelopeShoulders =>
                "Suppressed LAST (machined 1st): outer stepped OD shoulders, faces, and envelope allowance restore the part to 100.0% solid raw stock.",
        }
    }
}

#[derive(Clone, Debug)]
struct FaceInfo {
    id: u32,
    surface: SurfaceClass,
    side: MaterialSide,
    centroid: V3,
    r: f64,
    theta: f64, // [0, 2*PI)
    z: f64,
    normal: V3,
    axis: Option<V3>,
    origin: Option<V3>,
    radius_mm: Option<f64>,
    area_mm2: f64,
    bbox_min: V3,
    bbox_max: V3,
    cat: FeatCat,
}

#[derive(Clone, Debug)]
struct HoleCylinder {
    origin: V3,
    axis: V3,
    radius: f64,
    t_min: f64,
    t_max: f64,
    group_idx: usize,
}

#[derive(Clone, Debug)]
struct DraftFeatureGroup {
    cat: FeatCat,
    name: String,
    process_hint: String,
    description: String,
    is_symmetric: bool,
    symmetry_kind: String,
    instance_count: usize,
    angular_pitch_deg: Option<f64>,
    symmetry_axis: Option<V3>,
    face_ids: Vec<u32>,
    prototype_face_ids: Vec<u32>,
    centroid_mm: V3,
    bbox_min: V3,
    bbox_max: V3,
    max_r: f64,
    total_area_mm2: f64,
}

fn transform_bbox(frame: &CenteredFrame, min: V3, max: V3) -> (V3, V3) {
    let mut out_min = [f64::INFINITY; 3];
    let mut out_max = [f64::NEG_INFINITY; 3];
    for &x in &[min[0], max[0]] {
        for &y in &[min[1], max[1]] {
            for &z in &[min[2], max[2]] {
                let p = frame.pt([x, y, z]);
                for k in 0..3 {
                    out_min[k] = out_min[k].min(p[k]);
                    out_max[k] = out_max[k].max(p[k]);
                }
            }
        }
    }
    (out_min, out_max)
}

fn classify_faces(model: &MfgPartModel, frame: &CenteredFrame, stock: &StockSpec) -> Vec<FaceInfo> {
    let topo = model.topology();
    let atlas = model.coaxial_atlas();
    let total_area = model.mass_and_frame().surface_area_mm2.max(1.0);
    let diag = (stock.dimensions_mm.x.powi(2)
        + stock.dimensions_mm.y.powi(2)
        + stock.dimensions_mm.z.powi(2))
    .sqrt()
    .max(1.0);

    let small_blend_r = (diag * 0.032).clamp(1.2, 5.5);
    let chamfer_max_w = (diag * 0.028).clamp(1.2, 4.5);
    let z_lo = frame.part_min[2];
    let z_hi = frame.part_max[2];
    let z_tol = (diag * 0.015).clamp(0.5, 2.5);
    let r_outer = frame.part_max_r_xy.max(1.0);

    // Precompute dominant coaxial axis check
    let dom_axis_id = frame.dominant_axis_id;

    let mut infos: Vec<FaceInfo> = Vec::with_capacity(topo.faces.len());
    for f in &topo.faces {
        let c = frame.pt(f.centroid_mm);
        let r = c[0].hypot(c[1]);
        let mut theta = c[1].atan2(c[0]);
        if theta < 0.0 {
            theta += 2.0 * PI;
        }
        let n = unit3(frame.dir(f.outward_normal)).unwrap_or([0.0, 0.0, 1.0]);
        let axis = f.analytic.axis_or_normal.and_then(|a| unit3(frame.dir(a)));
        let origin = f.analytic.origin.map(|o| frame.pt(o));
        let (bmin, bmax) = transform_bbox(frame, f.aabb_mm.min, f.aabb_mm.max);
        let is_coaxial_main = dom_axis_id.is_some()
            && atlas
                .face_to_axis
                .get(f.id.index())
                .and_then(|x| *x)
                .is_some_and(|aid| Some(aid.0) == dom_axis_id);

        let has_tangent_edge = f.incident_edges.iter().any(|&eid| {
            matches!(
                topo.edge(eid).convexity_band,
                ConvexityBand::Tangent | ConvexityBand::NearSmooth
            )
        });

        let dx = (bmax[0] - bmin[0]).max(0.0);
        let dy = (bmax[1] - bmin[1]).max(0.0);
        let dz = (bmax[2] - bmin[2]).max(0.0);
        let min_dim = dx.min(dy).min(dz);
        let max_dim = dx.max(dy).max(dz);
        let span_deg = f.analytic.angular_span_deg.unwrap_or(0.0);

        let cat = classify_single_face(
            f,
            c,
            r,
            n,
            axis,
            is_coaxial_main,
            has_tangent_edge,
            min_dim,
            max_dim,
            span_deg,
            total_area,
            small_blend_r,
            chamfer_max_w,
            z_lo,
            z_hi,
            z_tol,
            r_outer,
            frame,
        );

        infos.push(FaceInfo {
            id: f.id.0,
            surface: f.surface_class,
            side: f.material_side,
            centroid: c,
            r,
            theta,
            z: c[2],
            normal: n,
            axis,
            origin,
            radius_mm: f.analytic.radius_mm,
            area_mm2: f.area_mm2,
            bbox_min: bmin,
            bbox_max: bmax,
            cat,
        });
    }

    // Refine: attach small conical drill-tips or chamfer countersinks directly adjacent to holes
    // into the adjacent hole category, and refine annular bore shoulders.
    let orig_cats: Vec<FeatCat> = infos.iter().map(|i| i.cat).collect();
    for f in &topo.faces {
        let fid = f.id.index();
        let cur = orig_cats[fid];
        if matches!(cur, FeatCat::EdgeBreaksBlends | FeatCat::TiltedPocketsBosses)
            && matches!(f.surface_class, SurfaceClass::Cone | SurfaceClass::Plane)
            && f.area_mm2 < total_area * 0.008
        {
            // Check if most adjacent faces are a hole
            let mut hole_votes: HashMap<FeatCat, usize> = HashMap::new();
            for &adj in &f.adjacent_faces {
                let ac = orig_cats[adj.index()];
                if matches!(ac, FeatCat::CrossHoles | FeatCat::AngledHoles | FeatCat::AxialHoles) {
                    *hole_votes.entry(ac).or_insert(0) += 1;
                }
            }
            if let Some((&best_hole, &cnt)) = hole_votes.iter().max_by_key(|(_, c)| *c) {
                if cnt >= 1 && f.adjacent_faces.len() <= 3 {
                    infos[fid].cat = best_hole;
                }
            }
        }
    }

    infos
}

#[allow(clippy::too_many_arguments)]
fn classify_single_face(
    f: &MfgFace,
    c: V3,
    r: f64,
    n: V3,
    axis: Option<V3>,
    is_coaxial_main: bool,
    has_tangent_edge: bool,
    min_dim: f64,
    max_dim: f64,
    span_deg: f64,
    total_area: f64,
    small_blend_r: f64,
    chamfer_max_w: f64,
    z_lo: f64,
    z_hi: f64,
    z_tol: f64,
    r_outer: f64,
    frame: &CenteredFrame,
) -> FeatCat {
    // 1. Small edge breaks, fillets, corner blends, chamfers
    match f.surface_class {
        SurfaceClass::Sphere => {
            if f.analytic.radius_mm.unwrap_or(999.0) <= small_blend_r * 1.5
                || f.area_mm2 < total_area * 0.006
            {
                return FeatCat::EdgeBreaksBlends;
            }
        }
        SurfaceClass::Torus => {
            if f.analytic.minor_radius_mm.unwrap_or(999.0) <= small_blend_r * 1.4 {
                return FeatCat::EdgeBreaksBlends;
            }
        }
        SurfaceClass::Cylinder => {
            let rad = f.analytic.radius_mm.unwrap_or(999.0);
            // Small partial fillet cylinder (not a full drilled hole)
            if !is_coaxial_main
                && rad <= small_blend_r
                && span_deg < 170.0
                && (has_tangent_edge || f.area_mm2 < total_area * 0.006)
            {
                return FeatCat::EdgeBreaksBlends;
            }
        }
        SurfaceClass::Cone => {
            let half_a = f.analytic.half_angle_rad.unwrap_or(0.0).to_degrees();
            if !is_coaxial_main
                && min_dim <= chamfer_max_w
                && f.area_mm2 < total_area * 0.004
                && (half_a - 45.0).abs() <= 20.0
            {
                return FeatCat::EdgeBreaksBlends;
            }
            if is_coaxial_main && min_dim <= chamfer_max_w && f.area_mm2 < total_area * 0.0035 {
                return FeatCat::EdgeBreaksBlends;
            }
        }
        SurfaceClass::Plane => {
            // Tiny narrow chamfer strip
            if min_dim <= chamfer_max_w * 0.8
                && max_dim / min_dim.max(0.05) >= 3.5
                && f.area_mm2 < total_area * 0.0025
                && n[2].abs() > 0.25
                && n[2].abs() < 0.92
            {
                return FeatCat::EdgeBreaksBlends;
            }
        }
        _ => {}
    }

    // 2. Coaxial surfaces on main rotational axis -> Bores vs Outer Envelope Shoulders
    if is_coaxial_main {
        match f.material_side {
            MaterialSide::Internal => {
                let rad = f.analytic.radius_mm.unwrap_or(r);
                if rad < r_outer * 0.10 && rad <= 6.0 && f.surface_class == SurfaceClass::Cylinder {
                    return FeatCat::AxialHoles;
                }
                return FeatCat::MainBoresCavities;
            }
            MaterialSide::External => {
                return FeatCat::OuterEnvelopeShoulders;
            }
            MaterialSide::Planar => {}
        }
    }

    // 3. Non-coaxial Internal Cylinders -> Holes!
    // (Keep realistic drilled/reamed hole diameter cap so giant conical/curved recess walls stay pockets!)
    if f.material_side == MaterialSide::Internal && f.surface_class == SurfaceClass::Cylinder {
        let rad = f.analytic.radius_mm.unwrap_or(0.0);
        let max_hole_r = (r_outer * 0.35).clamp(4.0, 22.0);
        let is_hole_like = rad >= 0.4
            && rad <= max_hole_r
            && (span_deg >= 150.0 || (!has_tangent_edge && span_deg >= 60.0));
        if is_hole_like {
            if let Some(ax) = axis {
                let az = ax[2].abs();
                if az >= 0.985 {
                    return FeatCat::AxialHoles;
                } else if az <= 0.22 {
                    return FeatCat::CrossHoles;
                } else {
                    return FeatCat::AngledHoles;
                }
            }
        }
    }

    // 4. Sculpted Freeform / Non-coaxial Revolved Surfaces -> Sculpted Vanes & Freeform
    if matches!(f.surface_class, SurfaceClass::Freeform | SurfaceClass::Revolved) {
        return FeatCat::SculptedVanesFreeform;
    }

    // 5. Planes: Outer envelope caps/sides vs Internal Bore Floors vs Tilted Pockets / Bosses
    if f.surface_class == SurfaceClass::Plane {
        if frame.is_rotational {
            // Axial end cap or outer turned shoulder face (normal parallel to +-Z)
            if n[2].abs() >= 0.985 {
                let near_end = (c[2] - z_lo).abs() <= z_tol || (c[2] - z_hi).abs() <= z_tol;
                if near_end && (r >= r_outer * 0.45 || f.area_mm2 >= total_area * 0.03) {
                    return FeatCat::OuterEnvelopeShoulders;
                }
                // Large annular turned shoulder facing +Z or -Z near outer perimeter
                if f.area_mm2 >= total_area * 0.02 && r >= r_outer * 0.55 {
                    return FeatCat::OuterEnvelopeShoulders;
                }
                // Central bore bottom / step
                if r < r_outer * 0.35 && f.area_mm2 >= total_area * 0.005 {
                    return FeatCat::MainBoresCavities;
                }
            }
        } else {
            // Prismatic block part: outer bounding faces belong to outer envelope
            let near_x = (c[0] - frame.part_min[0]).abs() <= z_tol
                || (c[0] - frame.part_max[0]).abs() <= z_tol;
            let near_y = (c[1] - frame.part_min[1]).abs() <= z_tol
                || (c[1] - frame.part_max[1]).abs() <= z_tol;
            let near_z = (c[2] - z_lo).abs() <= z_tol || (c[2] - z_hi).abs() <= z_tol;
            if (near_x && n[0].abs() >= 0.985)
                || (near_y && n[1].abs() >= 0.985)
                || (near_z && n[2].abs() >= 0.985)
            {
                return FeatCat::OuterEnvelopeShoulders;
            }
        }
        return FeatCat::TiltedPocketsBosses;
    }

    // 6. Remaining non-coaxial curved surfaces (e.g. external bosses, scalloped lobes, curved walls)
    if f.surface_class == SurfaceClass::Torus || f.surface_class == SurfaceClass::Sphere {
        if f.area_mm2 >= total_area * 0.006 {
            return FeatCat::SculptedVanesFreeform;
        }
        return FeatCat::EdgeBreaksBlends;
    }

    FeatCat::TiltedPocketsBosses
}

/// Detect polar rotational symmetry count N >= 2 for a set of faces around the Z axis in O(F log F).
fn detect_polar_symmetry(
    face_indices: &[usize],
    infos: &[FaceInfo],
    diag: f64,
) -> Option<(usize, Vec<u32>)> {
    if face_indices.len() < 2 {
        return None;
    }
    let tol_r = (diag * 0.025).clamp(0.8, 3.5);
    let tol_z = (diag * 0.025).clamp(0.8, 3.5);

    // Filter out faces sitting directly on the Z axis (r < 0.5 mm) since they are rotationally invariant
    let off_axis: Vec<usize> = face_indices
        .iter()
        .copied()
        .filter(|&idx| infos[idx].r >= 0.5)
        .collect();
    if off_axis.len() < 2 {
        return None;
    }

    // Group by (surface, side) for O(log F) matching
    let mut buckets: HashMap<(SurfaceClass, MaterialSide), Vec<usize>> = HashMap::new();
    for &idx in &off_axis {
        let fi = &infos[idx];
        buckets.entry((fi.surface, fi.side)).or_default().push(idx);
    }
    for list in buckets.values_mut() {
        list.sort_by(|&a, &b| infos[a].theta.total_cmp(&infos[b].theta));
    }

    // Candidate fold counts N (highest meaningful symmetries checked first)
    const CANDIDATES: &[usize] = &[
        36, 32, 30, 28, 24, 22, 20, 18, 16, 15, 14, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2,
    ];

    let mut best_n: Option<(usize, f64)> = None;
    for &n in CANDIDATES {
        if off_axis.len() < n {
            continue;
        }
        let step = 2.0 * PI / (n as f64);
        let ang_tol = (step * 0.14).clamp(0.025, 0.14); // radians (~1.4 deg to 8 deg)

        let mut matched = 0usize;
        for list in buckets.values() {
            if list.len() < 2 {
                continue;
            }
            for &idx in list {
                let fi = &infos[idx];
                let mut target_theta = fi.theta + step;
                if target_theta >= 2.0 * PI {
                    target_theta -= 2.0 * PI;
                }
                // Binary search around target_theta in sorted list
                let pos = list.partition_point(|&j| infos[j].theta < target_theta);
                let mut found = false;
                let len = list.len();
                // Scan a small window around pos (wrapping circularly)
                let window = len.min(12);
                for offset in 0..window {
                    let candidates_j = [
                        list[(pos + offset) % len],
                        list[(pos + len - 1 - offset) % len],
                    ];
                    for j in candidates_j {
                        if j == idx {
                            continue;
                        }
                        let fj = &infos[j];
                        let mut dth = (fj.theta - target_theta).abs();
                        if dth > PI {
                            dth = 2.0 * PI - dth;
                        }
                        if dth > ang_tol {
                            continue;
                        }
                        if (fi.r - fj.r).abs() > tol_r || (fi.z - fj.z).abs() > tol_z {
                            continue;
                        }
                        let area_max = fi.area_mm2.max(fj.area_mm2).max(1e-3);
                        if (fi.area_mm2 - fj.area_mm2).abs() / area_max > 0.22 {
                            continue;
                        }
                        if (fi.normal[2] - fj.normal[2]).abs() > 0.14 {
                            continue;
                        }
                        found = true;
                        break;
                    }
                    if found {
                        break;
                    }
                }
                if found {
                    matched += 1;
                }
            }
        }

        let ratio = matched as f64 / off_axis.len() as f64;
        if ratio >= 0.72 {
            // Check that faces actually span around the full circle
            let mut occupied_bins = vec![false; n];
            for &idx in &off_axis {
                let bin = ((infos[idx].theta / step).floor() as usize).min(n - 1);
                occupied_bins[bin] = true;
            }
            let filled = occupied_bins.iter().filter(|&&b| b).count();
            if filled == n {
                // Strongly prefer higher true rotational fold N (e.g. 10x or 6x over 2x divisor!)
                let bonus = if off_axis.len() % n == 0 { 0.10 } else { 0.0 };
                let score = ratio + bonus + (n as f64).ln() * 0.08;
                if best_n.is_none_or(|(_, bs)| score > bs) {
                    best_n = Some((n, score));
                }
            }
        }
    }

    let (n, _) = best_n?;
    let step = 2.0 * PI / (n as f64);

    // Choose the cleanest angular sector [start_theta, start_theta + step) that cuts across the
    // largest angular gap so a canonical prototype is a single unbroken feature instance!
    let mut angles: Vec<f64> = off_axis.iter().map(|&idx| infos[idx].theta).collect();
    angles.sort_by(|a, b| a.total_cmp(b));
    let mut best_gap = -1.0_f64;
    let mut start_theta = 0.0_f64;
    for i in 0..angles.len() {
        let a = angles[i];
        let b = if i + 1 < angles.len() {
            angles[i + 1]
        } else {
            angles[0] + 2.0 * PI
        };
        let gap = b - a;
        if gap > best_gap {
            best_gap = gap;
            start_theta = (a + 0.5 * gap) % (2.0 * PI);
        }
    }

    let mut proto_faces: Vec<u32> = Vec::new();
    for &idx in &off_axis {
        let mut rel = infos[idx].theta - start_theta;
        if rel < 0.0 {
            rel += 2.0 * PI;
        }
        if rel < step {
            proto_faces.push(infos[idx].id);
        }
    }
    if proto_faces.is_empty() {
        let take = (face_indices.len() / n).max(1);
        proto_faces = face_indices.iter().take(take).map(|&i| infos[i].id).collect();
    }
    proto_faces.sort_unstable();
    Some((n, proto_faces))
}

/// Detect mirror symmetry (2x) across X=0, Y=0, or Z=0 planes when polar symmetry wasn't found.
fn detect_mirror_symmetry(
    face_indices: &[usize],
    infos: &[FaceInfo],
    diag: f64,
) -> Option<(V3, Vec<u32>)> {
    if face_indices.len() < 2 {
        return None;
    }
    let tol = (diag * 0.025).clamp(0.8, 3.0);

    for axis_k in 0..3 {
        let mut matched = 0usize;
        let mut non_center = 0usize;
        let mut pos_side = Vec::new();
        for &idx in face_indices {
            let fi = &infos[idx];
            if fi.centroid[axis_k].abs() <= tol {
                continue;
            }
            non_center += 1;
            if fi.centroid[axis_k] > 0.0 {
                pos_side.push(fi.id);
            }
            let mut refl = fi.centroid;
            refl[axis_k] = -refl[axis_k];
            let found = face_indices.iter().any(|&j| {
                if j == idx {
                    return false;
                }
                let fj = &infos[j];
                fj.surface == fi.surface
                    && fj.side == fi.side
                    && (fj.centroid[0] - refl[0]).abs() <= tol
                    && (fj.centroid[1] - refl[1]).abs() <= tol
                    && (fj.centroid[2] - refl[2]).abs() <= tol
            });
            if found {
                matched += 1;
            }
        }
        if non_center >= 2 && (matched as f64 / non_center as f64) >= 0.85 && !pos_side.is_empty() {
            let mut normal = [0.0; 3];
            normal[axis_k] = 1.0;
            pos_side.sort_unstable();
            return Some((normal, pos_side));
        }
    }
    None
}

fn find_connected_components(
    face_indices: &[usize],
    model: &MfgPartModel,
) -> Vec<Vec<usize>> {
    let topo = model.topology();
    let in_set: HashSet<usize> = face_indices.iter().copied().collect();
    let mut visited: HashSet<usize> = HashSet::with_capacity(face_indices.len());
    let mut comps = Vec::new();

    for &start in face_indices {
        if visited.contains(&start) {
            continue;
        }
        let mut comp = Vec::new();
        let mut q = VecDeque::new();
        visited.insert(start);
        q.push_back(start);
        while let Some(u) = q.pop_front() {
            comp.push(u);
            for &adj in &topo.faces[u].adjacent_faces {
                let v = adj.index();
                if in_set.contains(&v) && visited.insert(v) {
                    q.push_back(v);
                }
            }
        }
        comps.push(comp);
    }
    comps
}

fn summarize_faces(face_indices: &[usize], infos: &[FaceInfo]) -> (V3, V3, V3, f64, f64, f64) {
    let mut area_sum = 0.0;
    let mut c_sum = [0.0; 3];
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut max_r = 0.0_f64;
    let mut r_area = 0.0_f64;

    for &idx in face_indices {
        let fi = &infos[idx];
        let w = fi.area_mm2.max(1e-4);
        area_sum += fi.area_mm2;
        for k in 0..3 {
            c_sum[k] += fi.centroid[k] * w;
            bmin[k] = bmin[k].min(fi.bbox_min[k]);
            bmax[k] = bmax[k].max(fi.bbox_max[k]);
        }
        max_r = max_r.max(fi.r);
        r_area += fi.r * w;
    }
    let w_tot = face_indices
        .iter()
        .map(|&i| infos[i].area_mm2.max(1e-4))
        .sum::<f64>()
        .max(1e-6);
    let centroid = [c_sum[0] / w_tot, c_sum[1] / w_tot, c_sum[2] / w_tot];
    let mean_r = r_area / w_tot;
    if !bmin[0].is_finite() {
        bmin = [0.0; 3];
        bmax = [0.0; 3];
    }
    (centroid, bmin, bmax, max_r, mean_r, area_sum)
}

fn build_feature_groups(
    model: &MfgPartModel,
    infos: &[FaceInfo],
    frame: &CenteredFrame,
    stock: &StockSpec,
) -> (Vec<DraftFeatureGroup>, Vec<HoleCylinder>) {
    let diag = (stock.dimensions_mm.x.powi(2)
        + stock.dimensions_mm.y.powi(2)
        + stock.dimensions_mm.z.powi(2))
    .sqrt()
    .max(1.0);
    let r_outer = frame.part_max_r_xy.max(1.0);

    // Partition face indices by initial category
    let mut by_cat: BTreeMap<FeatCat, Vec<usize>> = BTreeMap::new();
    for (idx, fi) in infos.iter().enumerate() {
        by_cat.entry(fi.cat).or_default().push(idx);
    }

    let mut groups: Vec<DraftFeatureGroup> = Vec::new();

    // Helper to finalize a group with symmetry detection
    let make_group = |cat: FeatCat,
                      base_name: String,
                      custom_desc: Option<String>,
                      face_indices: Vec<usize>,
                      forced_comps: Option<&[Vec<usize>]>|
     -> DraftFeatureGroup {
        let (centroid, bmin, bmax, max_r, mean_r, total_area) =
            summarize_faces(&face_indices, infos);
        let mut face_ids: Vec<u32> = face_indices.iter().map(|&i| infos[i].id).collect();
        face_ids.sort_unstable();

        // Try polar symmetry first (especially strong for rotational parts)
        let mut is_symmetric = false;
        let mut symmetry_kind = "unique".to_string();
        let mut instance_count = 1usize;
        let mut angular_pitch_deg = None;
        let mut symmetry_axis = None;
        let mut prototype_face_ids = face_ids.clone();

        // If we have explicit disconnected components of identical features (e.g. 8 cross-holes),
        // check if their component count forms a clean polar/linear/mirror pattern!
        if let Some(comps) = forced_comps {
            if comps.len() >= 2 {
                let comp_count = comps.len();
                // Check polar uniformity of component centroids around Z
                let mut thetas: Vec<f64> = comps
                    .iter()
                    .map(|c| {
                        let (cc, _, _, _, _, _) = summarize_faces(c, infos);
                        let mut th = cc[1].atan2(cc[0]);
                        if th < 0.0 {
                            th += 2.0 * PI;
                        }
                        th
                    })
                    .collect();
                thetas.sort_by(|a, b| a.total_cmp(b));
                let expected = 2.0 * PI / (comp_count as f64);
                let mut max_dev = 0.0_f64;
                for i in 0..comp_count {
                    let gap = if i + 1 < comp_count {
                        thetas[i + 1] - thetas[i]
                    } else {
                        thetas[0] + 2.0 * PI - thetas[i]
                    };
                    max_dev = max_dev.max((gap - expected).abs());
                }
                let radii: Vec<f64> = comps
                    .iter()
                    .map(|c| {
                        let (cc, _, _, _, _, _) = summarize_faces(c, infos);
                        cc[0].hypot(cc[1])
                    })
                    .collect();
                let r_min = radii.iter().copied().fold(f64::INFINITY, f64::min);
                let r_max = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);

                if max_dev <= expected * 0.25 && (r_max - r_min) <= (diag * 0.04).clamp(1.5, 5.0) && r_max >= 0.8 {
                    is_symmetric = true;
                    symmetry_kind = "polar".to_string();
                    instance_count = comp_count;
                    angular_pitch_deg = Some(r2(360.0 / comp_count as f64));
                    symmetry_axis = Some([0.0, 0.0, 1.0]);
                    prototype_face_ids = comps[0].iter().map(|&i| infos[i].id).collect();
                    prototype_face_ids.sort_unstable();
                } else if let Some((n, proto)) = detect_polar_symmetry(&face_indices, infos, diag) {
                    is_symmetric = true;
                    symmetry_kind = "polar".to_string();
                    instance_count = n;
                    angular_pitch_deg = Some(r2(360.0 / n as f64));
                    symmetry_axis = Some([0.0, 0.0, 1.0]);
                    prototype_face_ids = proto;
                } else if comp_count == 2 {
                    if let Some((ax, proto)) = detect_mirror_symmetry(&face_indices, infos, diag) {
                        is_symmetric = true;
                        symmetry_kind = "mirror".to_string();
                        instance_count = 2;
                        symmetry_axis = Some(ax);
                        prototype_face_ids = proto;
                    } else if !frame.is_rotational {
                        is_symmetric = true;
                        symmetry_kind = "linear".to_string();
                        instance_count = 2;
                        prototype_face_ids = comps[0].iter().map(|&i| infos[i].id).collect();
                        prototype_face_ids.sort_unstable();
                    }
                } else if !frame.is_rotational && comp_count <= 16 {
                    // Only tag linear patterns on non-rotational parts where components are roughly collinear
                    let centers: Vec<V3> = comps.iter().map(|c| summarize_faces(c, infos).0).collect();
                    let p0 = centers[0];
                    let p_last = centers[centers.len() - 1];
                    if let Some(line_dir) = unit3(sub3(p_last, p0)) {
                        let max_perp = centers
                            .iter()
                            .map(|&p| {
                                let d = sub3(p, p0);
                                let t = dot3(d, line_dir);
                                norm3([
                                    d[0] - line_dir[0] * t,
                                    d[1] - line_dir[1] * t,
                                    d[2] - line_dir[2] * t,
                                ])
                            })
                            .fold(0.0_f64, f64::max);
                        if max_perp <= (diag * 0.03).clamp(1.0, 4.0) {
                            is_symmetric = true;
                            symmetry_kind = "linear".to_string();
                            instance_count = comp_count;
                            symmetry_axis = Some(line_dir);
                            prototype_face_ids = comps[0].iter().map(|&i| infos[i].id).collect();
                            prototype_face_ids.sort_unstable();
                        }
                    }
                }
            }
        }

        if !is_symmetric && !matches!(cat, FeatCat::OuterEnvelopeShoulders | FeatCat::MainBoresCavities) {
            if let Some((n, proto)) = detect_polar_symmetry(&face_indices, infos, diag) {
                is_symmetric = true;
                symmetry_kind = "polar".to_string();
                instance_count = n;
                angular_pitch_deg = Some(r2(360.0 / n as f64));
                symmetry_axis = Some([0.0, 0.0, 1.0]);
                prototype_face_ids = proto;
            } else if let Some((ax, proto)) = detect_mirror_symmetry(&face_indices, infos, diag) {
                is_symmetric = true;
                symmetry_kind = "mirror".to_string();
                instance_count = 2;
                symmetry_axis = Some(ax);
                prototype_face_ids = proto;
            }
        }

        // Promote periodic outer-perimeter radial patterns to ExternalGearsLobes!
        let mut final_cat = cat;
        if final_cat == FeatCat::TiltedPocketsBosses
            && is_symmetric
            && symmetry_kind == "polar"
            && instance_count >= 5
            && mean_r >= r_outer * 0.65
        {
            final_cat = FeatCat::ExternalGearsLobes;
        }

        let final_name = if is_symmetric && !base_name.starts_with(&format!("{instance_count}×")) {
            if final_cat == FeatCat::ExternalGearsLobes && cat != FeatCat::ExternalGearsLobes {
                format!("{instance_count}× Outer Lobes / Flutes")
            } else {
                format!("{instance_count}× {base_name}")
            }
        } else {
            base_name
        };

        let proc_hint = final_cat.default_process(frame.is_rotational).to_string();
        let desc = custom_desc.unwrap_or_else(|| {
            if is_symmetric {
                if let Some(pitch) = angular_pitch_deg {
                    format!(
                        "{} repeated instances at {:.1}° polar pitch ({} canonical prototype faces -> {} total B-Rep faces).",
                        instance_count,
                        pitch,
                        prototype_face_ids.len(),
                        face_ids.len()
                    )
                } else {
                    format!(
                        "{} symmetric instances ({} pattern) collapsing {} B-Rep faces into 1 canonical prototype ({} faces).",
                        instance_count,
                        symmetry_kind,
                        face_ids.len(),
                        prototype_face_ids.len()
                    )
                }
            } else {
                format!(
                    "Single continuous feature spanning {} B-Rep faces (surface area {:.1} mm²).",
                    face_ids.len(),
                    total_area
                )
            }
        });

        DraftFeatureGroup {
            cat: final_cat,
            name: final_name,
            process_hint: proc_hint,
            description: desc,
            is_symmetric,
            symmetry_kind,
            instance_count,
            angular_pitch_deg,
            symmetry_axis,
            face_ids,
            prototype_face_ids,
            centroid_mm: centroid,
            bbox_min: bmin,
            bbox_max: bmax,
            max_r,
            total_area_mm2: total_area,
        }
    };

    // 1. Edge Breaks & Blends
    if let Some(faces) = by_cat.remove(&FeatCat::EdgeBreaksBlends) {
        if !faces.is_empty() {
            groups.push(make_group(
                FeatCat::EdgeBreaksBlends,
                "Edge Fillets & Corner Blends".to_string(),
                None,
                faces,
                None,
            ));
        }
    }

    // 2. Holes (Cross, Angled, Axial): cluster disconnected hole components by (diameter, Z band)
    for hole_cat in [FeatCat::CrossHoles, FeatCat::AngledHoles, FeatCat::AxialHoles] {
        if let Some(faces) = by_cat.remove(&hole_cat) {
            let comps = find_connected_components(&faces, model);
            // Cluster components by (diameter_bucket, z_band)
            let mut clusters: Vec<(f64, f64, Vec<Vec<usize>>)> = Vec::new();
            for comp in comps {
                let dia = comp
                    .iter()
                    .filter(|&&i| {
                        infos[i].surface == SurfaceClass::Cylinder
                            && infos[i].side == MaterialSide::Internal
                    })
                    .filter_map(|&i| infos[i].radius_mm)
                    .fold(0.0_f64, f64::max)
                    * 2.0;
                let (cc, _, _, _, _, _) = summarize_faces(&comp, infos);
                let z_band = cc[2];
                if let Some(cl) = clusters.iter_mut().find(|(cd, cz, _)| {
                    (dia - *cd).abs() <= (dia * 0.15).max(0.8) && (z_band - *cz).abs() <= (diag * 0.12).clamp(6.0, 25.0)
                }) {
                    cl.2.push(comp);
                } else {
                    clusters.push((dia, z_band, vec![comp]));
                }
            }
            for (dia, _, cl_comps) in clusters {
                let all_f: Vec<usize> = cl_comps.iter().flatten().copied().collect();
                let base = match hole_cat {
                    FeatCat::CrossHoles => {
                        if dia > 0.5 {
                            format!("Radial Cross-Holes (Ø{:.1} mm)", dia)
                        } else {
                            "Radial Cross-Holes".to_string()
                        }
                    }
                    FeatCat::AngledHoles => {
                        if dia > 0.5 {
                            format!("Angled 3+2 Holes (Ø{:.1} mm)", dia)
                        } else {
                            "Angled 3+2 Holes".to_string()
                        }
                    }
                    FeatCat::AxialHoles => {
                        if dia > 0.5 {
                            format!("Axial Drilled Holes (Ø{:.1} mm)", dia)
                        } else {
                            "Axial Drilled Holes".to_string()
                        }
                    }
                    _ => unreachable!(),
                };
                groups.push(make_group(hole_cat, base, None, all_f, Some(&cl_comps)));
            }
        }
    }

    // 3. Sculpted Vanes & Freeform Surfaces: cluster tightly by (z_band, r_band) so distinct
    //    polar symmetries (e.g. 10x blades vs 7x blades vs 6x flutes) don't mix into GCD 2x!
    if let Some(faces) = by_cat.remove(&FeatCat::SculptedVanesFreeform) {
        let comps = find_connected_components(&faces, model);
        let z_span_tot = (frame.part_max[2] - frame.part_min[2]).max(1.0);
        let mut tiers: Vec<(f64, f64, Vec<Vec<usize>>)> = Vec::new();
        for comp in comps {
            let (cc, _, _, _, mr, _) = summarize_faces(&comp, infos);
            if let Some(t) = tiers.iter_mut().find(|(tz, tr, _)| {
                (cc[2] - *tz).abs() <= z_span_tot * 0.14 && (mr - *tr).abs() <= r_outer * 0.18
            }) {
                t.2.push(comp);
            } else {
                tiers.push((cc[2], mr, vec![comp]));
            }
        }
        // Keep up to 3 major freeform tiers (by area), merging small scraps into nearest tier
        tiers.sort_by(|a, b| {
            let aa: f64 = a.2.iter().flatten().map(|&i| infos[i].area_mm2).sum();
            let bb: f64 = b.2.iter().flatten().map(|&i| infos[i].area_mm2).sum();
            bb.total_cmp(&aa)
        });
        let ff_total_area: f64 = faces.iter().map(|&i| infos[i].area_mm2).sum::<f64>().max(1.0);
        let mut major_tiers: Vec<(f64, f64, Vec<Vec<usize>>)> = Vec::new();
        let mut orphans: Vec<Vec<usize>> = Vec::new();
        for (tz, tr, comps) in tiers {
            let area: f64 = comps.iter().flatten().map(|&i| infos[i].area_mm2).sum();
            if major_tiers.len() < 3 && (area >= ff_total_area * 0.08 || major_tiers.is_empty()) {
                major_tiers.push((tz, tr, comps));
            } else {
                orphans.extend(comps);
            }
        }
        for orph in orphans {
            let (cc, _, _, _, mr, _) = summarize_faces(&orph, infos);
            if let Some(best) = major_tiers.iter_mut().min_by(|a, b| {
                let da = (a.0 - cc[2]).hypot(a.1 - mr);
                let db = (b.0 - cc[2]).hypot(b.1 - mr);
                da.total_cmp(&db)
            }) {
                best.2.push(orph);
            }
        }
        let tier_count = major_tiers.len();
        for (ti, (_, _, t_comps)) in major_tiers.into_iter().enumerate() {
            let all_f: Vec<usize> = t_comps.iter().flatten().copied().collect();
            let base = if tier_count > 1 {
                format!("Sculpted Vanes & Freeform Tier {}", ti + 1)
            } else {
                "Sculpted Vanes & Freeform Cavities".to_string()
            };
            let comp_ref = if t_comps.len() >= 2 { Some(t_comps.as_slice()) } else { None };
            groups.push(make_group(
                FeatCat::SculptedVanesFreeform,
                base,
                None,
                all_f,
                comp_ref,
            ));
        }
    }

    // 4. Tilted Pockets, Bosses, Slots & Milled Walls
    if let Some(faces) = by_cat.remove(&FeatCat::TiltedPocketsBosses) {
        let comps = find_connected_components(&faces, model);
        let z_span_tot = (frame.part_max[2] - frame.part_min[2]).max(1.0);
        let p_total_area: f64 = faces.iter().map(|&i| infos[i].area_mm2).sum::<f64>().max(1.0);

        // Cluster similar components by (z_band, mean_r_band, log_area)
        let mut clusters: Vec<(f64, f64, f64, Vec<Vec<usize>>)> = Vec::new();
        for comp in comps {
            let (cc, _, _, _, mr, area) = summarize_faces(&comp, infos);
            if let Some(cl) = clusters.iter_mut().find(|(cz, cr, ca, _)| {
                (cc[2] - *cz).abs() <= z_span_tot * 0.16
                    && (mr - *cr).abs() <= r_outer * 0.18
                    && (area.max(0.1) / ca.max(0.1)).max(ca.max(0.1) / area.max(0.1)) <= 2.2
            }) {
                cl.3.push(comp);
            } else {
                clusters.push((cc[2], mr, area, vec![comp]));
            }
        }

        // Keep top significant clusters (up to 4) and merge small leftovers into nearest cluster
        clusters.sort_by(|a, b| {
            let aa: f64 = a.3.iter().flatten().map(|&i| infos[i].area_mm2).sum();
            let bb: f64 = b.3.iter().flatten().map(|&i| infos[i].area_mm2).sum();
            bb.total_cmp(&aa)
        });
        let mut kept: Vec<(f64, f64, Vec<Vec<usize>>)> = Vec::new();
        let mut leftovers: Vec<Vec<usize>> = Vec::new();
        for (cz, cr, _, cl_comps) in clusters {
            let area: f64 = cl_comps.iter().flatten().map(|&i| infos[i].area_mm2).sum();
            if kept.len() < 4 && (area >= p_total_area * 0.08 || cl_comps.len() >= 3 || kept.is_empty()) {
                kept.push((cz, cr, cl_comps));
            } else {
                leftovers.extend(cl_comps);
            }
        }
        for lo in leftovers {
            let (cc, _, _, _, mr, _) = summarize_faces(&lo, infos);
            if let Some(best) = kept.iter_mut().min_by(|a, b| {
                let da = (a.0 - cc[2]).hypot(a.1 - mr);
                let db = (b.0 - cc[2]).hypot(b.1 - mr);
                da.total_cmp(&db)
            }) {
                best.2.push(lo);
            }
        }

        let k_len = kept.len();
        for (ki, (_, cr, k_comps)) in kept.into_iter().enumerate() {
            let all_f: Vec<usize> = k_comps.iter().flatten().copied().collect();
            let base = if k_len == 1 {
                if frame.is_rotational {
                    "Radial Pockets & Milled Bosses".to_string()
                } else {
                    "Milled Pockets & Wall Cutouts".to_string()
                }
            } else if cr >= r_outer * 0.65 && frame.is_rotational {
                format!("Outer Radial Pockets & Pads #{}", ki + 1)
            } else {
                format!("Indexed Pockets & Bosses #{}", ki + 1)
            };
            let comp_ref = if k_comps.len() >= 2 { Some(k_comps.as_slice()) } else { None };
            groups.push(make_group(
                FeatCat::TiltedPocketsBosses,
                base,
                None,
                all_f,
                comp_ref,
            ));
        }
    }

    // 5. Main Coaxial Bores & Internal Cavities
    if let Some(faces) = by_cat.remove(&FeatCat::MainBoresCavities) {
        if !faces.is_empty() {
            let max_bore_dia = faces
                .iter()
                .filter_map(|&i| infos[i].radius_mm)
                .fold(0.0_f64, f64::max)
                * 2.0;
            let base = if max_bore_dia > 1.0 {
                format!("Main Coaxial Bore & Cavities (Ø{:.1} mm)", max_bore_dia)
            } else {
                "Main Coaxial Bore & Internal Cavities".to_string()
            };
            groups.push(make_group(
                FeatCat::MainBoresCavities,
                base,
                None,
                faces,
                None,
            ));
        }
    }

    // 6. Outer Envelope Shoulders & Bulk Stock Envelope (ALWAYS present as final 100% step!)
    let outer_faces = by_cat.remove(&FeatCat::OuterEnvelopeShoulders).unwrap_or_default();
    let outer_name = if stock.form == "cylinder" {
        format!(
            "Outer OD Shoulders & Solid Bar Stock (Ø{:.1}×{:.1} mm)",
            stock.diameter_mm.unwrap_or(stock.dimensions_mm.x),
            stock.height_mm
        )
    } else {
        format!(
            "Outer Faces & Solid Block Stock ({:.1}×{:.1}×{:.1} mm)",
            stock.dimensions_mm.x, stock.dimensions_mm.y, stock.dimensions_mm.z
        )
    };
    let outer_desc = format!(
        "Restores outer stepped shoulders, facing allowance ({:.1} mm), and bulk envelope to 100.0% solid {} stock.",
        stock.margin_mm, stock.form
    );
    groups.push(make_group(
        FeatCat::OuterEnvelopeShoulders,
        outer_name,
        Some(outer_desc),
        outer_faces,
        None,
    ));

    // Initial canonical ordering by category rank (finest -> coarsest)
    groups.sort_by(|a, b| {
        a.cat
            .order_rank()
            .cmp(&b.cat.order_rank())
            .then_with(|| a.total_area_mm2.total_cmp(&b.total_area_mm2))
    });

    // Extract exact hole cylinders for crisp voxel claiming
    let mut hole_cyls = Vec::new();
    for (gi, g) in groups.iter().enumerate() {
        if matches!(g.cat, FeatCat::CrossHoles | FeatCat::AngledHoles | FeatCat::AxialHoles) {
            for &fid in &g.face_ids {
                let fi = &infos[fid as usize];
                if fi.surface == SurfaceClass::Cylinder && fi.side == MaterialSide::Internal {
                    if let (Some(orig), Some(ax), Some(rad)) = (fi.origin, fi.axis, fi.radius_mm) {
                        // Compute axial span along ax from face bbox corners
                        let mut t_min = f64::INFINITY;
                        let mut t_max = f64::NEG_INFINITY;
                        for &x in &[fi.bbox_min[0], fi.bbox_max[0]] {
                            for &y in &[fi.bbox_min[1], fi.bbox_max[1]] {
                                for &z in &[fi.bbox_min[2], fi.bbox_max[2]] {
                                    let t = dot3(sub3([x, y, z], orig), ax);
                                    t_min = t_min.min(t);
                                    t_max = t_max.max(t);
                                }
                            }
                        }
                        if t_max > t_min {
                            hole_cyls.push(HoleCylinder {
                                origin: orig,
                                axis: ax,
                                radius: rad,
                                t_min,
                                t_max,
                                group_idx: gi,
                            });
                        }
                    }
                }
            }
        }
    }

    (groups, hole_cyls)
}

// ---------------------------------------------------------------------------
// Fast 3-Axis Rasterized Voxelization + Delta-Fill Feature Assignment
// ---------------------------------------------------------------------------

struct VoxelResult {
    dims: [usize; 3],
    voxel_size: f64,
    origin: V3,
    /// 0 = outside stock, 1 = inside part, 2 + g = removable delta assigned to group g
    labels: Vec<u16>,
    counts: Vec<usize>,
}

/// 2D point-in-triangle test returning barycentric weights (u, v, w) if strictly inside.
#[inline]
fn point_in_tri_2d(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> Option<(f64, f64, f64)> {
    let v0x = bx - ax;
    let v0y = by - ay;
    let v1x = cx - ax;
    let v1y = cy - ay;
    let v2x = px - ax;
    let v2y = py - ay;
    let denom = v0x * v1y - v1x * v0y;
    if denom.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / denom;
    let v = (v2x * v1y - v1x * v2y) * inv;
    if !(0.0..=1.0).contains(&v) {
        return None;
    }
    let w = (v0x * v2y - v2x * v0y) * inv;
    if w < 0.0 || v + w > 1.0 {
        return None;
    }
    Some((1.0 - v - w, v, w))
}

#[derive(Clone, Copy)]
struct RayHit1D {
    coord: f64,
    face_id: u32,
}

fn voxelize_and_assign(
    positions: &[V3],
    triangles: &[[u32; 3]],
    tri_face_ids: &[u32],
    face_to_group: &[usize],
    groups: &[DraftFeatureGroup],
    hole_cyls: &[HoleCylinder],
    frame: &CenteredFrame,
    stock: &StockSpec,
) -> VoxelResult {
    const MAX_DIM: usize = 56;
    let sx = stock.bbox_mm.max[0] - stock.bbox_mm.min[0];
    let sy = stock.bbox_mm.max[1] - stock.bbox_mm.min[1];
    let sz = stock.bbox_mm.max[2] - stock.bbox_mm.min[2];
    let max_span = sx.max(sy).max(sz).max(1.0);
    let h = max_span / (MAX_DIM as f64);

    let nx = ((sx / h).ceil() as usize).clamp(12, MAX_DIM);
    let ny = ((sy / h).ceil() as usize).clamp(12, MAX_DIM);
    let nz = ((sz / h).ceil() as usize).clamp(12, MAX_DIM);

    let origin = [
        0.5 * (stock.bbox_mm.min[0] + stock.bbox_mm.max[0]) - 0.5 * (nx as f64) * h,
        0.5 * (stock.bbox_mm.min[1] + stock.bbox_mm.max[1]) - 0.5 * (ny as f64) * h,
        0.5 * (stock.bbox_mm.min[2] + stock.bbox_mm.max[2]) - 0.5 * (nz as f64) * h,
    ];

    let total = nx * ny * nz;
    let is_cyl = stock.form == "cylinder";
    let stock_r2 = stock.radius_mm.map(|r| r * r).unwrap_or(f64::INFINITY);

    // Build 3 orthogonal hit-column grids:
    //   Z-columns: (ix, iy) -> Vec<RayHit1D> along Z
    //   X-columns: (iy, iz) -> Vec<RayHit1D> along X
    //   Y-columns: (ix, iz) -> Vec<RayHit1D> along Y
    let mut z_cols: Vec<Vec<RayHit1D>> = vec![Vec::new(); nx * ny];
    let mut x_cols: Vec<Vec<RayHit1D>> = vec![Vec::new(); ny * nz];
    let mut y_cols: Vec<Vec<RayHit1D>> = vec![Vec::new(); nx * nz];

    // Tiny deterministic irrational-ish offsets so rays never slice exact triangle edges/vertices!
    let eps1 = h * 1.3719e-4;
    let eps2 = h * 2.9173e-4;

    for (ti, &[ia, ib, ic]) in triangles.iter().enumerate() {
        let a = positions[ia as usize];
        let b = positions[ib as usize];
        let c = positions[ic as usize];
        let fid = tri_face_ids[ti];

        // 1. Z-columns (project to XY)
        {
            let x0 = a[0].min(b[0]).min(c[0]);
            let x1 = a[0].max(b[0]).max(c[0]);
            let y0 = a[1].min(b[1]).min(c[1]);
            let y1 = a[1].max(b[1]).max(c[1]);
            let ix0 = (((x0 - origin[0]) / h - 0.5).floor() as isize).clamp(0, nx as isize - 1) as usize;
            let ix1 = (((x1 - origin[0]) / h - 0.5).ceil() as isize).clamp(0, nx as isize - 1) as usize;
            let iy0 = (((y0 - origin[1]) / h - 0.5).floor() as isize).clamp(0, ny as isize - 1) as usize;
            let iy1 = (((y1 - origin[1]) / h - 0.5).ceil() as isize).clamp(0, ny as isize - 1) as usize;
            for ix in ix0..=ix1 {
                let px = origin[0] + (ix as f64 + 0.5) * h + eps1;
                for iy in iy0..=iy1 {
                    let py = origin[1] + (iy as f64 + 0.5) * h + eps2;
                    if let Some((u, v, w)) = point_in_tri_2d(px, py, a[0], a[1], b[0], b[1], c[0], c[1]) {
                        let z = u * a[2] + v * b[2] + w * c[2];
                        z_cols[ix * ny + iy].push(RayHit1D { coord: z, face_id: fid });
                    }
                }
            }
        }
        // 2. X-columns (project to YZ)
        {
            let y0 = a[1].min(b[1]).min(c[1]);
            let y1 = a[1].max(b[1]).max(c[1]);
            let z0 = a[2].min(b[2]).min(c[2]);
            let z1 = a[2].max(b[2]).max(c[2]);
            let iy0 = (((y0 - origin[1]) / h - 0.5).floor() as isize).clamp(0, ny as isize - 1) as usize;
            let iy1 = (((y1 - origin[1]) / h - 0.5).ceil() as isize).clamp(0, ny as isize - 1) as usize;
            let iz0 = (((z0 - origin[2]) / h - 0.5).floor() as isize).clamp(0, nz as isize - 1) as usize;
            let iz1 = (((z1 - origin[2]) / h - 0.5).ceil() as isize).clamp(0, nz as isize - 1) as usize;
            for iy in iy0..=iy1 {
                let py = origin[1] + (iy as f64 + 0.5) * h + eps1;
                for iz in iz0..=iz1 {
                    let pz = origin[2] + (iz as f64 + 0.5) * h + eps2;
                    if let Some((u, v, w)) = point_in_tri_2d(py, pz, a[1], a[2], b[1], b[2], c[1], c[2]) {
                        let x = u * a[0] + v * b[0] + w * c[0];
                        x_cols[iy * nz + iz].push(RayHit1D { coord: x, face_id: fid });
                    }
                }
            }
        }
        // 3. Y-columns (project to XZ)
        {
            let x0 = a[0].min(b[0]).min(c[0]);
            let x1 = a[0].max(b[0]).max(c[0]);
            let z0 = a[2].min(b[2]).min(c[2]);
            let z1 = a[2].max(b[2]).max(c[2]);
            let ix0 = (((x0 - origin[0]) / h - 0.5).floor() as isize).clamp(0, nx as isize - 1) as usize;
            let ix1 = (((x1 - origin[0]) / h - 0.5).ceil() as isize).clamp(0, nx as isize - 1) as usize;
            let iz0 = (((z0 - origin[2]) / h - 0.5).floor() as isize).clamp(0, nz as isize - 1) as usize;
            let iz1 = (((z1 - origin[2]) / h - 0.5).ceil() as isize).clamp(0, nz as isize - 1) as usize;
            for ix in ix0..=ix1 {
                let px = origin[0] + (ix as f64 + 0.5) * h + eps2;
                for iz in iz0..=iz1 {
                    let pz = origin[2] + (iz as f64 + 0.5) * h + eps1;
                    if let Some((u, v, w)) = point_in_tri_2d(px, pz, a[0], a[2], b[0], b[2], c[0], c[2]) {
                        let y = u * a[1] + v * b[1] + w * c[1];
                        y_cols[ix * nz + iz].push(RayHit1D { coord: y, face_id: fid });
                    }
                }
            }
        }
    }

    // Sort hits in every column
    for col in &mut z_cols {
        col.sort_by(|a, b| a.coord.total_cmp(&b.coord));
    }
    for col in &mut x_cols {
        col.sort_by(|a, b| a.coord.total_cmp(&b.coord));
    }
    for col in &mut y_cols {
        col.sort_by(|a, b| a.coord.total_cmp(&b.coord));
    }

    // 3-axis majority vote for INSIDE_PART
    let mut votes = vec![0u8; total];
    let idx3 = |ix: usize, iy: usize, iz: usize| (ix * ny + iy) * nz + iz;

    // Sweep Z
    for ix in 0..nx {
        for iy in 0..ny {
            let col = &z_cols[ix * ny + iy];
            if col.len() < 2 {
                continue;
            }
            let mut hi = 0usize;
            for iz in 0..nz {
                let z = origin[2] + (iz as f64 + 0.5) * h;
                while hi < col.len() && col[hi].coord < z {
                    hi += 1;
                }
                if hi % 2 == 1 {
                    votes[idx3(ix, iy, iz)] += 1;
                }
            }
        }
    }
    // Sweep X
    for iy in 0..ny {
        for iz in 0..nz {
            let col = &x_cols[iy * nz + iz];
            if col.len() < 2 {
                continue;
            }
            let mut hi = 0usize;
            for ix in 0..nx {
                let x = origin[0] + (ix as f64 + 0.5) * h;
                while hi < col.len() && col[hi].coord < x {
                    hi += 1;
                }
                if hi % 2 == 1 {
                    votes[idx3(ix, iy, iz)] += 1;
                }
            }
        }
    }
    // Sweep Y
    for ix in 0..nx {
        for iz in 0..nz {
            let col = &y_cols[ix * nz + iz];
            if col.len() < 2 {
                continue;
            }
            let mut hi = 0usize;
            for iy in 0..ny {
                let y = origin[1] + (iy as f64 + 0.5) * h;
                while hi < col.len() && col[hi].coord < y {
                    hi += 1;
                }
                if hi % 2 == 1 {
                    votes[idx3(ix, iy, iz)] += 1;
                }
            }
        }
    }

    // Find index of final outer_envelope_shoulders group
    let outer_group_idx = groups
        .iter()
        .rposition(|g| g.cat == FeatCat::OuterEnvelopeShoulders)
        .unwrap_or(groups.len().saturating_sub(1));

    let bore_group_idx = groups
        .iter()
        .position(|g| g.cat == FeatCat::MainBoresCavities);

    let mut labels = vec![0u16; total];
    let mut counts = vec![0usize; groups.len()];

    let part_z_lo = frame.part_min[2];
    let part_z_hi = frame.part_max[2];
    let part_r_outer = frame.part_max_r_xy;

    // Assign every voxel
    for ix in 0..nx {
        let x = origin[0] + (ix as f64 + 0.5) * h;
        for iy in 0..ny {
            let y = origin[1] + (iy as f64 + 0.5) * h;
            let r2 = x * x + y * y;
            if is_cyl && r2 > stock_r2 {
                continue;
            }
            if !is_cyl
                && (x < stock.bbox_mm.min[0]
                    || x > stock.bbox_mm.max[0]
                    || y < stock.bbox_mm.min[1]
                    || y > stock.bbox_mm.max[1])
            {
                continue;
            }
            let r = r2.sqrt();
            let z_col = &z_cols[ix * ny + iy];

            for iz in 0..nz {
                let z = origin[2] + (iz as f64 + 0.5) * h;
                if z < stock.bbox_mm.min[2] || z > stock.bbox_mm.max[2] {
                    continue;
                }
                let vi = idx3(ix, iy, iz);
                if votes[vi] >= 2 {
                    labels[vi] = 1; // INSIDE_PART
                    continue;
                }

                // REMOVABLE_DELTA voxel! Determine governing feature group.
                let mut assigned: Option<usize> = None;

                // Rule 1: Pure top/bottom facing stock or outer radial turning margin -> Outer Envelope
                let outside_part_z = z < part_z_lo - 0.15 * h || z > part_z_hi + 0.15 * h;
                let outside_part_r = frame.is_rotational && r > part_r_outer + 0.35 * h;
                let outside_part_xy = !frame.is_rotational
                    && (x < frame.part_min[0] - 0.15 * h
                        || x > frame.part_max[0] + 0.15 * h
                        || y < frame.part_min[1] - 0.15 * h
                        || y > frame.part_max[1] + 0.15 * h);

                if outside_part_z || outside_part_r || outside_part_xy {
                    assigned = Some(outer_group_idx);
                }

                // Rule 2: Exact hole cylinder enclosure (clean solid plugs!)
                if assigned.is_none() && !hole_cyls.is_empty() {
                    let pt = [x, y, z];
                    let mut best_hc: Option<(f64, usize)> = None;
                    for hc in hole_cyls {
                        let d = sub3(pt, hc.origin);
                        let t = dot3(d, hc.axis);
                        if t < hc.t_min - 0.5 * h || t > hc.t_max + 0.5 * h {
                            continue;
                        }
                        let perp = [
                            d[0] - hc.axis[0] * t,
                            d[1] - hc.axis[1] * t,
                            d[2] - hc.axis[2] * t,
                        ];
                        let rad_dist = norm3(perp);
                        if rad_dist <= hc.radius + 0.55 * h {
                            if best_hc.is_none_or(|(br, _)| rad_dist < br) {
                                best_hc = Some((rad_dist, hc.group_idx));
                            }
                        }
                    }
                    if let Some((_, gidx)) = best_hc {
                        assigned = Some(gidx);
                    }
                }

                // Rule 3: 6-directional ray-hit proximity against part faces
                if assigned.is_none() {
                    let x_col = &x_cols[iy * nz + iz];
                    let y_col = &y_cols[ix * nz + iz];

                    let mut hits: [(f64, usize, bool); 6] = [(f64::INFINITY, outer_group_idx, false); 6];
                    let mut n_hits = 0usize;
                    let mut enclosed_axes = 0usize;

                    // Helper to collect prev & next hits on a sorted 1D column
                    let mut probe = |col: &[RayHit1D], coord: f64| {
                        if col.is_empty() {
                            return;
                        }
                        let pos = col.partition_point(|hit| hit.coord < coord);
                        let has_lo = pos > 0;
                        let has_hi = pos < col.len();
                        if has_lo && has_hi {
                            enclosed_axes += 1;
                        }
                        if has_lo {
                            let hit = col[pos - 1];
                            let g = face_to_group.get(hit.face_id as usize).copied().unwrap_or(outer_group_idx);
                            hits[n_hits] = ((coord - hit.coord).abs(), g, has_lo && has_hi);
                            n_hits += 1;
                        }
                        if has_hi {
                            let hit = col[pos];
                            let g = face_to_group.get(hit.face_id as usize).copied().unwrap_or(outer_group_idx);
                            hits[n_hits] = ((hit.coord - coord).abs(), g, has_lo && has_hi);
                            n_hits += 1;
                        }
                    };

                    probe(z_col, z);
                    probe(x_col, x);
                    probe(y_col, y);

                    // Pick best valid hit with anti-fillet-theft and anti-hole-theft guards:
                    // - EdgeBreaksBlends only claims voxels very close to the blend surface (<= 2.2*h)
                    // - Holes only claim via Rule 2 or very close (<= 1.5*h)
                    // - If voxel is enclosed on at least 1 axis, prefer non-outer cavity features when close
                    let mut best_score = f64::INFINITY;
                    let mut best_g = outer_group_idx;

                    for &(dist, g, is_enclosed) in &hits[..n_hits] {
                        let cat = groups[g].cat;
                        if cat == FeatCat::EdgeBreaksBlends && dist > 2.2 * h {
                            continue;
                        }
                        if matches!(cat, FeatCat::CrossHoles | FeatCat::AngledHoles | FeatCat::AxialHoles)
                            && dist > 1.6 * h
                        {
                            continue;
                        }
                        // Prevent inner features from claiming far-away exterior bulk stock
                        if cat != FeatCat::OuterEnvelopeShoulders && enclosed_axes == 0 && dist > 4.5 * h {
                            continue;
                        }
                        // Slight preference for enclosed interior feature hits over outer envelope
                        let mut score = dist;
                        if cat == FeatCat::EdgeBreaksBlends {
                            score *= 0.72; // let fillets cleanly claim their immediate bevel corner
                        } else if cat == FeatCat::OuterEnvelopeShoulders && enclosed_axes >= 1 {
                            score *= 1.35;
                        } else if is_enclosed && cat != FeatCat::OuterEnvelopeShoulders {
                            score *= 0.85;
                        }
                        if score < best_score {
                            best_score = score;
                            best_g = g;
                        }
                    }

                    // If voxel is deeply enclosed on >= 2 axes near center with a main bore group, favor bore
                    if best_g == outer_group_idx && enclosed_axes >= 2 {
                        if let Some(bg) = bore_group_idx {
                            let g = &groups[bg];
                            if r <= g.max_r + 0.5 * h && z >= g.bbox_min[2] && z <= g.bbox_max[2] {
                                best_g = bg;
                            }
                        }
                    }

                    assigned = Some(best_g);
                }

                let g = assigned.unwrap_or(outer_group_idx);
                labels[vi] = (2 + g) as u16;
                counts[g] += 1;
            }
        }
    }

    VoxelResult {
        dims: [nx, ny, nz],
        voxel_size: h,
        origin,
        labels,
        counts,
    }
}

// ---------------------------------------------------------------------------
// Smooth Welded Surface Mesh Extraction for Per-Feature Delta Volumes
// ---------------------------------------------------------------------------

fn extract_feature_fill_mesh(
    vox: &VoxelResult,
    target_label: u16,
    stock: &StockSpec,
) -> Option<FillMeshPayload> {
    let [nx, ny, nz] = vox.dims;
    let h = vox.voxel_size;
    let orig = vox.origin;
    let idx3 = |ix: usize, iy: usize, iz: usize| (ix * ny + iy) * nz + iz;

    // Map quantized grid corner (cx, cy, cz) -> vertex index
    let mut corner_map: HashMap<(u16, u16, u16), u32> = HashMap::new();
    let mut verts: Vec<V3> = Vec::new();
    let mut orig_verts: Vec<V3> = Vec::new();
    let mut tris: Vec<[u32; 3]> = Vec::new();

    let mut get_v = |cx: usize, cy: usize, cz: usize| -> u32 {
        let key = (cx as u16, cy as u16, cz as u16);
        if let Some(&id) = corner_map.get(&key) {
            return id;
        }
        let id = verts.len() as u32;
        let p = [
            orig[0] + (cx as f64) * h,
            orig[1] + (cy as f64) * h,
            orig[2] + (cz as f64) * h,
        ];
        verts.push(p);
        orig_verts.push(p);
        corner_map.insert(key, id);
        id
    };

    let is_target = |ix: isize, iy: isize, iz: isize| -> bool {
        if ix < 0 || iy < 0 || iz < 0 || ix >= nx as isize || iy >= ny as isize || iz >= nz as isize {
            return false;
        }
        vox.labels[idx3(ix as usize, iy as usize, iz as usize)] == target_label
    };

    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                if vox.labels[idx3(ix, iy, iz)] != target_label {
                    continue;
                }
                let (i, j, k) = (ix as isize, iy as isize, iz as isize);

                // +X face
                if !is_target(i + 1, j, k) {
                    let v0 = get_v(ix + 1, iy, iz);
                    let v1 = get_v(ix + 1, iy + 1, iz);
                    let v2 = get_v(ix + 1, iy + 1, iz + 1);
                    let v3 = get_v(ix + 1, iy, iz + 1);
                    tris.push([v0, v1, v2]);
                    tris.push([v0, v2, v3]);
                }
                // -X face
                if !is_target(i - 1, j, k) {
                    let v0 = get_v(ix, iy, iz);
                    let v1 = get_v(ix, iy, iz + 1);
                    let v2 = get_v(ix, iy + 1, iz + 1);
                    let v3 = get_v(ix, iy + 1, iz);
                    tris.push([v0, v1, v2]);
                    tris.push([v0, v2, v3]);
                }
                // +Y face
                if !is_target(i, j + 1, k) {
                    let v0 = get_v(ix, iy + 1, iz);
                    let v1 = get_v(ix, iy + 1, iz + 1);
                    let v2 = get_v(ix + 1, iy + 1, iz + 1);
                    let v3 = get_v(ix + 1, iy + 1, iz);
                    tris.push([v0, v1, v2]);
                    tris.push([v0, v2, v3]);
                }
                // -Y face
                if !is_target(i, j - 1, k) {
                    let v0 = get_v(ix, iy, iz);
                    let v1 = get_v(ix + 1, iy, iz);
                    let v2 = get_v(ix + 1, iy, iz + 1);
                    let v3 = get_v(ix, iy, iz + 1);
                    tris.push([v0, v1, v2]);
                    tris.push([v0, v2, v3]);
                }
                // +Z face
                if !is_target(i, j, k + 1) {
                    let v0 = get_v(ix, iy, iz + 1);
                    let v1 = get_v(ix + 1, iy, iz + 1);
                    let v2 = get_v(ix + 1, iy + 1, iz + 1);
                    let v3 = get_v(ix, iy + 1, iz + 1);
                    tris.push([v0, v1, v2]);
                    tris.push([v0, v2, v3]);
                }
                // -Z face
                if !is_target(i, j, k - 1) {
                    let v0 = get_v(ix, iy, iz);
                    let v1 = get_v(ix, iy + 1, iz);
                    let v2 = get_v(ix + 1, iy + 1, iz);
                    let v3 = get_v(ix + 1, iy, iz);
                    tris.push([v0, v1, v2]);
                    tris.push([v0, v2, v3]);
                }
            }
        }
    }

    if verts.is_empty() || tris.is_empty() {
        return None;
    }

    // Build vertex adjacency for 2-pass bounded Taubin smoothing (removes voxel staircasing
    // while keeping flat faces razor flat and clamping outer stock boundary cleanly!)
    let v_count = verts.len();
    let mut adj: Vec<Vec<u32>> = vec![Vec::new(); v_count];
    for &[a, b, c] in &tris {
        adj[a as usize].push(b);
        adj[a as usize].push(c);
        adj[b as usize].push(a);
        adj[b as usize].push(c);
        adj[c as usize].push(a);
        adj[c as usize].push(b);
    }

    let max_disp = h * 0.46;
    let mut next_verts = verts.clone();
    for &factor in &[0.45_f64, -0.47_f64, 0.40_f64, -0.42_f64] {
        for vi in 0..v_count {
            let nbrs = &adj[vi];
            if nbrs.is_empty() {
                continue;
            }
            let mut avg = [0.0; 3];
            for &ni in nbrs {
                let np = verts[ni as usize];
                avg[0] += np[0];
                avg[1] += np[1];
                avg[2] += np[2];
            }
            let inv = 1.0 / (nbrs.len() as f64);
            let cur = verts[vi];
            let orig_p = orig_verts[vi];
            let mut p = [
                cur[0] + factor * (avg[0] * inv - cur[0]),
                cur[1] + factor * (avg[1] * inv - cur[1]),
                cur[2] + factor * (avg[2] * inv - cur[2]),
            ];
            for k in 0..3 {
                p[k] = p[k].clamp(orig_p[k] - max_disp, orig_p[k] + max_disp);
            }
            next_verts[vi] = p;
        }
        verts.copy_from_slice(&next_verts);
    }

    // Snap vertices sitting on the outer stock boundary cleanly onto exact cylinder / block planes!
    let snap_tol = h * 0.85;
    let z_lo = stock.bbox_mm.min[2];
    let z_hi = stock.bbox_mm.max[2];
    if stock.form == "cylinder" {
        let r_stock = stock.radius_mm.unwrap_or(stock.dimensions_mm.x * 0.5);
        for p in &mut verts {
            if (p[2] - z_lo).abs() <= snap_tol {
                p[2] = z_lo;
            } else if (p[2] - z_hi).abs() <= snap_tol {
                p[2] = z_hi;
            }
            let r = p[0].hypot(p[1]);
            if r > 1e-6 && (r - r_stock).abs() <= snap_tol && r >= r_stock - snap_tol {
                let s = r_stock / r;
                p[0] *= s;
                p[1] *= s;
            }
        }
    } else {
        for p in &mut verts {
            for k in 0..3 {
                if (p[k] - stock.bbox_mm.min[k]).abs() <= snap_tol {
                    p[k] = stock.bbox_mm.min[k];
                } else if (p[k] - stock.bbox_mm.max[k]).abs() <= snap_tol {
                    p[k] = stock.bbox_mm.max[k];
                }
            }
        }
    }

    // Compute area-weighted smooth vertex normals
    let mut normals: Vec<V3> = vec![[0.0; 3]; v_count];
    for &[a, b, c] in &tris {
        let pa = verts[a as usize];
        let pb = verts[b as usize];
        let pc = verts[c as usize];
        let n = cross3(sub3(pb, pa), sub3(pc, pa));
        for &vi in &[a, b, c] {
            normals[vi as usize][0] += n[0];
            normals[vi as usize][1] += n[1];
            normals[vi as usize][2] += n[2];
        }
    }

    let mut pos_bytes = Vec::with_capacity(v_count * 12);
    let mut norm_bytes = Vec::with_capacity(v_count * 12);
    for i in 0..v_count {
        let p = verts[i];
        let n = unit3(normals[i]).unwrap_or([0.0, 0.0, 1.0]);
        for c in p {
            pos_bytes.extend_from_slice(&(c as f32).to_le_bytes());
        }
        for c in n {
            norm_bytes.extend_from_slice(&(c as f32).to_le_bytes());
        }
    }

    let mut idx_bytes = Vec::with_capacity(tris.len() * 12);
    for &[a, b, c] in &tris {
        idx_bytes.extend_from_slice(&a.to_le_bytes());
        idx_bytes.extend_from_slice(&b.to_le_bytes());
        idx_bytes.extend_from_slice(&c.to_le_bytes());
    }

    Some(FillMeshPayload {
        format: "indexed_f32_le_b64".to_string(),
        positions_f32_b64: base64_encode(&pos_bytes),
        normals_f32_b64: base64_encode(&norm_bytes),
        indices_u32_b64: base64_encode(&idx_bytes),
        vertex_count: v_count,
        triangle_count: tris.len(),
    })
}

// ---------------------------------------------------------------------------
// High-Res Part CAD Mesh + Per-Triangle Face IDs + Crease Edges
// ---------------------------------------------------------------------------

fn build_part_mesh_payload(
    positions: &[V3],
    normals: &[V3],
    triangles: &[[u32; 3]],
    tri_face_ids: &[u32],
    frame: &CenteredFrame,
) -> PartMeshPayload {
    const CREASE_COS: f64 = 0.9063077870366499; // cos(25 deg)
    let v_count = positions.len();
    let mut pos_bytes = Vec::with_capacity(v_count * 12);
    let mut norm_bytes = Vec::with_capacity(v_count * 12);
    for i in 0..v_count {
        let p = positions[i];
        let n = normals.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
        for c in p {
            pos_bytes.extend_from_slice(&(c as f32).to_le_bytes());
        }
        for c in n {
            norm_bytes.extend_from_slice(&(c as f32).to_le_bytes());
        }
    }

    let mut idx_bytes = Vec::with_capacity(triangles.len() * 12);
    let mut fid_bytes = Vec::with_capacity(triangles.len() * 4);
    for (ti, &[a, b, c]) in triangles.iter().enumerate() {
        idx_bytes.extend_from_slice(&a.to_le_bytes());
        idx_bytes.extend_from_slice(&b.to_le_bytes());
        idx_bytes.extend_from_slice(&c.to_le_bytes());
        fid_bytes.extend_from_slice(&tri_face_ids[ti].to_le_bytes());
    }

    // Sharp crease edges (> 25 deg dihedral) + boundary edges
    type EdgeKey = ([i64; 3], [i64; 3]);
    struct EdgeRec {
        a: V3,
        b: V3,
        n0: V3,
        count: u8,
        sharp: bool,
    }
    let qpt = |p: V3| -> [i64; 3] {
        [
            (p[0] * 1000.0).round() as i64,
            (p[1] * 1000.0).round() as i64,
            (p[2] * 1000.0).round() as i64,
        ]
    };

    let mut edge_map: HashMap<EdgeKey, EdgeRec> = HashMap::with_capacity(triangles.len() * 2);
    for &[ia, ib, ic] in triangles {
        let pa = positions[ia as usize];
        let pb = positions[ib as usize];
        let pc = positions[ic as usize];
        let Some(n) = unit3(cross3(sub3(pb, pa), sub3(pc, pa))) else {
            continue;
        };
        for (u, v) in [(pa, pb), (pb, pc), (pc, pa)] {
            let qu = qpt(u);
            let qv = qpt(v);
            if qu == qv {
                continue;
            }
            let (key, a_pt, b_pt) = if qu < qv {
                ((qu, qv), u, v)
            } else {
                ((qv, qu), v, u)
            };
            edge_map
                .entry(key)
                .and_modify(|e| {
                    e.count = e.count.saturating_add(1);
                    if dot3(e.n0, n) < CREASE_COS {
                        e.sharp = true;
                    }
                })
                .or_insert(EdgeRec {
                    a: a_pt,
                    b: b_pt,
                    n0: n,
                    count: 1,
                    sharp: false,
                });
        }
    }

    let mut edge_bytes = Vec::new();
    let mut edge_segment_count = 0usize;
    for e in edge_map.values() {
        if e.sharp || e.count == 1 {
            edge_segment_count += 1;
            for c in e.a {
                edge_bytes.extend_from_slice(&(c as f32).to_le_bytes());
            }
            for c in e.b {
                edge_bytes.extend_from_slice(&(c as f32).to_le_bytes());
            }
        }
    }

    PartMeshPayload {
        format: "indexed_f32_le_b64".to_string(),
        positions_f32_b64: base64_encode(&pos_bytes),
        normals_f32_b64: base64_encode(&norm_bytes),
        indices_u32_b64: base64_encode(&idx_bytes),
        tri_face_ids_u32_b64: base64_encode(&fid_bytes),
        edges_f32_b64: if edge_segment_count > 0 {
            Some(base64_encode(&edge_bytes))
        } else {
            None
        },
        vertex_count: v_count,
        triangle_count: triangles.len(),
        edge_segment_count,
        bbox_mm: BboxMm {
            min: [
                r4(frame.part_min[0]),
                r4(frame.part_min[1]),
                r4(frame.part_min[2]),
            ],
            max: [
                r4(frame.part_max[0]),
                r4(frame.part_max[1]),
                r4(frame.part_max[2]),
            ],
        },
        dimensions_mm: DimsMm {
            x: r4((frame.part_max[0] - frame.part_min[0]).max(0.0)),
            y: r4((frame.part_max[1] - frame.part_min[1]).max(0.0)),
            z: r4((frame.part_max[2] - frame.part_min[2]).max(0.0)),
        },
        frame: "part_centered_z_up_mm".to_string(),
        units: "mm".to_string(),
    }
}

// ---------------------------------------------------------------------------
// End-to-End De-Feature Analysis Pipeline
// ---------------------------------------------------------------------------

fn analyze_step_bytes(
    bytes: &[u8],
    part_name: &str,
    requested_stock: &str,
) -> Result<AnalyzeResponse, String> {
    let t_total = Instant::now();

    // 1. Load STEP -> MfgPartModel (Tier-0)
    let t_load = Instant::now();
    let session = StepSession::from_step_bytes(bytes, None, Some(part_name))
        .map_err(|e| format!("STEP load failed: {e}"))?;
    let model = session.mfg_model();
    let sha256 = session.source_sha256().to_string();

    // Evaluate display tessellation once (includes exact per-triangle tri_face!)
    let (eval_mesh, _refused) = model.tess_bvh().display_plan().evaluate();
    if eval_mesh.positions.is_empty() || eval_mesh.triangles.is_empty() {
        return Err("STEP tessellation produced an empty mesh".to_string());
    }
    let raw_positions: Vec<V3> = eval_mesh.positions.iter().map(|p| [p.x, p.y, p.z]).collect();
    let load_ms = t_load.elapsed().as_millis() as u64;

    // 2. Centered frame + Target Stock + Feature Recognition + Symmetry Grouping
    let t_rec = Instant::now();
    let frame = compute_centered_frame(model, &raw_positions);
    let stock = compute_stock(&frame, requested_stock);

    // Transform mesh into centered frame once
    let positions: Vec<V3> = raw_positions.iter().map(|&p| frame.pt(p)).collect();
    let normals: Vec<V3> = (0..positions.len())
        .map(|i| {
            eval_mesh
                .normals
                .get(i)
                .map(|n| unit3(frame.dir([n.x, n.y, n.z])).unwrap_or([0.0, 0.0, 1.0]))
                .unwrap_or([0.0, 0.0, 1.0])
        })
        .collect();

    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(eval_mesh.triangles.len());
    let mut tri_face_ids: Vec<u32> = Vec::with_capacity(eval_mesh.triangles.len());
    let v_len = positions.len();
    for (ti, &[a, b, c]) in eval_mesh.triangles.iter().enumerate() {
        if (a as usize) < v_len
            && (b as usize) < v_len
            && (c as usize) < v_len
            && a != b
            && b != c
            && c != a
        {
            triangles.push([a, b, c]);
            tri_face_ids.push(eval_mesh.tri_face.get(ti).copied().unwrap_or(0));
        }
    }

    let infos = classify_faces(model, &frame, &stock);
    let (mut draft_groups, hole_cyls) = build_feature_groups(model, &infos, &frame, &stock);

    // Build face_id -> group_idx lookup
    let outer_fallback = draft_groups.len().saturating_sub(1);
    let mut face_to_group = vec![outer_fallback; infos.len()];
    for (gi, g) in draft_groups.iter().enumerate() {
        for &fid in &g.face_ids {
            if let Some(slot) = face_to_group.get_mut(fid as usize) {
                *slot = gi;
            }
        }
    }

    let five_axis = detect_five_axis_from_mfg_model(model);
    let five_axis_mode = match five_axis.mode {
        FiveAxisMode::None => if frame.is_rotational {
            "Turn-Mill / 3-Axis".to_string()
        } else {
            "3-Axis Prismatic".to_string()
        },
        FiveAxisMode::Indexed3Plus2 => "3+2 Indexed 5-Axis".to_string(),
        FiveAxisMode::Simultaneous5Axis => "5-Axis Simultaneous".to_string(),
        FiveAxisMode::Hybrid => "Hybrid 3+2 + 5-Axis Simultaneous".to_string(),
    };
    let recognize_ms = t_rec.elapsed().as_millis() as u64;

    // 3. Fast 3-Axis Voxelization & Volumetric Delta Assignment
    let t_vox = Instant::now();
    let vox = voxelize_and_assign(
        &positions,
        &triangles,
        &tri_face_ids,
        &face_to_group,
        &draft_groups,
        &hole_cyls,
        &frame,
        &stock,
    );
    let voxelize_ms = t_vox.elapsed().as_millis() as u64;

    // Re-sort within identical category rank by ascending voxel count (finer -> coarser)
    // keeping OuterEnvelopeShoulders strictly last!
    let mut order_indices: Vec<usize> = (0..draft_groups.len()).collect();
    order_indices.sort_by(|&a, &b| {
        draft_groups[a]
            .cat
            .order_rank()
            .cmp(&draft_groups[b].cat.order_rank())
            .then_with(|| vox.counts[a].cmp(&vox.counts[b]))
    });

    // Drop any non-final group that has BOTH 0 voxels and 0 faces (defensive guard)
    order_indices.retain(|&gi| {
        draft_groups[gi].cat == FeatCat::OuterEnvelopeShoulders
            || vox.counts[gi] > 0
            || !draft_groups[gi].face_ids.is_empty()
    });

    // 4. Extract Smooth Fill Meshes + Part CAD Mesh
    let t_mesh = Instant::now();
    let part_mesh = build_part_mesh_payload(&positions, &normals, &triangles, &tri_face_ids, &frame);

    let part_vol = model.mass_and_frame().volume_mm3.max(1.0);
    let stock_vol = stock.volume_mm3.max(part_vol + 1.0);
    let delta_vol = (stock_vol - part_vol).max(0.0);
    let part_pct = (part_vol / stock_vol * 100.0).clamp(0.0, 99.99);
    let total_delta_voxels: usize = order_indices.iter().map(|&gi| vox.counts[gi]).sum();

    let mut cat_variant_counts: HashMap<FeatCat, usize> = HashMap::new();
    let mut features: Vec<FeatureGroupPayload> = Vec::with_capacity(order_indices.len());
    let mut cum_vol = part_vol;
    let total_steps = order_indices.len();

    for (step_idx, &gi) in order_indices.iter().enumerate() {
        let g = &mut draft_groups[gi];
        let v_cnt = vox.counts[gi];
        let is_last = step_idx + 1 == total_steps;

        let fill_vol_mm3 = if total_delta_voxels > 0 {
            if is_last {
                (stock_vol - cum_vol).max(0.0)
            } else {
                delta_vol * (v_cnt as f64 / total_delta_voxels as f64)
            }
        } else if is_last {
            delta_vol
        } else {
            0.0
        };
        cum_vol = (cum_vol + fill_vol_mm3).min(stock_vol);

        let fill_pct = if delta_vol > 1e-6 {
            (fill_vol_mm3 / delta_vol * 100.0).clamp(0.0, 100.0)
        } else {
            0.0
        };
        let cum_stock_pct = if is_last {
            100.0
        } else {
            (cum_vol / stock_vol * 100.0).clamp(part_pct, 100.0)
        };

        let variant = {
            let e = cat_variant_counts.entry(g.cat).or_insert(0);
            let cur = *e;
            *e += 1;
            cur
        };

        let fill_mesh = if v_cnt > 0 {
            extract_feature_fill_mesh(&vox, (2 + gi) as u16, &stock)
        } else {
            None
        };

        features.push(FeatureGroupPayload {
            id: format!("feat_{:02}", step_idx + 1),
            order: step_idx + 1,
            name: g.name.clone(),
            category: g.cat.key().to_string(),
            category_label: g.cat.label().to_string(),
            process_hint: g.process_hint.clone(),
            color_hex: g.cat.color(variant).to_string(),
            description: g.description.clone(),
            ordering_rationale: g.cat.rationale().to_string(),
            is_symmetric: g.is_symmetric,
            symmetry_kind: g.symmetry_kind.clone(),
            instance_count: g.instance_count,
            angular_pitch_deg: g.angular_pitch_deg,
            symmetry_axis: g.symmetry_axis,
            prototype_face_count: g.prototype_face_ids.len(),
            total_face_count: g.face_ids.len(),
            face_ids: g.face_ids.clone(),
            prototype_face_ids: g.prototype_face_ids.clone(),
            centroid_mm: [r3(g.centroid_mm[0]), r3(g.centroid_mm[1]), r3(g.centroid_mm[2])],
            bbox_mm: BboxMm {
                min: [r3(g.bbox_min[0]), r3(g.bbox_min[1]), r3(g.bbox_min[2])],
                max: [r3(g.bbox_max[0]), r3(g.bbox_max[1]), r3(g.bbox_max[2])],
            },
            fill_volume_mm3: r2(fill_vol_mm3),
            fill_volume_cm3: r3(fill_vol_mm3 / 1000.0),
            fill_volume_pct: r2(fill_pct),
            cumulative_stock_pct: r2(cum_stock_pct),
            voxel_count: v_cnt,
            fill_mesh,
        });
    }
    let mesh_ms = t_mesh.elapsed().as_millis() as u64;

    // Summary & symmetry compression stats
    let feature_group_count = features.len();
    let total_instance_count: usize = features.iter().map(|f| f.instance_count).sum();
    let symmetric_group_count = features.iter().filter(|f| f.is_symmetric).count();
    let symmetry_compression_ratio = if feature_group_count > 0 {
        r2(total_instance_count as f64 / feature_group_count as f64)
    } else {
        1.0
    };
    let mut polar_counts: Vec<usize> = features
        .iter()
        .filter(|f| f.symmetry_kind == "polar" && f.instance_count >= 2)
        .map(|f| f.instance_count)
        .collect();
    polar_counts.sort_unstable_by(|a, b| b.cmp(a));
    polar_counts.dedup();

    let total_ms = t_total.elapsed().as_millis() as u64;

    Ok(AnalyzeResponse {
        part_name: part_name.to_string(),
        sha256,
        cached: false,
        summary: AnalyzeSummary {
            part_volume_mm3: r2(part_vol),
            part_volume_cm3: r3(part_vol / 1000.0),
            stock_volume_mm3: r2(stock_vol),
            stock_volume_cm3: r3(stock_vol / 1000.0),
            delta_volume_mm3: r2(delta_vol),
            delta_volume_cm3: r3(delta_vol / 1000.0),
            part_volume_pct: r2(part_pct),
            removable_stock_pct: r2(100.0 - part_pct),
            total_face_count: infos.len(),
            feature_group_count,
            total_instance_count,
            unique_prototype_count: feature_group_count,
            symmetry_compression_ratio,
            symmetric_group_count,
            dominant_polar_counts: polar_counts,
            mirror_plane_count: model.symmetry().planes.len(),
            voxel_grid_dims: vox.dims,
            voxel_size_mm: r3(vox.voxel_size),
            five_axis_mode,
        },
        stock,
        part_mesh,
        features,
        timings_ms: TimingsMs {
            load_ms,
            recognize_ms,
            voxelize_ms,
            mesh_ms,
            total_ms,
        },
    })
}

// ---------------------------------------------------------------------------
// Sample Discovery & Caching Server State
// ---------------------------------------------------------------------------

struct ServerState {
    static_dir: PathBuf,
    samples: Vec<SampleEntry>,
    cache: RwLock<HashMap<(String, String), Arc<AnalyzeResponse>>>,
}

fn discover_samples(repo_root: &Path) -> Vec<SampleEntry> {
    let mut out = Vec::new();

    // Primary showcase sample if present on disk
    let emm0sh_path = PathBuf::from(r"C:\Users\Rajesh\Downloads\The Part - @emm0sh.step");
    if let Ok(meta) = fs::metadata(&emm0sh_path) {
        out.push(SampleEntry {
            id: "emm0sh".to_string(),
            name: "The Part - @emm0sh".to_string(),
            filename: "The Part - @emm0sh.step".to_string(),
            size_bytes: meta.len(),
            is_default: true,
            path: emm0sh_path,
        });
    }

    // Bundled examples/step/*.step
    let step_dir = repo_root.join("examples").join("step");
    if let Ok(entries) = fs::read_dir(&step_dir) {
        let mut paths: Vec<PathBuf> = entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| {
                p.extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"))
            })
            .collect();
        paths.sort();
        for p in paths {
            if let Ok(meta) = fs::metadata(&p) {
                let filename = p
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or("sample.step")
                    .to_string();
                let stem = p
                    .file_stem()
                    .and_then(|n| n.to_str())
                    .unwrap_or("sample")
                    .to_string();
                let pretty = stem
                    .replace('_', " ")
                    .split_whitespace()
                    .map(|w| {
                        let mut c = w.chars();
                        match c.next() {
                            Some(f) => f.to_uppercase().collect::<String>() + c.as_str(),
                            None => String::new(),
                        }
                    })
                    .collect::<Vec<_>>()
                    .join(" ");
                let is_default = out.is_empty();
                out.push(SampleEntry {
                    id: stem,
                    name: pretty,
                    filename,
                    size_bytes: meta.len(),
                    is_default,
                    path: p,
                });
            }
        }
    }
    out
}

fn find_repo_root() -> PathBuf {
    if let Ok(cwd) = env::current_dir() {
        if cwd.join("tools").join("defeature-studio").exists()
            || cwd.join("examples").join("step").exists()
        {
            return cwd;
        }
        if let Some(p) = cwd.parent() {
            if p.join("examples").join("step").exists() {
                return p.to_path_buf();
            }
        }
    }
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."))
}

// ---------------------------------------------------------------------------
// Zero-Dependency Multi-Threaded HTTP/1.1 Server
// ---------------------------------------------------------------------------

fn url_decode(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(hex_str) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                if let Ok(val) = u8::from_str_radix(hex_str, 16) {
                    out.push(val);
                    i += 3;
                    continue;
                }
            }
        } else if bytes[i] == b'+' {
            out.push(b' ');
            i += 1;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn parse_query(query: &str) -> HashMap<String, String> {
    let mut map = HashMap::new();
    for pair in query.split('&') {
        if pair.is_empty() {
            continue;
        }
        if let Some((k, v)) = pair.split_once('=') {
            map.insert(url_decode(k), url_decode(v));
        } else {
            map.insert(url_decode(pair), String::new());
        }
    }
    map
}

fn mime_type(path: &Path) -> &'static str {
    match path
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .as_deref()
    {
        Some("html") | Some("htm") => "text/html; charset=utf-8",
        Some("js") | Some("mjs") => "application/javascript; charset=utf-8",
        Some("css") => "text/css; charset=utf-8",
        Some("json") => "application/json; charset=utf-8",
        Some("svg") => "image/svg+xml",
        Some("png") => "image/png",
        Some("jpg") | Some("jpeg") => "image/jpeg",
        Some("ico") => "image/x-icon",
        Some("wasm") => "application/wasm",
        _ => "application/octet-stream",
    }
}

fn write_response(
    stream: &mut TcpStream,
    status: u16,
    reason: &str,
    content_type: &str,
    body: &[u8],
) {
    let header = format!(
        "HTTP/1.1 {status} {reason}\r\n\
         Content-Type: {content_type}\r\n\
         Content-Length: {}\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n\
         Access-Control-Allow-Headers: Content-Type\r\n\
         Connection: close\r\n\r\n",
        body.len()
    );
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

fn write_json<T: Serialize>(stream: &mut TcpStream, status: u16, reason: &str, payload: &T) {
    match serde_json::to_vec(payload) {
        Ok(bytes) => write_response(stream, status, reason, "application/json; charset=utf-8", &bytes),
        Err(e) => {
            let err = format!(r#"{{"error":"serialization failed: {e}"}}"#);
            write_response(stream, 500, "Internal Server Error", "application/json; charset=utf-8", err.as_bytes());
        }
    }
}

fn write_error(stream: &mut TcpStream, status: u16, reason: &str, msg: &str) {
    let val = serde_json::json!({ "error": msg });
    write_json(stream, status, reason, &val);
}

fn handle_connection(mut stream: TcpStream, state: Arc<ServerState>) {
    let _ = stream.set_read_timeout(Some(std::time::Duration::from_secs(60)));
    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });

    // Request line
    let mut req_line = String::new();
    if reader.read_line(&mut req_line).unwrap_or(0) == 0 {
        return;
    }
    let parts: Vec<&str> = req_line.trim().split_whitespace().collect();
    if parts.len() < 2 {
        return;
    }
    let method = parts[0];
    let target = parts[1];
    let (raw_path, raw_query) = target.split_once('?').unwrap_or((target, ""));
    let path = url_decode(raw_path);
    let query = parse_query(raw_query);

    // Headers
    let mut headers: HashMap<String, String> = HashMap::new();
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        let trimmed = line.trim_end_matches(['\r', '\n']);
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        }
    }

    if headers
        .get("expect")
        .is_some_and(|v| v.eq_ignore_ascii_case("100-continue"))
    {
        let _ = stream.write_all(b"HTTP/1.1 100 Continue\r\n\r\n");
        let _ = stream.flush();
    }

    // CORS preflight
    if method == "OPTIONS" {
        write_response(&mut stream, 204, "No Content", "text/plain", b"");
        return;
    }

    // Read body if Content-Length present (cap at 128 MB)
    let content_length: usize = headers
        .get("content-length")
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    if content_length > 128 * 1024 * 1024 {
        write_error(&mut stream, 413, "Payload Too Large", "STEP upload exceeds 128 MB limit");
        return;
    }
    let mut body = vec![0u8; content_length];
    if content_length > 0 && reader.read_exact(&mut body).is_err() {
        write_error(&mut stream, 400, "Bad Request", "incomplete request body");
        return;
    }

    // Route API endpoints
    if method == "GET" && path == "/api/samples" {
        let default_sample_id = state
            .samples
            .iter()
            .find(|s| s.is_default)
            .or_else(|| state.samples.first())
            .map(|s| s.id.clone());
        let resp = SamplesResponse {
            default_sample_id,
            samples: state.samples.clone(),
        };
        write_json(&mut stream, 200, "OK", &resp);
        return;
    }

    if method == "POST" && path == "/api/analyze" {
        let ct = headers
            .get("content-type")
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_default();

        let (step_bytes, part_name, stock_form) = if ct.contains("application/json") {
            let req: AnalyzeJsonRequest = match serde_json::from_slice(&body) {
                Ok(r) => r,
                Err(e) => {
                    write_error(&mut stream, 400, "Bad Request", &format!("invalid JSON: {e}"));
                    return;
                }
            };
            let stock_form = req
                .stock_form
                .unwrap_or_else(|| "auto".to_string())
                .to_ascii_lowercase();
            let sample = if let Some(sid) = req.sample_id.as_deref() {
                state.samples.iter().find(|s| s.id == sid || s.filename == sid)
            } else {
                state.samples.iter().find(|s| s.is_default).or_else(|| state.samples.first())
            };
            let Some(sample) = sample else {
                write_error(&mut stream, 404, "Not Found", "requested sample_id not found");
                return;
            };
            match fs::read(&sample.path) {
                Ok(b) => (b, sample.filename.clone(), stock_form),
                Err(e) => {
                    write_error(
                        &mut stream,
                        500,
                        "Internal Server Error",
                        &format!("failed to read sample {}: {e}", sample.filename),
                    );
                    return;
                }
            }
        } else {
            // Raw STEP bytes upload
            if body.is_empty() {
                write_error(&mut stream, 400, "Bad Request", "empty STEP upload body");
                return;
            }
            let name = query
                .get("name")
                .cloned()
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| "uploaded.step".to_string());
            let stock_form = query
                .get("stock")
                .or_else(|| query.get("stock_form"))
                .cloned()
                .unwrap_or_else(|| "auto".to_string())
                .to_ascii_lowercase();
            (body, name, stock_form)
        };

        let norm_stock = match stock_form.as_str() {
            "cylinder" => "cylinder",
            "block" => "block",
            _ => "auto",
        };

        let sha = hex::encode(Sha256::digest(&step_bytes));
        let cache_key = (sha.clone(), norm_stock.to_string());

        if let Ok(guard) = state.cache.read() {
            if let Some(hit) = guard.get(&cache_key) {
                let mut cloned = (**hit).clone();
                cloned.cached = true;
                cloned.part_name = part_name;
                write_json(&mut stream, 200, "OK", &cloned);
                return;
            }
        }

        eprintln!(
            "[defeature] analyzing '{}' ({:.2} MB, stock={})...",
            part_name,
            step_bytes.len() as f64 / (1024.0 * 1024.0),
            norm_stock
        );
        match analyze_step_bytes(&step_bytes, &part_name, norm_stock) {
            Ok(resp) => {
                eprintln!(
                    "[defeature] done '{}' in {} ms: {} features ({} instances -> {} prototypes, {:.2}x), stock={} {:.1}% -> 100.0%",
                    resp.part_name,
                    resp.timings_ms.total_ms,
                    resp.summary.feature_group_count,
                    resp.summary.total_instance_count,
                    resp.summary.unique_prototype_count,
                    resp.summary.symmetry_compression_ratio,
                    resp.stock.form,
                    resp.summary.part_volume_pct,
                );
                let arc = Arc::new(resp.clone());
                if let Ok(mut guard) = state.cache.write() {
                    guard.insert(cache_key, arc);
                }
                write_json(&mut stream, 200, "OK", &resp);
            }
            Err(e) => {
                eprintln!("[defeature] error analyzing '{}': {e}", part_name);
                write_error(&mut stream, 422, "Unprocessable Entity", &e);
            }
        }
        return;
    }

    // Static file server from tools/defeature-studio/
    if method == "GET" {
        let rel = if path == "/" || path.is_empty() {
            "index.html"
        } else {
            path.trim_start_matches('/')
        };
        // Reject path traversal
        if rel.contains("..") || rel.contains('\\') {
            write_error(&mut stream, 403, "Forbidden", "invalid path");
            return;
        }
        let file_path = state.static_dir.join(rel);
        if file_path.is_file() {
            match fs::read(&file_path) {
                Ok(data) => {
                    write_response(&mut stream, 200, "OK", mime_type(&file_path), &data);
                }
                Err(e) => {
                    write_error(&mut stream, 500, "Internal Server Error", &format!("read error: {e}"));
                }
            }
        } else {
            write_error(
                &mut stream,
                404,
                "Not Found",
                &format!("static file not found: {rel}"),
            );
        }
        return;
    }

    write_error(&mut stream, 405, "Method Not Allowed", "method not allowed");
}

// ---------------------------------------------------------------------------
// Entry Point
// ---------------------------------------------------------------------------

fn main() {
    let args: Vec<String> = env::args().collect();
    let repo_root = find_repo_root();

    let mut host = env::var("DEFEATURE_HOST").unwrap_or_else(|_| "127.0.0.1".to_string());
    let mut port: u16 = env::var("DEFEATURE_PORT")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(8780);
    let mut static_dir = repo_root.join("tools").join("defeature-studio");
    let mut analyze_file: Option<PathBuf> = None;
    let mut stock_opt = "auto".to_string();

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--port" if i + 1 < args.len() => {
                port = args[i + 1].parse().unwrap_or(port);
                i += 2;
            }
            "--host" if i + 1 < args.len() => {
                host = args[i + 1].clone();
                i += 2;
            }
            "--static-dir" if i + 1 < args.len() => {
                static_dir = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "--analyze-file" if i + 1 < args.len() => {
                analyze_file = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--stock" if i + 1 < args.len() => {
                stock_opt = args[i + 1].clone();
                i += 2;
            }
            _ => {
                i += 1;
            }
        }
    }

    // CLI diagnostic mode: analyze one STEP file and print structured summary
    if let Some(path) = analyze_file {
        let bytes = fs::read(&path).unwrap_or_else(|e| {
            eprintln!("Failed to read {}: {e}", path.display());
            std::process::exit(1);
        });
        let name = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("part.step");
        match analyze_step_bytes(&bytes, name, &stock_opt) {
            Ok(resp) => {
                println!("=== De-Feature Analysis: {} ===", resp.part_name);
                println!(
                    "Stock: {} ({:.1} x {:.1} x {:.1} mm, vol={:.1} cm3) | Part vol={:.1} cm3 ({:.1}%)",
                    resp.stock.form,
                    resp.stock.dimensions_mm.x,
                    resp.stock.dimensions_mm.y,
                    resp.stock.dimensions_mm.z,
                    resp.summary.stock_volume_cm3,
                    resp.summary.part_volume_cm3,
                    resp.summary.part_volume_pct
                );
                println!(
                    "5-Axis: {} | Faces: {} | Groups: {} | Instances: {} ({:.2}x compression) | Polar: {:?} | Mirrors: {}",
                    resp.summary.five_axis_mode,
                    resp.summary.total_face_count,
                    resp.summary.feature_group_count,
                    resp.summary.total_instance_count,
                    resp.summary.symmetry_compression_ratio,
                    resp.summary.dominant_polar_counts,
                    resp.summary.mirror_plane_count
                );
                println!(
                    "Part mesh: {} verts, {} tris, {} crease edges | Voxels: {:?} ({:.2} mm)",
                    resp.part_mesh.vertex_count,
                    resp.part_mesh.triangle_count,
                    resp.part_mesh.edge_segment_count,
                    resp.summary.voxel_grid_dims,
                    resp.summary.voxel_size_mm
                );
                println!(
                    "Timings: load={}ms, recognize={}ms, voxelize={}ms, mesh={}ms, TOTAL={}ms",
                    resp.timings_ms.load_ms,
                    resp.timings_ms.recognize_ms,
                    resp.timings_ms.voxelize_ms,
                    resp.timings_ms.mesh_ms,
                    resp.timings_ms.total_ms
                );
                println!("--- Ordered De-Feature Stack (Part -> 100.0% Solid Stock) ---");
                for f in &resp.features {
                    let sym_tag = if f.is_symmetric {
                        format!(
                            "{}x {}{}",
                            f.instance_count,
                            f.symmetry_kind,
                            f.angular_pitch_deg
                                .map(|p| format!(" ({:.1} deg)", p))
                                .unwrap_or_default()
                        )
                    } else {
                        "unique".to_string()
                    };
                    let tris = f.fill_mesh.as_ref().map_or(0, |m| m.triangle_count);
                    println!(
                        "  #{:02} [{}] {} | {} | {} | faces={}/{} | fill={:.2} cm3 ({:.1}% delta) -> stock={:.1}% | vox={} tris={}",
                        f.order,
                        f.category,
                        f.name,
                        f.process_hint,
                        sym_tag,
                        f.prototype_face_count,
                        f.total_face_count,
                        f.fill_volume_cm3,
                        f.fill_volume_pct,
                        f.cumulative_stock_pct,
                        f.voxel_count,
                        tris
                    );
                }
            }
            Err(e) => {
                eprintln!("Analysis failed: {e}");
                std::process::exit(1);
            }
        }
        return;
    }

    let samples = discover_samples(&repo_root);
    let state = Arc::new(ServerState {
        static_dir: static_dir.clone(),
        samples,
        cache: RwLock::new(HashMap::new()),
    });

    let addr = format!("{host}:{port}");
    let listener = TcpListener::bind(&addr).unwrap_or_else(|e| {
        eprintln!("Failed to bind {addr}: {e}");
        std::process::exit(1);
    });

    println!("============================================================");
    println!("  De-Feature-to-Stock Studio Server");
    println!("  URL:        http://{addr}/");
    println!("  Static UI:  {}", static_dir.display());
    println!("  Samples:    {} discovered", state.samples.len());
    for s in &state.samples {
        println!(
            "    - [{}] {} ({:.2} MB){}",
            s.id,
            s.filename,
            s.size_bytes as f64 / (1024.0 * 1024.0),
            if s.is_default { " [DEFAULT]" } else { "" }
        );
    }
    println!("============================================================");

    for incoming in listener.incoming() {
        match incoming {
            Ok(stream) => {
                let st = Arc::clone(&state);
                thread::spawn(move || handle_connection(stream, st));
            }
            Err(e) => {
                eprintln!("[defeature] accept error: {e}");
            }
        }
    }
}
