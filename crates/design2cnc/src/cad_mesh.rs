//! Compact indexed WebGL triangle mesh + sharp CAD crease-edge extraction for STEP previews
//! and Op 1 machining datum-aligned target-CAD overlays.
//!
//! Pure Rust, zero external Base64 dependencies, zero JS host imports.

use std::collections::HashMap;

use d2cnc_mfg_model::MfgPartModel;
use serde::{Deserialize, Serialize};
use solidcore_tess::MeshTolerance;

use crate::{Result, StepToNcError};

/// Axis-aligned bounding box in millimeters.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CadMeshBbox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// Axis-aligned bounding dimensions in millimeters.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CadMeshDimensions {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Compact indexed WebGL mesh payload (`indexed_f32_le_b64`) suitable for direct TypedArray
/// decoding (`Float32Array` / `Uint32Array`) in browser WebGL / Three.js viewers.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CadMeshPayload {
    pub format: String,
    pub positions_f32_b64: String,
    pub normals_f32_b64: String,
    pub indices_u32_b64: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edges_f32_b64: Option<String>,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub edge_segment_count: usize,
    pub bbox_mm: CadMeshBbox,
    pub dimensions_mm: CadMeshDimensions,
    pub frame: String,
    pub units: String,
    pub coordinate_convention: String,
}

const CREASE_COS_THRESHOLD: f64 = 0.9063077870366499; // cos(25 deg)

fn round4(v: f64) -> f64 {
    if v.is_finite() {
        let r = (v * 10_000.0).round() / 10_000.0;
        if r == 0.0 { 0.0 } else { r }
    } else {
        0.0
    }
}

fn transform_point(rows: &[[f64; 4]; 3], p: [f64; 3]) -> [f64; 3] {
    [
        rows[0][0] * p[0] + rows[0][1] * p[1] + rows[0][2] * p[2] + rows[0][3],
        rows[1][0] * p[0] + rows[1][1] * p[1] + rows[1][2] * p[2] + rows[1][3],
        rows[2][0] * p[0] + rows[2][1] * p[1] + rows[2][2] * p[2] + rows[2][3],
    ]
}

fn transform_normal(rows: &[[f64; 4]; 3], n: [f64; 3]) -> [f64; 3] {
    let x = rows[0][0] * n[0] + rows[0][1] * n[1] + rows[0][2] * n[2];
    let y = rows[1][0] * n[0] + rows[1][1] * n[1] + rows[1][2] * n[2];
    let z = rows[2][0] * n[0] + rows[2][1] * n[1] + rows[2][2] * n[2];
    normalize_or_up([x, y, z])
}

fn normalize_or_up(v: [f64; 3]) -> [f64; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len.is_finite() && len > 1e-12 {
        let out = [v[0] / len, v[1] / len, v[2] / len];
        if out.iter().all(|c| c.is_finite()) {
            return out;
        }
    }
    [0.0, 0.0, 1.0]
}

fn det3(rows: &[[f64; 4]; 3]) -> f64 {
    rows[0][0] * (rows[1][1] * rows[2][2] - rows[1][2] * rows[2][1])
        - rows[0][1] * (rows[1][0] * rows[2][2] - rows[1][2] * rows[2][0])
        + rows[0][2] * (rows[1][0] * rows[2][1] - rows[1][1] * rows[2][0])
}

fn tri_normal(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Option<[f64; 3]> {
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len.is_finite() && len > 1e-12 {
        Some([n[0] / len, n[1] / len, n[2] / len])
    } else {
        None
    }
}

fn quantize_pt(p: [f64; 3]) -> [i64; 3] {
    [
        (p[0] * 1_000.0).round() as i64,
        (p[1] * 1_000.0).round() as i64,
        (p[2] * 1_000.0).round() as i64,
    ]
}

/// RFC 4648 standard Base64 encoder (pure Rust, zero crate dependencies).
pub fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    let mut chunks = input.chunks_exact(3);
    for c in &mut chunks {
        let n = ((c[0] as u32) << 16) | ((c[1] as u32) << 8) | (c[2] as u32);
        out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
        out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
        out.push(TABLE[((n >> 6) & 0x3f) as usize] as char);
        out.push(TABLE[(n & 0x3f) as usize] as char);
    }
    let rem = chunks.remainder();
    match rem.len() {
        1 => {
            let n = (rem[0] as u32) << 16;
            out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
            out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
            out.push('=');
            out.push('=');
        }
        2 => {
            let n = ((rem[0] as u32) << 16) | ((rem[1] as u32) << 8);
            out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
            out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
            out.push(TABLE[((n >> 6) & 0x3f) as usize] as char);
            out.push('=');
        }
        _ => {}
    }
    out
}

/// Tessellate `model` into a compact indexed WebGL mesh + sharp CAD crease edges, optionally
/// transformed by `transform` (`p' = R*p + t`) into Op 1 machining datum coordinates.
pub fn build_cad_mesh(
    model: &MfgPartModel,
    mesh_deflection_mm: Option<f64>,
    transform: Option<[[f64; 4]; 3]>,
    frame: &str,
    coordinate_convention: &str,
) -> Result<CadMeshPayload> {
    let mesh = if let Some(defl) = mesh_deflection_mm.filter(|d| d.is_finite() && *d > 0.0) {
        let diag = model.mass_and_frame().local_aabb_mm.diagonal().max(1.0);
        let tol = MeshTolerance {
            chord: defl.clamp(0.005, 5.0),
            angle: Some(0.5),
        };
        let (plan, _stats) = solidcore_tess::plan(model.brep(), &tol, diag)
            .map_err(|e| StepToNcError::StepLoad(format!("mesh tessellation failed: {e}")))?;
        let (evaluated, _refused) = plan.evaluate();
        evaluated
    } else {
        let (evaluated, _refused) = model.tess_bvh().display_plan().evaluate();
        evaluated
    };

    if mesh.positions.is_empty() || mesh.triangles.is_empty() {
        return Err(StepToNcError::StepLoad(
            "tessellation produced an empty triangle mesh".to_string(),
        ));
    }

    let flip_winding = transform.as_ref().is_some_and(|m| det3(m) < 0.0);
    let vertex_count = mesh.positions.len();
    let mut positions_f64: Vec<[f64; 3]> = Vec::with_capacity(vertex_count);
    let mut pos_bytes: Vec<u8> = Vec::with_capacity(vertex_count * 12);
    let mut norm_bytes: Vec<u8> = Vec::with_capacity(vertex_count * 12);

    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];

    for (i, p_raw) in mesh.positions.iter().enumerate() {
        let p = match transform.as_ref() {
            Some(rows) => transform_point(rows, [p_raw.x, p_raw.y, p_raw.z]),
            None => [p_raw.x, p_raw.y, p_raw.z],
        };
        for axis in 0..3 {
            if p[axis].is_finite() {
                bmin[axis] = bmin[axis].min(p[axis]);
                bmax[axis] = bmax[axis].max(p[axis]);
            }
        }
        positions_f64.push(p);
        pos_bytes.extend_from_slice(&(p[0] as f32).to_le_bytes());
        pos_bytes.extend_from_slice(&(p[1] as f32).to_le_bytes());
        pos_bytes.extend_from_slice(&(p[2] as f32).to_le_bytes());

        let n_raw = mesh
            .normals
            .get(i)
            .map(|n| [n.x, n.y, n.z])
            .unwrap_or([0.0, 0.0, 1.0]);
        let n = match transform.as_ref() {
            Some(rows) => transform_normal(rows, n_raw),
            None => normalize_or_up(n_raw),
        };
        norm_bytes.extend_from_slice(&(n[0] as f32).to_le_bytes());
        norm_bytes.extend_from_slice(&(n[1] as f32).to_le_bytes());
        norm_bytes.extend_from_slice(&(n[2] as f32).to_le_bytes());
    }

    let mut valid_tris: Vec<[u32; 3]> = Vec::with_capacity(mesh.triangles.len());
    let mut idx_bytes: Vec<u8> = Vec::with_capacity(mesh.triangles.len() * 12);
    for &[a, b, c] in &mesh.triangles {
        if (a as usize) >= vertex_count
            || (b as usize) >= vertex_count
            || (c as usize) >= vertex_count
            || a == b
            || b == c
            || c == a
        {
            continue;
        }
        let tri = if flip_winding { [a, c, b] } else { [a, b, c] };
        valid_tris.push(tri);
        idx_bytes.extend_from_slice(&tri[0].to_le_bytes());
        idx_bytes.extend_from_slice(&tri[1].to_le_bytes());
        idx_bytes.extend_from_slice(&tri[2].to_le_bytes());
    }

    // Extract sharp dihedral crease edges (> 25 deg) + open boundary edges across quantized
    // positions so split-vertex B-Rep faces still pair cleanly while smooth cylinder seams vanish.
    type EdgeKey = ([i64; 3], [i64; 3]);
    struct EdgeEntry {
        a: [f64; 3],
        b: [f64; 3],
        n0: [f64; 3],
        count: u8,
        sharp: bool,
    }
    let mut edge_map: HashMap<EdgeKey, EdgeEntry> = HashMap::with_capacity(valid_tris.len() * 2);
    for &[ia, ib, ic] in &valid_tris {
        let pa = positions_f64[ia as usize];
        let pb = positions_f64[ib as usize];
        let pc = positions_f64[ic as usize];
        let Some(n) = tri_normal(pa, pb, pc) else {
            continue;
        };
        for (u, v) in [(pa, pb), (pb, pc), (pc, pa)] {
            let qu = quantize_pt(u);
            let qv = quantize_pt(v);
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
                    let dot = e.n0[0] * n[0] + e.n0[1] * n[1] + e.n0[2] * n[2];
                    if dot < CREASE_COS_THRESHOLD {
                        e.sharp = true;
                    }
                })
                .or_insert(EdgeEntry {
                    a: a_pt,
                    b: b_pt,
                    n0: n,
                    count: 1,
                    sharp: false,
                });
        }
    }

    let mut edge_bytes: Vec<u8> = Vec::new();
    let mut edge_segment_count = 0usize;
    for entry in edge_map.values() {
        if entry.sharp || entry.count == 1 {
            edge_segment_count += 1;
            edge_bytes.extend_from_slice(&(entry.a[0] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(entry.a[1] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(entry.a[2] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(entry.b[0] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(entry.b[1] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(entry.b[2] as f32).to_le_bytes());
        }
    }

    let bbox_mm = CadMeshBbox {
        min: [round4(bmin[0]), round4(bmin[1]), round4(bmin[2])],
        max: [round4(bmax[0]), round4(bmax[1]), round4(bmax[2])],
    };
    let dimensions_mm = CadMeshDimensions {
        x: round4((bmax[0] - bmin[0]).max(0.0)),
        y: round4((bmax[1] - bmin[1]).max(0.0)),
        z: round4((bmax[2] - bmin[2]).max(0.0)),
    };

    Ok(CadMeshPayload {
        format: "indexed_f32_le_b64".to_string(),
        positions_f32_b64: base64_encode(&pos_bytes),
        normals_f32_b64: base64_encode(&norm_bytes),
        indices_u32_b64: base64_encode(&idx_bytes),
        edges_f32_b64: if edge_segment_count > 0 {
            Some(base64_encode(&edge_bytes))
        } else {
            None
        },
        vertex_count,
        triangle_count: valid_tris.len(),
        edge_segment_count,
        bbox_mm,
        dimensions_mm,
        frame: frame.to_string(),
        units: "mm".to_string(),
        coordinate_convention: coordinate_convention.to_string(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_rfc4648_vectors() {
        assert_eq!(base64_encode(b""), "");
        assert_eq!(base64_encode(b"f"), "Zg==");
        assert_eq!(base64_encode(b"fo"), "Zm8=");
        assert_eq!(base64_encode(b"foo"), "Zm9v");
        assert_eq!(base64_encode(b"foob"), "Zm9vYg==");
        assert_eq!(base64_encode(b"fooba"), "Zm9vYmE=");
        assert_eq!(base64_encode(b"foobar"), "Zm9vYmFy");
    }
}
