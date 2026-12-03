//! OCC contact evidence for the existing replay; meshes are display only.
//! Ported 1:1 from `lathe_cam/contact_evidence.py`.
//!
//! Per Decision D9 and Appendix B, the 39-line `_collect_triangles` OCCT helper
//! from `viewer/artifacts.py` is folded directly into this module, and `preview`
//! renders static contact PNG images via `tiny-skia`.

use std::path::Path;

use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepMesh::BRepMesh_IncrementalMesh;
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::GeomAbs_SurfaceType;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_Orientation};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopLoc::TopLoc_Location;
use sc_occ::TopoDS::{topods, TopoDS_Shape};
use sc_py::{py_ceil, JsonMap, ScError, ScResult, Value};
#[cfg(feature = "evidence-render")]
use tiny_skia::{
    Color, FillRule, LineCap, LineJoin, Paint, PathBuilder, Pixmap, Stroke, Transform,
};

use crate::intermediate::_bounds;
use crate::thread_sweep::_boolean;

/// Folded 1:1 from `viewer/artifacts.py::_collect_triangles` (Decision D9 / Appendix B).
fn _collect_triangles(shape: &TopoDS_Shape) -> ScResult<(Vec<[f32; 3]>, Vec<[i32; 3]>, Vec<i32>)> {
    let mut vertices: Vec<[f32; 3]> = Vec::new();
    let mut triangles: Vec<[i32; 3]> = Vec::new();
    let mut triangle_face_ids: Vec<i32> = Vec::new();
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_FACE)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut face_id: i32 = 0;
    while explorer.More() {
        let cur = explorer
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut location = TopLoc_Location::new();
        let triangulation = BRep_Tool::Triangulation(&face, &mut location)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if let Some(tri) = triangulation {
            let offset = vertices.len() as i32;
            let transform = location.Transformation();
            let nb_nodes = tri.NbNodes();
            for node_index in 1..=nb_nodes {
                let point = tri
                    .Node(node_index)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?
                    .Transformed(&transform);
                vertices.push([point.X() as f32, point.Y() as f32, point.Z() as f32]);
            }
            let reversed_face = face.Orientation() == TopAbs_Orientation::TopAbs_REVERSED;
            let nb_tris = tri.NbTriangles();
            for triangle_index in 1..=nb_tris {
                let (first, mut second, mut third) = tri
                    .Triangle(triangle_index)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                if reversed_face {
                    std::mem::swap(&mut second, &mut third);
                }
                triangles.push([offset + first - 1, offset + second - 1, offset + third - 1]);
                triangle_face_ids.push(face_id);
            }
        }
        face_id += 1;
        explorer.Next();
    }
    if vertices.is_empty() || triangles.is_empty() {
        return Err(ScError::ValueError(
            "STEP geometry produced no displayable triangles".to_string(),
        ));
    }
    Ok((vertices, triangles, triangle_face_ids))
}

// py: lathe_cam/contact_evidence.py::mesh @ 192e441c2c0f
pub fn mesh(shape: &TopoDS_Shape, deflection: f64) -> ScResult<JsonMap<String, Value>> {
    let mut mesher = BRepMesh_IncrementalMesh::new(shape, deflection, false, 0.3, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    mesher
        .Perform()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let (vertices, triangles, _face_ids) = _collect_triangles(shape)?;
    let verts_val: Vec<Value> = vertices
        .into_iter()
        .map(|[x, y, z]| {
            Value::Array(vec![
                Value::from(x as f64),
                Value::from(y as f64),
                Value::from(z as f64),
            ])
        })
        .collect();
    let tris_val: Vec<Value> = triangles
        .into_iter()
        .map(|[i, j, k]| {
            Value::Array(vec![
                Value::from(i as i64),
                Value::from(j as i64),
                Value::from(k as i64),
            ])
        })
        .collect();
    let mut out = JsonMap::new();
    out.insert("vertices".to_string(), Value::Array(verts_val));
    out.insert("triangles".to_string(), Value::Array(tris_val));
    Ok(out)
}

pub enum SceneMotion<'a> {
    Helical([f64; 3], [f64; 3]),
    Meridional(&'a [[f64; 2]]),
}

// py: lathe_cam/contact_evidence.py::scene @ 61f6e1d1290d
pub fn scene(
    shapes: &[(&str, &TopoDS_Shape, &str, f64)],
    motion: Option<SceneMotion<'_>>,
) -> ScResult<JsonMap<String, Value>> {
    let mut layers: Vec<Value> = Vec::with_capacity(shapes.len());
    for &(name, shape, color, opacity) in shapes {
        let mut layer = JsonMap::new();
        layer.insert("name".to_string(), Value::String(name.to_string()));
        layer.insert("color".to_string(), Value::String(color.to_string()));
        layer.insert("opacity".to_string(), Value::from(opacity));
        for (k, v) in mesh(shape, 0.12)? {
            layer.insert(k, v);
        }
        layers.push(Value::Object(layer));
    }
    let mut result = JsonMap::new();
    result.insert(
        "frame".to_string(),
        Value::String("Original STEP spindle frame: Z axial; X/Y radial, millimetres".to_string()),
    );
    result.insert(
        "scope".to_string(),
        Value::String(
            "Display tessellation only; interference measurements use OCC solids".to_string(),
        ),
    );
    result.insert("layers".to_string(), Value::Array(layers));
    if let Some(m) = motion {
        let points: Vec<Value> = match m {
            SceneMotion::Helical(a, b) => {
                let count = py_ceil((b[2] - a[2]).abs() / 3.0)?.max(2) as usize;
                let mut pts = Vec::with_capacity(count + 1);
                for i in 0..=count {
                    let frac = (i as f64) / (count as f64);
                    let z = a[0] + (b[0] - a[0]) * frac;
                    let r = a[1] + (b[1] - a[1]) * frac;
                    let theta = (a[2] + (b[2] - a[2]) * frac).to_radians();
                    pts.push(Value::Array(vec![
                        Value::from(r * theta.cos()),
                        Value::from(r * theta.sin()),
                        Value::from(z),
                    ]));
                }
                pts
            }
            SceneMotion::Meridional(pts_zr) => pts_zr
                .iter()
                .map(|&[z, r]| Value::Array(vec![Value::from(r), Value::from(0.0), Value::from(z)]))
                .collect(),
        };
        result.insert("motion_xyz_mm".to_string(), Value::Array(points));
    }
    Ok(result)
}

// py: lathe_cam/contact_evidence.py::figure @ e5c6b1f78165
pub fn figure(evidence: &JsonMap<String, Value>) -> ScResult<JsonMap<String, Value>> {
    // Plotly-compatible figure dictionary (`data` traces + `layout`).
    let mut data: Vec<Value> = Vec::new();
    let layers = evidence
        .get("layers")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("layers".to_string()))?;
    for layer_val in layers {
        let layer = layer_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("layer must be dict".to_string()))?;
        let v = layer
            .get("vertices")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("vertices".to_string()))?;
        let t = layer
            .get("triangles")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("triangles".to_string()))?;
        let mut xs = Vec::with_capacity(v.len());
        let mut ys = Vec::with_capacity(v.len());
        let mut zs = Vec::with_capacity(v.len());
        for p in v {
            if let Some(arr) = p.as_array() {
                xs.push(arr.first().cloned().unwrap_or(Value::from(0.0)));
                ys.push(arr.get(1).cloned().unwrap_or(Value::from(0.0)));
                zs.push(arr.get(2).cloned().unwrap_or(Value::from(0.0)));
            }
        }
        let mut is = Vec::with_capacity(t.len());
        let mut js = Vec::with_capacity(t.len());
        let mut ks = Vec::with_capacity(t.len());
        for tri in t {
            if let Some(arr) = tri.as_array() {
                is.push(arr.first().cloned().unwrap_or(Value::from(0)));
                js.push(arr.get(1).cloned().unwrap_or(Value::from(0)));
                ks.push(arr.get(2).cloned().unwrap_or(Value::from(0)));
            }
        }
        let mut trace = JsonMap::new();
        trace.insert("type".to_string(), Value::String("mesh3d".to_string()));
        trace.insert("x".to_string(), Value::Array(xs));
        trace.insert("y".to_string(), Value::Array(ys));
        trace.insert("z".to_string(), Value::Array(zs));
        trace.insert("i".to_string(), Value::Array(is));
        trace.insert("j".to_string(), Value::Array(js));
        trace.insert("k".to_string(), Value::Array(ks));
        trace.insert(
            "color".to_string(),
            layer.get("color").cloned().unwrap_or(Value::Null),
        );
        trace.insert(
            "opacity".to_string(),
            layer.get("opacity").cloned().unwrap_or(Value::Null),
        );
        trace.insert(
            "name".to_string(),
            layer.get("name").cloned().unwrap_or(Value::Null),
        );
        trace.insert("showlegend".to_string(), Value::Bool(true));
        data.push(Value::Object(trace));
    }
    if let Some(p) = evidence.get("motion_xyz_mm").and_then(Value::as_array) {
        if !p.is_empty() {
            let mut xs = Vec::with_capacity(p.len());
            let mut ys = Vec::with_capacity(p.len());
            let mut zs = Vec::with_capacity(p.len());
            for v in p {
                if let Some(arr) = v.as_array() {
                    xs.push(arr.first().cloned().unwrap_or(Value::from(0.0)));
                    ys.push(arr.get(1).cloned().unwrap_or(Value::from(0.0)));
                    zs.push(arr.get(2).cloned().unwrap_or(Value::from(0.0)));
                }
            }
            let mut line = JsonMap::new();
            line.insert("color".to_string(), Value::String("black".to_string()));
            line.insert("width".to_string(), Value::from(6_i64));
            let mut marker = JsonMap::new();
            marker.insert("size".to_string(), Value::from(2_i64));
            let mut trace = JsonMap::new();
            trace.insert("type".to_string(), Value::String("scatter3d".to_string()));
            trace.insert("x".to_string(), Value::Array(xs));
            trace.insert("y".to_string(), Value::Array(ys));
            trace.insert("z".to_string(), Value::Array(zs));
            trace.insert(
                "mode".to_string(),
                Value::String("lines+markers".to_string()),
            );
            trace.insert("line".to_string(), Value::Object(line));
            trace.insert("marker".to_string(), Value::Object(marker));
            trace.insert(
                "name".to_string(),
                Value::String("Failing tool-tip / nose-centre move".to_string()),
            );
            data.push(Value::Object(trace));
        }
    }
    let mut scene_cfg = JsonMap::new();
    scene_cfg.insert("aspectmode".to_string(), Value::String("data".to_string()));
    scene_cfg.insert(
        "xaxis_title".to_string(),
        Value::String("Radial X (mm)".to_string()),
    );
    scene_cfg.insert(
        "yaxis_title".to_string(),
        Value::String("Radial Y (mm)".to_string()),
    );
    scene_cfg.insert(
        "zaxis_title".to_string(),
        Value::String("Axial Z (mm)".to_string()),
    );
    let mut legend = JsonMap::new();
    legend.insert("orientation".to_string(), Value::String("h".to_string()));
    let mut margin = JsonMap::new();
    margin.insert("l".to_string(), Value::from(0_i64));
    margin.insert("r".to_string(), Value::from(0_i64));
    margin.insert("b".to_string(), Value::from(0_i64));
    margin.insert("t".to_string(), Value::from(20_i64));
    let mut layout = JsonMap::new();
    layout.insert("scene".to_string(), Value::Object(scene_cfg));
    layout.insert("height".to_string(), Value::from(560_i64));
    layout.insert("legend".to_string(), Value::Object(legend));
    layout.insert("margin".to_string(), Value::Object(margin));

    let mut fig = JsonMap::new();
    fig.insert("data".to_string(), Value::Array(data));
    fig.insert("layout".to_string(), Value::Object(layout));
    Ok(fig)
}

// py: lathe_cam/contact_evidence.py::affected_faces @ 738debaf5caf
pub fn affected_faces(
    original: &TopoDS_Shape,
    cutter: &TopoDS_Shape,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    // Original-import face IDs whose trimmed surface intersects the cutter.
    let cb = _bounds(cutter)?;
    let cb_arr = [cb.0, cb.1, cb.2, cb.3, cb.4, cb.5];
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut faces = TopExp_Explorer::new(original, TopAbs_FACE)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut index: i64 = 0;
    while faces.More() {
        let cur = faces
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let bb = _bounds(&face)?;
        let bb_arr = [bb.0, bb.1, bb.2, bb.3, bb.4, bb.5];
        let overlaps =
            (0..3).all(|k| bb_arr[k] <= cb_arr[k + 3] + 1e-7 && cb_arr[k] <= bb_arr[k + 3] + 1e-7);
        if overlaps {
            let hit = _boolean("common", &face, cutter)?;
            let mut props = GProp_GProps::new();
            brepgprop::SurfaceProperties(&hit, &mut props)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let mass = props.Mass();
            if mass > 1e-9 {
                let kind = BRepAdaptor_Surface::new(&face)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?
                    .GetType();
                let surface_type = match kind {
                    GeomAbs_SurfaceType::GeomAbs_Plane => "plane".to_string(),
                    GeomAbs_SurfaceType::GeomAbs_Cylinder => "cylinder".to_string(),
                    GeomAbs_SurfaceType::GeomAbs_BSplineSurface => "bspline".to_string(),
                    other => format!("{}", other as i32),
                };
                let mut row = JsonMap::new();
                row.insert("face_id".to_string(), Value::from(index));
                row.insert("surface_type".to_string(), Value::String(surface_type));
                row.insert("intersected_area_mm2".to_string(), Value::from(mass));
                row.insert(
                    "bounds_xyz_mm".to_string(),
                    Value::Array(bb_arr.iter().map(|&v| Value::from(v)).collect()),
                );
                rows.push(row);
            }
        }
        faces.Next();
        index += 1;
    }
    Ok(rows)
}

#[cfg(feature = "evidence-render")]
fn parse_named_color(name: &str, alpha: f32) -> Color {
    let (r, g, b) = match name.to_ascii_lowercase().as_str() {
        "lightgray" | "lightgrey" => (211, 211, 211),
        "steelblue" => (70, 130, 180),
        "slategray" | "slategrey" => (112, 128, 144),
        "purple" => (128, 0, 128),
        "orange" => (255, 165, 0),
        "red" => (255, 0, 0),
        "darkred" => (139, 0, 0),
        "black" => (0, 0, 0),
        _ => (128, 128, 128),
    };
    let a = (alpha.clamp(0.0, 1.0) * 255.0).round() as u8;
    Color::from_rgba8(r, g, b, a)
}

fn extract_vertices_f64(val: &Value) -> Vec<[f64; 3]> {
    let Some(arr) = val.as_array() else {
        return Vec::new();
    };
    arr.iter()
        .filter_map(|p| {
            let a = p.as_array()?;
            Some([
                a.first()?.as_f64()?,
                a.get(1)?.as_f64()?,
                a.get(2)?.as_f64()?,
            ])
        })
        .collect()
}

fn extract_triangles_usize(val: &Value) -> Vec<[usize; 3]> {
    let Some(arr) = val.as_array() else {
        return Vec::new();
    };
    arr.iter()
        .filter_map(|t| {
            let a = t.as_array()?;
            Some([
                a.first()?.as_u64()? as usize,
                a.get(1)?.as_u64()? as usize,
                a.get(2)?.as_u64()? as usize,
            ])
        })
        .collect()
}

// py: lathe_cam/contact_evidence.py::preview @ 99306e5ab1c8
#[cfg(not(feature = "evidence-render"))]
pub fn preview(_evidence: &JsonMap<String, Value>, _path: &Path, _title: &str) -> ScResult<()> {
    Ok(())
}

// py: lathe_cam/contact_evidence.py::preview @ 99306e5ab1c8
#[cfg(feature = "evidence-render")]
pub fn preview(evidence: &JsonMap<String, Value>, path: &Path, _title: &str) -> ScResult<()> {
    // Static contact detail for reports; verification still uses OCC solids.
    // Rendered natively via tiny-skia (11x8 in @ 130 dpi = 1430x1040 px).
    let width: u32 = 1430;
    let height: u32 = 1040;
    let mut pixmap = Pixmap::new(width, height)
        .ok_or_else(|| ScError::RuntimeError("failed to allocate preview pixmap".to_string()))?;
    pixmap.fill(Color::WHITE);

    let layers = evidence
        .get("layers")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("layers".to_string()))?;
    if layers.is_empty() {
        return Err(ScError::ValueError(
            "contact evidence has no layers".to_string(),
        ));
    }

    let focus_verts = layers
        .last()
        .and_then(Value::as_object)
        .and_then(|l| l.get("vertices"))
        .map(extract_vertices_f64)
        .unwrap_or_default();
    if focus_verts.is_empty() {
        return Err(ScError::ValueError(
            "contact evidence focus layer has no vertices".to_string(),
        ));
    }

    let mut min_v = [f64::INFINITY; 3];
    let mut max_v = [f64::NEG_INFINITY; 3];
    for p in &focus_verts {
        for k in 0..3 {
            min_v[k] = min_v[k].min(p[k]);
            max_v[k] = max_v[k].max(p[k]);
        }
    }
    let center = [
        (min_v[0] + max_v[0]) / 2.0,
        (min_v[1] + max_v[1]) / 2.0,
        (min_v[2] + max_v[2]) / 2.0,
    ];
    let ptp_max = (0..3).map(|k| max_v[k] - min_v[k]).fold(0.0_f64, f64::max);
    let half = (ptp_max * 0.65).max(1.5);

    // Orthographic 3D projection matching matplotlib elev=-25 deg, azim=-30 deg.
    let elev = (-25.0_f64).to_radians();
    let azim = (-30.0_f64).to_radians();
    let (ce, se) = (elev.cos(), elev.sin());
    let (ca, sa) = (azim.cos(), azim.sin());
    let right = [-sa, ca, 0.0];
    let up = [-se * ca, -se * sa, ce];
    let forward = [ce * ca, ce * sa, se];

    let scale = (width.min(height) as f64) * 0.38 / half;
    let cx = (width as f64) * 0.5;
    let cy = (height as f64) * 0.5;
    let project = |p: [f64; 3]| -> (f32, f32, f64) {
        let d = [p[0] - center[0], p[1] - center[1], p[2] - center[2]];
        let px = d[0] * right[0] + d[1] * right[1] + d[2] * right[2];
        let py = d[0] * up[0] + d[1] * up[1] + d[2] * up[2];
        let depth = d[0] * forward[0] + d[1] * forward[1] + d[2] * forward[2];
        ((cx + px * scale) as f32, (cy - py * scale) as f32, depth)
    };

    for layer_val in layers {
        let Some(layer) = layer_val.as_object() else {
            continue;
        };
        let verts = layer
            .get("vertices")
            .map(extract_vertices_f64)
            .unwrap_or_default();
        let tris = layer
            .get("triangles")
            .map(extract_triangles_usize)
            .unwrap_or_default();
        let color_name = layer
            .get("color")
            .and_then(Value::as_str)
            .unwrap_or("lightgray");
        let opacity = layer.get("opacity").and_then(Value::as_f64).unwrap_or(1.0) as f32;
        let fill_color = parse_named_color(color_name, opacity);
        let is_red = color_name.eq_ignore_ascii_case("red");

        let mut projected_tris: Vec<([(f32, f32); 3], f64)> = Vec::with_capacity(tris.len());
        for [i, j, k] in tris {
            if i < verts.len() && j < verts.len() && k < verts.len() {
                let p0 = project(verts[i]);
                let p1 = project(verts[j]);
                let p2 = project(verts[k]);
                let depth = (p0.2 + p1.2 + p2.2) / 3.0;
                projected_tris.push(([(p0.0, p0.1), (p1.0, p1.1), (p2.0, p2.1)], depth));
            }
        }
        projected_tris.sort_by(|a, b| a.1.total_cmp(&b.1));

        let mut fill_paint = Paint::default();
        fill_paint.set_color(fill_color);
        fill_paint.anti_alias = true;

        let mut edge_paint = Paint::default();
        edge_paint.set_color(parse_named_color("darkred", 1.0));
        edge_paint.anti_alias = true;
        let edge_stroke = Stroke {
            width: 0.5,
            ..Stroke::default()
        };

        for (pts, _) in projected_tris {
            let mut pb = PathBuilder::new();
            pb.move_to(pts[0].0, pts[0].1);
            pb.line_to(pts[1].0, pts[1].1);
            pb.line_to(pts[2].0, pts[2].1);
            pb.close();
            if let Some(tri_path) = pb.finish() {
                pixmap.fill_path(
                    &tri_path,
                    &fill_paint,
                    FillRule::Winding,
                    Transform::identity(),
                    None,
                );
                if is_red {
                    pixmap.stroke_path(
                        &tri_path,
                        &edge_paint,
                        &edge_stroke,
                        Transform::identity(),
                        None,
                    );
                }
            }
        }
    }

    if let Some(motion_val) = evidence.get("motion_xyz_mm") {
        let pts = extract_vertices_f64(motion_val);
        if pts.len() >= 2 {
            let mut pb = PathBuilder::new();
            let first = project(pts[0]);
            pb.move_to(first.0, first.1);
            for &p in &pts[1..] {
                let q = project(p);
                pb.line_to(q.0, q.1);
            }
            if let Some(line_path) = pb.finish() {
                let mut line_paint = Paint::default();
                line_paint.set_color(Color::BLACK);
                line_paint.anti_alias = true;
                let stroke = Stroke {
                    width: 2.5,
                    line_cap: LineCap::Round,
                    line_join: LineJoin::Round,
                    ..Stroke::default()
                };
                pixmap.stroke_path(
                    &line_path,
                    &line_paint,
                    &stroke,
                    Transform::identity(),
                    None,
                );
            }
        }
    }

    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        }
    }
    pixmap
        .save_png(path)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok(())
}
