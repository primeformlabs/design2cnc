use super::*;
use solidcore::eval::SurfaceEval;
use solidcore::mass::integrator::properties::{face_area, region_material};
use solidcore::query::api_queries::{face_bounding_box, face_normal_at_edge};
use solidcore::topology::{face::p2, Brep as KernelBrep, FaceId, FaceuseId};
use solidcore_ops::query::Query;
use solidcore_record::brep::{Curve, Face, Frame, Loop, Shell, Surface};
use std::collections::BTreeSet;

#[derive(Default)]
struct SurfaceData {
    frame: Option<Frame>,
    origin: Option<Vec3>,
    radius: Option<f64>,
    minor_radius: Option<f64>,
    semi_angle: Option<f64>,
}

fn surface_data(surface: &Surface) -> (SurfaceType, SurfaceData) {
    use Surface::*;
    let mut data = SurfaceData::default();
    let kind = match surface {
        Plane {
            origin,
            u_axis,
            v_axis,
        } => {
            data.frame = Some(Frame {
                origin: *origin,
                x_axis: *u_axis,
                y_axis: *v_axis,
            });
            SurfaceType::Plane
        }
        PlaneThrough {
            origin,
            u_point,
            v_point,
        } => {
            data.frame = Some(Frame {
                origin: *origin,
                x_axis: sub(*u_point, *origin),
                y_axis: sub(*v_point, *origin),
            });
            SurfaceType::Plane
        }
        Cylinder { frame, radius } | Sphere { frame, radius } => {
            data.frame = Some(frame.clone());
            data.radius = Some(*radius);
            if matches!(surface, Cylinder { .. }) {
                SurfaceType::Cylinder
            } else {
                SurfaceType::Sphere
            }
        }
        Cone {
            frame,
            radius_at_origin,
            half_angle,
        } => {
            data.frame = Some(frame.clone());
            data.radius = Some(*radius_at_origin);
            data.semi_angle = Some(*half_angle);
            SurfaceType::Cone
        }
        Torus {
            frame,
            major_radius,
            minor_radius,
            ..
        } => {
            data.frame = Some(frame.clone());
            data.radius = Some(*major_radius);
            data.minor_radius = Some(*minor_radius);
            SurfaceType::Torus
        }
        BallPatch { center, radius } => {
            data.origin = Some(*center);
            data.radius = Some(*radius);
            SurfaceType::Sphere
        }
        Spline { .. } | RationalSpline { .. } => SurfaceType::BSpline,
        PlacedRevolution {
            origin,
            axis,
            matrix,
            ..
        } => {
            let endpoint = affine::apply_point(matrix, from_fn(|i| origin[i] + axis[i]));
            let origin = affine::apply_point(matrix, *origin);
            if let Some(z) = unit(sub(endpoint, origin)) {
                let reference = if z[0].abs() < 0.9 {
                    [1.0, 0.0, 0.0]
                } else {
                    [0.0, 1.0, 0.0]
                };
                if let Some(x) = unit(cross(reference, z)) {
                    data.frame = Some(Frame {
                        origin,
                        x_axis: x,
                        y_axis: cross(z, x),
                    });
                }
            }
            SurfaceType::SurfaceOfRevolution
        }
        Blend { .. } | Sweep { .. } => SurfaceType::Other,
    };
    (kind, data)
}

fn evaluator(face: &Face) -> Result<SurfaceEval> {
    let surface = solidcore_convert::surface(face.parameters()).map_err(geometry)?;
    SurfaceEval::new(&surface).map_err(geometry)
}

fn uv_sample(eval: &SurfaceEval, [u, v]: [f64; 2], forward: bool) -> Option<UvSample> {
    let (point, du, dv) = eval.derivs(u, v)?;
    let mut normal = unit(cross(array(du), array(dv)))?;
    if !forward {
        normal = normal.map(|x| -x);
    }
    let (duu, duv, dvv) = eval.second(u, v)?;
    let (e, f, g) = (du.dot(du), du.dot(dv), dv.dot(dv));
    let denom = e * g - f * f;
    if denom <= 0.0 {
        return None;
    }
    // D2O uses negative curvature for concave surfaces and positive for convex surfaces.
    let (l, m, n) = (
        -dot(normal, array(duu)),
        -dot(normal, array(duv)),
        -dot(normal, array(dvv)),
    );
    let mean = (l * g - 2.0 * m * f + n * e) / (2.0 * denom);
    let gaussian = (l * n - m * m) / denom;
    let span = (mean * mean - gaussian).max(0.0).sqrt();
    let (min_curvature, max_curvature) = (mean - span, mean + span);
    if !min_curvature.is_finite() || !max_curvature.is_finite() {
        return None;
    }
    Some(UvSample {
        u,
        v,
        point: array(point),
        normal,
        min_curvature,
        max_curvature,
    })
}

fn wrap_near(angle: f64, reference: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    reference + (angle - reference + PI).rem_euclid(TAU) - PI
}

fn azimuth(point: Vec3, frame: &Frame) -> f64 {
    let radial = sub(point, frame.origin);
    dot(radial, frame.y_axis).atan2(dot(radial, frame.x_axis))
}

/// The record may use rational quarter-turn parameters. D2O needs radians in the reported frame.
fn angular_bounds(eval: &SurfaceEval, u: [f64; 2], v: [f64; 2], frame: &Frame) -> Option<[f64; 2]> {
    let v = (v[0] + v[1]) * 0.5;
    let angle = |u| eval.point([u, v]).map(|p| azimuth(array(p), frame));
    let first = angle(u[0])?;
    let mut last = first;
    for i in 1..=8 {
        last = wrap_near(angle(u[0] + (u[1] - u[0]) * i as f64 / 8.0)?, last);
    }
    Some([first, last])
}

fn face_orientations(brep: &Brep) -> Vec<bool> {
    let mut forward = vec![true; brep.faces.len()];
    for shell in &brep.shells {
        if let Shell::Faces { faces, .. } = shell {
            for f in faces {
                forward[f.face as usize] = f.forward;
            }
        }
    }
    forward
}

fn outward_face_use(body: &KernelBrep, face: FaceId) -> Option<FaceuseId> {
    let (Some(x), Some(y)) = p2::faceuses(body, face).ok()? else {
        return None;
    };
    let [on_x, on_y] = p2::face_side_regions(body, face).ok()?;
    let material = |region: Option<solidcore::topology::RegionId>| {
        region.map(|id| region_material(body, id)).transpose().ok()
    };
    // Match Body::face_normal_at_edge: use the void side, or the front of a sheet.
    match (
        material(on_x)?.unwrap_or(false),
        material(on_y)?.unwrap_or(false),
    ) {
        (false, _) => Some(x),
        (true, false) => Some(y),
        (true, true) => None,
    }
}

impl SolidCoreDoc {
    pub(crate) fn extract_brep_topology(&self, node: Option<&str>) -> Result<BrepTopology> {
        let parts = self.selection(node)?;
        let bbox = self.bounding_box(node)?;
        let per_part: Vec<&PartTopologyCache> = parallel_map(parts, Part::cached_topology)
            .into_iter()
            .collect::<Result<_>>()?;
        let total_faces: usize = per_part.iter().map(|p| p.faces.len()).sum();
        let total_edges: usize = per_part.iter().map(|p| p.edges.len()).sum();
        let mut faces = Vec::with_capacity(total_faces);
        let mut edges = Vec::with_capacity(total_edges);
        for part_topo in per_part {
            let face_offset = faces.len() as u32;
            let edge_offset = edges.len() as u32;
            if face_offset == 0 && edge_offset == 0 {
                faces.extend(part_topo.faces.iter().cloned());
                edges.extend(part_topo.edges.iter().cloned());
            } else {
                for f in &part_topo.faces {
                    let mut face = f.clone();
                    face.id += face_offset;
                    for adj in &mut face.adjacent_face_ids {
                        *adj += face_offset;
                    }
                    for eid in &mut face.edge_ids {
                        *eid += edge_offset;
                    }
                    faces.push(face);
                }
                for e in &part_topo.edges {
                    let mut edge = e.clone();
                    edge.id += edge_offset;
                    for fid in &mut edge.adjacent_face_ids {
                        *fid += face_offset;
                    }
                    edges.push(edge);
                }
            }
        }
        let hole_candidates = holes(&faces, bbox);
        let mut volume_mm3 = 0.0;
        let mut surface_area_mm2 = 0.0;
        for part in parts {
            let mass = part.mass()?;
            volume_mm3 += mass.volume();
            surface_area_mm2 += mass.area;
        }
        Ok(BrepTopology {
            node_id: if let [part] = parts {
                Some(part.metadata.node_id.clone())
            } else {
                None
            },
            bounding_box_mm: bbox,
            volume_mm3,
            surface_area_mm2,
            faces,
            edges,
            hole_candidates,
        })
    }
}

impl Part {
    fn cached_topology(&self) -> Result<&PartTopologyCache> {
        self.topology_cache
            .get_or_init(|| self.compute_topology().map_err(|e| e.to_string()))
            .as_ref()
            .map_err(geometry)
    }

    fn compute_topology(&self) -> Result<PartTopologyCache> {
        let kernel = solidcore::Kernel::default();
        let record = self.record()?;
        let orientations = face_orientations(&record.brep);
        let adjacent = self.body().adjacency(&record.order).map_err(geometry)?;
        let edge_faces = adjacent.edge_faces;
        let query = Query::new(&record.brep);
        // Area and normal queries can prepare UV trims. Reuse one mutable copy
        // for both so per-edge normals do not start a transaction on the whole body.
        let (measure, measure_order) = self
            .body()
            .copy_with_order(&record.order)
            .map_err(geometry)?;
        let mut measure = measure.kernel();
        let mut faces = Vec::with_capacity(record.brep.faces.len());
        for (i, f) in record.brep.faces.iter().enumerate() {
            let area = face_area(&kernel, &mut measure, measure_order.faces[i], ACCURACY)
                .map_err(geometry)?
                .abs();
            if !area.is_finite() {
                return Err(geometry(format!("non-finite area on face {i}")));
            }
            let mut face = self.face(&kernel, record, i, f, orientations[i], area)?;
            let edge_ids = &adjacent.face_edges[i];
            let neighbours: BTreeSet<_> = edge_ids
                .iter()
                .flat_map(|&edge| edge_faces[edge].iter().copied())
                .filter(|&id| id != i)
                .collect();
            face.adjacent_face_ids = neighbours.into_iter().map(|id| id as u32).collect();
            face.edge_ids = edge_ids.iter().map(|&id| id as u32).collect();
            faces.push(face);
        }
        let face_uses: Vec<_> = measure_order
            .faces
            .iter()
            .map(|&id| outward_face_use(&measure, id))
            .collect();
        let mut edges = Vec::with_capacity(edge_faces.len());
        for (i, adjacent) in edge_faces.into_iter().enumerate() {
            let normal = |face: usize| {
                let id = measure_order.faces[face];
                let use_id = face_uses[face]?;
                face_normal_at_edge(&kernel, &mut measure, measure_order.edges[i], id, use_id)
                    .ok()
                    .map(|frame| array(frame.normal.value))
            };
            let mut edge = self.edge(record, &query, i, &adjacent, &orientations, normal)?;
            edge.adjacent_face_ids = adjacent.into_iter().map(|id| id as u32).collect();
            edges.push(edge);
        }
        Ok(PartTopologyCache { faces, edges })
    }
    fn face(
        &self,
        kernel: &solidcore::Kernel,
        record: &PartRecord,
        id: usize,
        face: &Face,
        forward: bool,
        area: f64,
    ) -> Result<BrepFace> {
        let (surface_type, data) = surface_data(&face.surface);
        let bbox = {
            let body = self.body().kernel();
            let b =
                face_bounding_box(kernel, &body, record.order.faces[id], true).map_err(geometry)?;
            BoundingBox::new(array(b.min()), array(b.max()))
        };
        let eval = evaluator(face)?;
        let [u, v] = face.domain;
        let mid = uv_sample(&eval, [(u[0] + u[1]) * 0.5, (v[0] + v[1]) * 0.5], forward);
        let fractions: &[f64] = if surface_type == SurfaceType::Plane {
            &[0.5]
        } else {
            &[0.15, 0.5, 0.85]
        };
        let mut uv_samples = Vec::new();
        for &s in fractions {
            for &t in fractions {
                if let Some(value) = uv_sample(
                    &eval,
                    [u[0] + (u[1] - u[0]) * s, v[0] + (v[1] - v[0]) * t],
                    forward,
                ) {
                    uv_samples.push(value);
                }
            }
        }
        let sample = mid.or_else(|| uv_samples.first().copied());
        let origin = data.frame.as_ref().map(|f| f.origin).or(data.origin);
        let axis = data
            .frame
            .as_ref()
            .and_then(|f| unit(cross(f.x_axis, f.y_axis)));
        let alignment = origin.zip(sample).and_then(|(o, sample)| {
            let radial = sub(sample.point, o);
            let radial = if surface_type == SurfaceType::Sphere {
                radial
            } else {
                let axis = axis?;
                sub(radial, axis.map(|x| x * dot(radial, axis)))
            };
            unit(radial).map(|r| dot(sample.normal, r))
        });
        let material_side = match (surface_type, alignment) {
            (SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere, Some(x))
                if x <= -0.5 =>
            {
                MaterialSide::Internal
            }
            (SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere, Some(x))
                if x >= 0.5 =>
            {
                MaterialSide::External
            }
            _ => MaterialSide::Unverified,
        };
        let mut u_bounds = u;
        let mut v_bounds = v;
        let mut angular_span_deg = None;
        if let Some((frame, z)) = data.frame.as_ref().zip(axis) {
            if matches!(
                surface_type,
                SurfaceType::Cylinder
                    | SurfaceType::Cone
                    | SurfaceType::Sphere
                    | SurfaceType::Torus
            ) {
                if let Some(angles) = angular_bounds(&eval, u, v, frame) {
                    if matches!(surface_type, SurfaceType::Cylinder | SurfaceType::Cone) {
                        angular_span_deg =
                            Some((angles[1] - angles[0]).abs().to_degrees().min(360.0));
                    }
                    let umid = (u[0] + u[1]) * 0.5;
                    let meridian = |point| {
                        let radial = sub(point, frame.origin);
                        let height = dot(radial, z);
                        match surface_type {
                            SurfaceType::Cone => height / data.semi_angle.unwrap_or(0.0).cos(),
                            SurfaceType::Sphere => height
                                .atan2(dot(radial, frame.x_axis).hypot(dot(radial, frame.y_axis))),
                            SurfaceType::Torus => height.atan2(
                                dot(radial, frame.x_axis).hypot(dot(radial, frame.y_axis))
                                    - data.radius.unwrap_or(0.0),
                            ),
                            _ => height,
                        }
                    };
                    let mut new_v = v;
                    if surface_type == SurfaceType::Torus {
                        if let Some(first) = eval.point([umid, v[0]]) {
                            let start = meridian(array(first));
                            let mut last = start;
                            for i in 1..=8 {
                                if let Some(p) =
                                    eval.point([umid, v[0] + (v[1] - v[0]) * i as f64 / 8.0])
                                {
                                    last = wrap_near(meridian(array(p)), last);
                                }
                            }
                            new_v = [start, last];
                        }
                    } else if let (Some(lo), Some(hi)) =
                        (eval.point([umid, v[0]]), eval.point([umid, v[1]]))
                    {
                        new_v = [meridian(array(lo)), meridian(array(hi))];
                    }
                    for sample in &mut uv_samples {
                        let t = (sample.u - u[0]) / (u[1] - u[0]);
                        sample.u = wrap_near(
                            azimuth(sample.point, frame),
                            angles[0] + (angles[1] - angles[0]) * t,
                        );
                        let axial = meridian(sample.point);
                        sample.v = if surface_type == SurfaceType::Torus {
                            let t = (sample.v - v[0]) / (v[1] - v[0]);
                            wrap_near(axial, new_v[0] + (new_v[1] - new_v[0]) * t)
                        } else {
                            axial
                        };
                    }
                    u_bounds = [angles[0].min(angles[1]), angles[0].max(angles[1])];
                    v_bounds = [new_v[0].min(new_v[1]), new_v[0].max(new_v[1])];
                }
            }
        }
        let min_curvature = uv_samples.iter().map(|s| s.min_curvature).reduce(f64::min);
        let max_curvature = uv_samples.iter().map(|s| s.max_curvature).reduce(f64::max);
        let min_concave_radius_mm =
            if surface_type == SurfaceType::Cylinder && material_side == MaterialSide::Internal {
                data.radius
            } else {
                min_curvature.filter(|k| *k < -1e-9).map(|k| -1.0 / k)
            };
        let x_dir = data.frame.as_ref().and_then(|f| unit(f.x_axis));
        Ok(BrepFace {
            id: id as u32,
            surface_type: record
                .surface_types
                .get(id)
                .copied()
                .flatten()
                .unwrap_or(surface_type),
            orientation: if forward {
                FaceOrientation::Forward
            } else {
                FaceOrientation::Reversed
            },
            area_mm2: area,
            bounding_box_mm: bbox,
            origin,
            axis,
            x_dir,
            y_dir: axis.zip(x_dir).map(|(z, x)| cross(z, x)),
            outward_normal: sample.map(|s| s.normal),
            radius_mm: data.radius,
            minor_radius_mm: data.minor_radius,
            semi_angle_rad: data.semi_angle,
            u_bounds,
            v_bounds,
            angular_span_deg,
            material_side,
            min_curvature,
            max_curvature,
            min_concave_radius_mm,
            uv_samples,
            adjacent_face_ids: vec![],
            edge_ids: vec![],
            wire_count: face.loops.len(),
        })
    }

    fn edge(
        &self,
        record: &PartRecord,
        query: &Query<'_>,
        id: usize,
        adjacent: &[usize],
        orientations: &[bool],
        normal: impl FnMut(usize) -> Option<Vec3>,
    ) -> Result<BrepEdge> {
        let edge = &record.brep.edges[id];
        let [start, end] = edge
            .vertices
            .map(|i| record.brep.vertices[i as usize].point);
        let [lo, hi] = edge.interval;
        let (mid_point, tangent) = query
            .edge_at(id, (lo + hi) * 0.5)
            .map_or((from_fn(|i| (start[i] + end[i]) * 0.5), None), |(p, t)| {
                (p.into(), unit(t.into()))
            });
        let length_mm = self
            .body()
            .edge_length(&record.order, id, ACCURACY)
            .map_err(geometry)?
            .abs();
        let degenerated = length_mm <= 1e-12;
        let (curve_type, radius_mm, frame) = match &edge.curve {
            Curve::Line { .. } => (CurveType::Line, None, None),
            Curve::Circle { frame, radius } => (CurveType::Circle, Some(*radius), Some(frame)),
            Curve::Ellipse { frame, .. } => (CurveType::Ellipse, None, Some(frame)),
            Curve::Spline { .. } | Curve::RationalSpline { .. } => (CurveType::BSpline, None, None),
            _ => (CurveType::Other, None, None),
        };
        let (convexity, dihedral_angle_deg) = match (adjacent, tangent) {
            ([_], _) => (EdgeConvexity::Boundary, None),
            ([a, b, ..], Some(tangent)) if !degenerated => Self::edge_dihedral(
                &record.brep,
                id,
                [*a, *b],
                tangent,
                orientations[*a],
                normal,
            )
            .unwrap_or((EdgeConvexity::Unknown, None)),
            _ => (EdgeConvexity::Unknown, None),
        };
        let subdivisions = match curve_type {
            CurveType::Line => 1,
            CurveType::Circle | CurveType::Ellipse => 16,
            _ => 8,
        };
        let sample_points = (0..=subdivisions)
            .filter_map(|i| {
                query
                    .edge_at(id, lo + (hi - lo) * (i as f64 / subdivisions as f64))
                    .map(|(p, _)| p.into())
            })
            .collect();
        Ok(BrepEdge {
            id: id as u32,
            curve_type,
            length_mm,
            start_point: start,
            end_point: end,
            mid_point,
            closed: edge.vertices[0] == edge.vertices[1],
            degenerated,
            radius_mm,
            center: frame.map(|f| f.origin),
            axis: frame.and_then(|f| unit(cross(f.x_axis, f.y_axis))),
            convexity,
            dihedral_angle_deg,
            adjacent_face_ids: vec![],
            sample_points,
        })
    }

    fn edge_dihedral(
        brep: &Brep,
        edge: usize,
        [a, b]: [usize; 2],
        tangent: Vec3,
        face_forward: bool,
        mut normal: impl FnMut(usize) -> Option<Vec3>,
    ) -> Option<(EdgeConvexity, Option<f64>)> {
        let (n1, n2) = (normal(a)?, normal(b)?);
        let angle = dot(n1, n2).clamp(-1.0, 1.0).acos().to_degrees();
        let edge_forward = brep.faces[a]
            .loops
            .iter()
            .find_map(|boundary| match boundary {
                Loop::Edges { edges } => edges
                    .iter()
                    .find(|u| u.edge as usize == edge)
                    .map(|u| u.forward),
                Loop::Vertex { .. } => None,
            })?;
        let sign = dot(cross(n1, n2), tangent)
            * if face_forward == edge_forward {
                1.0
            } else {
                -1.0
            };
        let kind = if angle < 2.0 {
            EdgeConvexity::Smooth
        } else if sign > 0.0 {
            EdgeConvexity::Convex
        } else {
            EdgeConvexity::Concave
        };
        Some((kind, Some(angle)))
    }
}

fn projected_bounds(bounds: BoundingBox, axis: Vec3) -> [f64; 2] {
    let mut lo = 0.0;
    let mut hi = 0.0;
    for (i, &direction) in axis.iter().enumerate() {
        let a = bounds.min[i] * direction;
        let b = bounds.max[i] * direction;
        lo += a.min(b);
        hi += a.max(b);
    }
    [lo, hi]
}

fn holes(faces: &[BrepFace], bbox: BoundingBox) -> Vec<HoleCandidate> {
    let mut holes: Vec<HoleCandidate> = Vec::new();
    for f in faces {
        if f.surface_type != SurfaceType::Cylinder || f.material_side != MaterialSide::Internal {
            continue;
        }
        let (Some(origin), Some(axis), Some(radius), Some(span)) =
            (f.origin, f.axis, f.radius_mm, f.angular_span_deg)
        else {
            continue;
        };
        let matched = holes.iter_mut().find(|h| {
            let delta = sub(origin, h.axis_origin);
            let normal = cross(delta, h.axis_direction);
            (h.diameter_mm * 0.5 - radius).abs() <= 0.02
                && dot(axis, h.axis_direction).abs() >= 0.999
                && dot(normal, normal) <= 0.05 * 0.05
        });
        if let Some(hole) = matched {
            hole.face_ids.push(f.id);
            hole.bounding_box_mm = hole.bounding_box_mm.union(&f.bounding_box_mm);
            hole.angular_span_deg = (hole.angular_span_deg + span).min(360.0);
        } else {
            holes.push(HoleCandidate {
                face_ids: vec![f.id],
                axis_origin: origin,
                axis_direction: axis,
                diameter_mm: radius * 2.0,
                depth_mm: 0.0,
                angular_span_deg: span,
                is_full_cylinder: false,
                is_internal: true,
                is_through: false,
                bounding_box_mm: f.bounding_box_mm,
            });
        }
    }
    for hole in &mut holes {
        let span = projected_bounds(hole.bounding_box_mm, hole.axis_direction);
        let part = projected_bounds(bbox, hole.axis_direction);
        hole.depth_mm = span[1] - span[0];
        hole.is_full_cylinder = hole.angular_span_deg >= 355.0;
        hole.is_through = (span[0] - part[0]).abs() <= 0.15 && (span[1] - part[1]).abs() <= 0.15;
    }
    holes
}
