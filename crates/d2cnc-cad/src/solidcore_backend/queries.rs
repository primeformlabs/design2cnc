use super::*;
use solidcore_ops::boolean::{boolean, BooleanOp};
use solidcore_ops::measure::{MembersClosest, PointClass};
use solidcore_ops::query::Query;
use solidcore_record::Vec3 as RecordVec;

fn distance(a: Vec3, b: Vec3) -> DistanceResult {
    let delta = sub(a, b);
    DistanceResult {
        distance_mm: dot(delta, delta).sqrt(),
        point_on_a: a,
        point_on_b: b,
        solution_count: 1,
    }
}

fn witness(c: MembersClosest) -> DistanceResult {
    DistanceResult {
        distance_mm: c.distance,
        ..distance(c.from, c.to)
    }
}

fn face_ids(record: &PartRecord) -> Vec<usize> {
    (0..record.brep.faces.len()).collect()
}

fn point_distance(part: &Part, point: Vec3) -> Result<DistanceResult> {
    let record = part.record()?;
    part.body()
        .closest_to_point(&record.order, &face_ids(record), &[], point)
        .map_err(geometry)?
        .map(|c| DistanceResult {
            distance_mm: c.distance,
            ..distance(c.to, c.from)
        })
        .ok_or_else(|| geometry("SolidCore found no point on the selected faces"))
}

impl SolidCoreDoc {
    pub(crate) fn min_distance(&self, a: &str, b: &str) -> Result<DistanceResult> {
        let (a, b) = (self.part(a)?, self.part(b)?);
        if std::ptr::eq(a, b) {
            let p = if let Some(vertex) = a.record()?.brep.vertices.first() {
                vertex.point
            } else {
                let mass = a.mass()?;
                mass.world
                    .as_ref()
                    .map(|p| p.centroid)
                    .or_else(|| {
                        mass.local.as_ref().map(|p| {
                            affine::apply_point(&transpose(a.metadata.transform), p.centroid)
                        })
                    })
                    .unwrap_or([0.0; 3])
            };
            return Ok(distance(p, p));
        }
        if a.assembly_bounds()?.intersects(&b.assembly_bounds()?, 0.0) {
            for (inner, outer) in [(a, b), (b, a)] {
                if !outer.metadata.closed_shells {
                    continue;
                }
                let points: Vec<_> = inner
                    .record()?
                    .brep
                    .vertices
                    .iter()
                    .map(|vertex| vertex.point)
                    .collect();
                // Prepare the classifier once for each group of points. A small group also
                // lets contacts exit early when many of the vertices lie inside the other part.
                for points in points.chunks(16) {
                    if let Ok(classes) = outer.body().classify_points(points) {
                        if let Some((&point, _)) = points.iter().zip(classes).find(|(_, class)| {
                            matches!(class, Ok(PointClass::Inside | PointClass::OnBoundary))
                        }) {
                            return Ok(distance(point, point));
                        }
                    }
                }
            }
        }
        // Solve against the trimmed faces and their boundaries first. The certified gap
        // solver is still available when the exact face extrema solver refuses a pair.
        let (first, second) = (a.record()?, b.record()?);
        let nearest = a.body().closest_faces(
            &first.order,
            &face_ids(first),
            b.body(),
            &second.order,
            &face_ids(second),
        );
        if let Ok(closest) = nearest {
            return Ok(witness(closest));
        }
        if let Ok(gap) = a.body().boundary_distance(b.body(), 1e-6) {
            if let Some([p, q]) = gap.witness {
                return Ok(distance(p, q));
            }
        }
        nearest.map(witness).map_err(geometry)
    }

    pub(crate) fn min_distance_faces(
        &self,
        a: &str,
        face_a: u32,
        b: &str,
        face_b: u32,
    ) -> Result<DistanceResult> {
        let (first, second) = (self.part(a)?, self.part(b)?);
        let (first_record, second_record) = (first.record()?, second.record()?);
        for (node, record, face_id) in [(a, first_record, face_a), (b, second_record, face_b)] {
            if face_id as usize >= record.brep.faces.len() {
                return Err(OcctError::FaceNotFound {
                    node_id: node.into(),
                    face_id,
                });
            }
        }
        first
            .body()
            .closest_faces(
                &first_record.order,
                &[face_a as usize],
                second.body(),
                &second_record.order,
                &[face_b as usize],
            )
            .map(witness)
            .map_err(geometry)
    }

    pub(crate) fn min_distance_to_point(
        &self,
        node: Option<&str>,
        point: Vec3,
    ) -> Result<DistanceResult> {
        let mut best: Option<DistanceResult> = None;
        for part in self.selection(node)? {
            if part.metadata.closed_shells
                && matches!(
                    part.body().classify_point(point),
                    Ok(PointClass::Inside | PointClass::OnBoundary)
                )
            {
                return Ok(distance(point, point));
            }
            let candidate = point_distance(part, point)?;
            if best.is_none_or(|b| candidate.distance_mm < b.distance_mm) {
                best = Some(candidate);
            }
        }
        best.ok_or(OcctError::NoSolid)
    }

    pub(crate) fn interference(&self, a: &str, b: &str) -> Result<InterferenceResult> {
        let (a, b) = (self.part(a)?, self.part(b)?);
        let empty = InterferenceResult {
            intersects: false,
            common_volume_mm3: 0.0,
            common_surface_area_mm2: 0.0,
            common_bbox_mm: None,
        };
        let a_bounds = a.assembly_bounds()?;
        if !a_bounds.intersects(&b.assembly_bounds()?, 1e-6) {
            return Ok(empty);
        }
        if std::ptr::eq(a, b) {
            let mass = a.mass()?;
            let volume = mass.volume();
            return Ok(InterferenceResult {
                intersects: volume > 1e-9 || mass.area > 1e-9,
                common_volume_mm3: volume,
                common_surface_area_mm2: mass.area,
                common_bbox_mm: Some(a_bounds),
            });
        }
        if matches!(a.body().interiors_disjoint(b.body()), Ok(Some(true))) {
            return Ok(empty);
        }
        let common = boolean(
            a.body().copy().map_err(geometry)?,
            b.body().copy().map_err(geometry)?,
            BooleanOp::Intersect,
        )
        .map_err(geometry)?;
        let Some(common) = common else {
            return Ok(empty);
        };
        let volume = common.volume(ACCURACY).map_err(geometry)?.abs();
        let area = common.area(ACCURACY).map_err(geometry)?.abs();
        if volume <= 1e-9 && area <= 1e-9 {
            return Ok(empty);
        }
        Ok(InterferenceResult {
            intersects: true,
            common_volume_mm3: volume,
            common_surface_area_mm2: area,
            common_bbox_mm: Some(bounds(&common)?),
        })
    }

    pub(crate) fn classify_point(
        &self,
        node: Option<&str>,
        point: Vec3,
        tolerance: f64,
    ) -> Result<PointClassification> {
        if point.iter().any(|x| !x.is_finite()) {
            return Err(geometry("point is not finite"));
        }
        let tolerance = if tolerance.is_finite() && tolerance > 0.0 {
            tolerance
        } else {
            1e-6
        };
        let mut state = PointClassification::Outside;
        for part in self.selection(node)? {
            let b = part.assembly_bounds()?;
            if (0..3).any(|i| point[i] < b.min[i] - tolerance || point[i] > b.max[i] + tolerance) {
                continue;
            }
            let near = point_distance(part, point)?.distance_mm <= tolerance;
            if near {
                state = PointClassification::OnBoundary;
            } else if part.metadata.closed_shells {
                match part.body().classify_point(point).map_err(geometry)? {
                    PointClass::Inside => return Ok(PointClassification::Inside),
                    PointClass::Outside => {}
                    PointClass::OnBoundary if state != PointClassification::OnBoundary => {
                        state = PointClassification::Unknown;
                    }
                    PointClass::OnBoundary => {}
                }
            }
        }
        Ok(state)
    }

    pub(crate) fn ray_intersect(
        &self,
        node: Option<&str>,
        origin: Vec3,
        direction: Vec3,
    ) -> Result<RayHit> {
        let direction =
            unit(direction).ok_or_else(|| geometry("ray direction is zero or not finite"))?;
        if origin.iter().any(|x| !x.is_finite()) {
            return Err(geometry("ray origin is not finite"));
        }
        let mut best = RayHit {
            hit: false,
            distance_mm: 0.0,
            point: [0.0; 3],
            normal: [0.0; 3],
            face_id: None,
            triangle_index: None,
        };
        let mut offset = 0;
        for part in self.selection(node)? {
            let record = part.record()?;
            let query = Query::new(&record.brep);
            let hit = match query.ray(
                RecordVec::from(origin),
                RecordVec::from(direction),
                1e-6,
                f64::INFINITY,
            ) {
                Ok(hits) => hits.first().map(|&(distance, face, point)| {
                    let normal = query
                        .face_uv(face, point, 1e-6)
                        .and_then(|uv| query.face_normal(face, uv))
                        .map_or([0.0; 3], Vec3::from);
                    (distance, face, point.into(), normal)
                }),
                Err(_) => {
                    let hit = part
                        .body()
                        .face_hit_by_ray(&record.order, origin, direction)
                        .map_err(geometry)?;
                    hit.map(|h| {
                        let normal = query.face_normal(h.face, h.uv).map_or([0.0; 3], Vec3::from);
                        (h.distance, h.face, h.point, normal)
                    })
                }
            };
            if let Some((distance, face, point, normal)) = hit {
                if distance >= -1e-7 && (!best.hit || distance < best.distance_mm) {
                    best = RayHit {
                        hit: true,
                        distance_mm: distance.max(0.0),
                        point,
                        normal,
                        face_id: Some(offset + face as u32),
                        triangle_index: None,
                    };
                }
            }
            offset += record.brep.faces.len() as u32;
        }
        Ok(best)
    }
}
