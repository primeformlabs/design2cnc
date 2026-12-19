//! Names for the open shapes of a milled part: slots, steps and flat chamfers.
//!
//! These rows are added to the feature register. The `cutout` rows stay as they are. The rule was
//! checked against the NX features of MachinePlan-10K.

use std::collections::{BTreeMap, BTreeSet};

use sc_py::{JsonMap, Value};

use crate::manufacturing::{
    _dot, _face_neighbors, _linear_tolerance, _outer_planar_faces, _subtract,
};
use crate::models::{FaceFeature, StepGeometry};

type Vec3 = (f64, f64, f64);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MilledShapeKind {
    /// A floor between two walls that face each other, open at one or both ends.
    Slot,
    /// A floor with a wall at one side, or at two sides of a corner.
    Step,
    /// A flat sloped face between two square faces.
    Chamfer,
}

#[derive(Debug, Clone)]
pub struct MilledShape {
    pub kind: MilledShapeKind,
    /// The floor of a slot or a step; the sloped face of a chamfer.
    pub face_id: i64,
    pub wall_face_ids: Vec<i64>,
    /// The distance between the facing walls of a slot, or the width of a chamfer.
    pub width: Option<f64>,
    /// The height of the highest wall above the floor of a slot or a step.
    pub depth: Option<f64>,
}

struct Planes<'a> {
    geometry: &'a StepGeometry,
    points: BTreeMap<i64, Vec<Vec3>>,
    tolerance: f64,
}

impl<'a> Planes<'a> {
    fn new(geometry: &'a StepGeometry) -> Self {
        let mut points = BTreeMap::new();
        for face in &geometry.face_features {
            if face.surface_type != "plane" || face.oriented_normal.is_none() {
                continue;
            }
            let mut ids: BTreeSet<i64> = BTreeSet::new();
            for edge in geometry.face_edges.get(&face.index).into_iter().flatten() {
                ids.extend(&geometry.edge_features[*edge as usize].vertex_ids);
            }
            let found: Vec<Vec3> = ids
                .iter()
                .filter_map(|id| geometry.vertex_points.get(id).copied())
                .collect();
            if !found.is_empty() {
                points.insert(face.index, found);
            }
        }
        Self {
            geometry,
            points,
            tolerance: _linear_tolerance(geometry),
        }
    }

    fn face(&self, id: i64) -> &FaceFeature {
        &self.geometry.face_features[id as usize]
    }

    fn out(&self, id: i64) -> Vec3 {
        self.face(id).oriented_normal.unwrap_or((0.0, 0.0, 0.0))
    }

    /// The signed height of the farthest corner of `other` above the plane of `id`.
    fn height(&self, id: i64, other: i64) -> f64 {
        let (origin, out) = (self.points[&id][0], self.out(id));
        self.points[&other]
            .iter()
            .map(|&point| _dot(_subtract(point, origin), out))
            .fold(0.0, |far: f64, h| if h.abs() > far.abs() { h } else { far })
    }

    fn facing_pair(&self, walls: &[i64]) -> Option<f64> {
        let mut width: Option<f64> = None;
        for (position, &first) in walls.iter().enumerate() {
            for &second in &walls[position + 1..] {
                if _dot(self.out(first), self.out(second)) > -1.0 + 1e-6 {
                    continue;
                }
                let gap = _dot(
                    _subtract(self.points[&second][0], self.points[&first][0]),
                    self.out(first),
                );
                if gap > self.tolerance {
                    width = Some(width.map_or(gap, |w| w.min(gap)));
                }
            }
        }
        width
    }

    fn wall_directions(&self, walls: &[i64]) -> usize {
        let mut found: Vec<Vec3> = Vec::new();
        for &wall in walls {
            let out = self.out(wall);
            if !found.iter().any(|&d| _dot(d, out) > 1.0 - 1e-6) {
                found.push(out);
            }
        }
        found.len()
    }
}

/// Slots, steps and flat chamfers. `pockets` are the pockets of `detect_manufacturing_features`.
pub fn milled_shapes(
    geometry: &StepGeometry,
    pockets: &[JsonMap<String, Value>],
) -> Vec<MilledShape> {
    let planes = Planes::new(geometry);
    let neighbors = _face_neighbors(geometry);
    let outer = _outer_planar_faces(geometry);
    let next_to = |id: i64| {
        neighbors
            .get(&id)
            .into_iter()
            .flatten()
            .copied()
            .filter(|other| planes.points.contains_key(other))
    };

    // The walls that stand on each inner plane: square to it, with an inside corner between them.
    let mut candidates: Vec<(i64, Vec<i64>, usize)> = Vec::new();
    for &id in planes.points.keys() {
        if outer.contains(&id) {
            continue;
        }
        let walls: Vec<i64> = next_to(id)
            .filter(|other| {
                !outer.contains(other)
                    && _dot(planes.out(id), planes.out(*other)).abs() < 1e-6
                    && planes.height(id, *other) > planes.tolerance
                    && planes.height(*other, id) > planes.tolerance
            })
            .collect();
        // Another wall of the same opening looks back at this face: a side of a window or of a slot,
        // not a floor that a cutter can reach from above.
        let faced = walls.iter().flat_map(|&wall| next_to(wall)).any(|other| {
            _dot(planes.out(id), planes.out(other)) < -1.0 + 1e-6
                && planes.height(id, other) > planes.tolerance
        });
        if !walls.is_empty() && !faced {
            let directions = planes.wall_directions(&walls);
            candidates.push((id, walls, directions));
        }
    }
    // A wall of a slot also has the floor as its "wall". The face with walls on the most sides is
    // the floor, then the largest one. A face is a floor or a wall of one shape only.
    candidates.sort_by(|a, b| {
        b.2.cmp(&a.2)
            .then(planes.face(b.0).area.total_cmp(&planes.face(a.0).area))
            .then(a.0.cmp(&b.0))
    });

    // The faces of a closed pocket have their name. The pocket rule also takes a wide step at the
    // side of a block (its floor runs out to an outer face): that one is open.
    let mut used: BTreeSet<i64> = BTreeSet::new();
    for pocket in pockets {
        let Some(floor) = pocket.get("floor_face_id").and_then(Value::as_i64) else {
            continue;
        };
        if next_to(floor).any(|other| outer.contains(&other)) {
            continue;
        }
        used.insert(floor);
        let walls = pocket.get("wall_face_ids").and_then(Value::as_array);
        used.extend(walls.into_iter().flatten().filter_map(Value::as_i64));
    }
    let mut shapes: Vec<MilledShape> = Vec::new();
    // Walls on all four sides: a closed pocket or the foot of a boss. Neither is open.
    for (id, walls, directions) in &candidates {
        if *directions >= 4 && !used.contains(id) {
            used.insert(*id);
            used.extend(walls);
        }
    }
    for kind in [MilledShapeKind::Slot, MilledShapeKind::Step] {
        for (id, walls, directions) in &candidates {
            if used.contains(id) {
                continue;
            }
            let width = planes.facing_pair(walls);
            let matches = match kind {
                MilledShapeKind::Slot => width.is_some(),
                _ => width.is_none() && *directions <= 2,
            };
            if !matches {
                continue;
            }
            let depth = walls
                .iter()
                .map(|&wall| planes.height(*id, wall))
                .fold(0.0, f64::max);
            used.insert(*id);
            used.extend(walls);
            shapes.push(MilledShape {
                kind,
                face_id: *id,
                wall_face_ids: walls.clone(),
                width,
                depth: Some(depth),
            });
        }
    }

    for &id in planes.points.keys() {
        let sides: Vec<i64> = next_to(id)
            .filter(|&other| {
                let cosine = _dot(planes.out(id), planes.out(other));
                cosine > 0.2 && cosine < 0.98 && planes.height(id, other) < planes.tolerance
            })
            .collect();
        let pair = sides.iter().enumerate().find_map(|(position, &first)| {
            sides[position + 1..].iter().copied().find_map(|second| {
                let (c1, c2) = (
                    _dot(planes.out(id), planes.out(first)),
                    _dot(planes.out(id), planes.out(second)),
                );
                let square = _dot(planes.out(first), planes.out(second)).abs() < 1e-6
                    && c1 * c1 + c2 * c2 > 1.0 - 1e-4;
                // All sides of an octagonal bar are alike: those are no chamfers.
                let small = planes.face(id).area
                    < 0.9 * planes.face(first).area.max(planes.face(second).area);
                (square && small).then_some((first, second))
            })
        });
        if let Some((first, second)) = pair {
            // Across the slope, square to the edge that the two sides would have made.
            let (n1, n2) = (planes.out(first), planes.out(second));
            let (c1, c2) = (_dot(planes.out(id), n1), _dot(planes.out(id), n2));
            let across = (
                n1.0 * c2 - n2.0 * c1,
                n1.1 * c2 - n2.1 * c1,
                n1.2 * c2 - n2.2 * c1,
            );
            let reach: Vec<f64> = planes.points[&id]
                .iter()
                .map(|&p| _dot(p, across))
                .collect();
            let low = reach.iter().copied().fold(f64::INFINITY, f64::min);
            let high = reach.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            shapes.push(MilledShape {
                kind: MilledShapeKind::Chamfer,
                face_id: id,
                wall_face_ids: vec![first, second],
                width: Some(high - low),
                depth: None,
            });
        }
    }
    shapes
}
