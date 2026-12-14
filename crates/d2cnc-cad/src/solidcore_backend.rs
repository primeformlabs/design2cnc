//! SolidCore implementation of the D2O STEP geometry interface.

mod import;
mod queries;
mod topology;
mod trims;

use super::types::*;
use super::{OcctError, Result};
use solidcore::geom::matrix::Matrix as EigenMatrix;
use solidcore::mass::{
    enclosure::{volume_sign, VolumeSign},
    integrator::properties::no_unsure_region,
};
use solidcore::topology::brep::{
    mirror::transform_matrix,
    p2::{create_missing_uv_trim_curves, is_manifold_solid},
    validation::{check_brep, CheckLevel},
    SolidTest,
};
use solidcore::Kernel;
use solidcore_ops::affine;
use solidcore_ops::measure::MassPropertiesEstimate;
use solidcore_ops::{Body, Order};
use solidcore_record::brep::Brep;
use solidcore_step::write::product::{self, Colour, ExportBody, Header};
use solidcore_tess::{Mesh, MeshTolerance};
use std::{
    array::from_fn,
    sync::{
        atomic::{AtomicUsize, Ordering},
        Arc, OnceLock,
    },
    thread,
};

pub(crate) const VERSION: &str = "solidcore-1.0.1";
const ACCURACY: f64 = 1e-7;
type Matrix = [[f64; 4]; 4];
const IDENTITY: Matrix = solidcore::geom::step_matrix::IDENTITY;

pub struct SolidCoreDoc {
    tree: PartTreeNode,
    parts: Vec<Part>,
    warnings: Vec<String>,
    unit_scale_to_mm: f64,
    summary_cache: OnceLock<std::result::Result<StepReadResult, String>>,
    merged_brep_cache: OnceLock<std::result::Result<Arc<Brep>, String>>,
}

struct PartTopologyCache {
    faces: Vec<BrepFace>,
    edges: Vec<BrepEdge>,
}

struct Part {
    // Structural fields only. Measurements are added to the cached summary.
    metadata: SolidRecord,
    source: Arc<SourcePart>,
    placed: Option<(Body, Order)>,
    placed_brep: OnceLock<std::result::Result<PartRecord, String>>,
    warning_offset: (usize, usize),
    assembly_bounds: OnceLock<std::result::Result<BoundingBox, String>>,
    mass: OnceLock<PartMass>,
    summary: OnceLock<PartSummary>,
    default_mesh: OnceLock<std::result::Result<DisplayMesh, String>>,
    topology_cache: OnceLock<std::result::Result<PartTopologyCache, String>>,
}

struct SourcePart {
    item: u64,
    body: Body,
    record: PartRecord,
    solid_count: usize,
    original_bounds: OnceLock<std::result::Result<BoundingBox, String>>,
}

struct PartRecord {
    brep: Arc<Brep>,
    order: Order,
    surface_types: Vec<Option<SurfaceType>>,
}

struct PartMass {
    local: Option<MassPropertiesEstimate>,
    world: Option<MassPropertiesEstimate>,
    area: f64,
    warning: Option<String>,
}

impl PartMass {
    fn volume(&self) -> f64 {
        self.world
            .as_ref()
            .or(self.local.as_ref())
            .map_or(0.0, |p| p.volume.abs())
    }
}

struct PartSummary {
    record: SolidRecord,
    validity_warning: Option<String>,
}

struct SummaryMeasurements<'a> {
    part: &'a Part,
    check_body: Option<Body>,
    bounds_body: Option<Body>,
    validity: OnceLock<std::result::Result<(), String>>,
    original_bounds: OnceLock<Result<BoundingBox>>,
    assembly_bounds: OnceLock<Result<BoundingBox>>,
    mass: OnceLock<Result<&'a PartMass>>,
}

enum SummaryJob<'work, 'part> {
    Validate(&'work SummaryMeasurements<'part>),
    OriginalBounds(&'work SummaryMeasurements<'part>),
    AssemblyBounds(&'work SummaryMeasurements<'part>),
    Mass(&'work SummaryMeasurements<'part>),
}

impl SummaryJob<'_, '_> {
    fn run(&self) {
        match self {
            Self::Validate(work) => {
                work.validity.get_or_init(|| {
                    work.check_body
                        .as_ref()
                        .map_or(Ok(()), check_imported_solid)
                });
            }
            Self::OriginalBounds(work) => {
                work.original_bounds.get_or_init(|| {
                    let source = &work.part.source;
                    let body = work.bounds_body.as_ref().unwrap_or(&source.body);
                    source.original_bounds(body).map_err(geometry)
                });
            }
            Self::AssemblyBounds(work) => {
                work.assembly_bounds
                    .get_or_init(|| work.part.assembly_bounds());
            }
            Self::Mass(work) => {
                work.mass.get_or_init(|| work.part.mass());
            }
        }
    }
}

impl<'a> SummaryMeasurements<'a> {
    fn new(part: &'a Part) -> Result<Self> {
        let body = &part.source.body;
        let check_body = if part.metadata.closed_shells {
            // If trim preparation fails, validation and integration report their own errors.
            let _ = Kernel::default().with_sampled_trim_raise(|kernel| {
                create_missing_uv_trim_curves(kernel, &mut body.kernel())
            });
            Some(body.copy().map_err(geometry)?)
        } else {
            None
        };
        // Measure bounds on a copy so local mass can use the source body at the same time.
        let bounds_body = if part.source.original_bounds.get().is_none() {
            Some(body.copy().map_err(geometry)?)
        } else {
            None
        };
        Ok(Self {
            part,
            check_body,
            bounds_body,
            validity: OnceLock::new(),
            original_bounds: OnceLock::new(),
            assembly_bounds: OnceLock::new(),
            mass: OnceLock::new(),
        })
    }

    fn finish(self) -> Result<MeasuredPart<'a>> {
        let local = self
            .original_bounds
            .into_inner()
            .expect("original bounds job ran")?;
        let assembly = match self.assembly_bounds.into_inner() {
            Some(bounds) => bounds?,
            None => self.part.assembly_bounds()?,
        };
        let mass = self.mass.into_inner().expect("mass job ran")?;
        Ok(MeasuredPart {
            part: self.part,
            check_body: self.check_body,
            local,
            assembly,
            mass,
            validity: self.validity.into_inner().unwrap_or(Ok(())),
        })
    }
}

struct MeasuredPart<'a> {
    part: &'a Part,
    check_body: Option<Body>,
    local: BoundingBox,
    assembly: BoundingBox,
    mass: &'a PartMass,
    validity: std::result::Result<(), String>,
}

impl MeasuredPart<'_> {
    fn save_summary(&self) -> Result<()> {
        let validity = self.validity.clone().and_then(|()| {
            self.check_body.as_ref().map_or(Ok(()), |body| {
                check_orientation(body, self.mass.local.as_ref(), self.local)
            })
        });
        self.part
            .finish_summary(self.local, self.assembly, self.mass, validity.err())
    }
}

fn is_default_display_mesh_opts(opts: &TessellationOptions) -> bool {
    opts.linear_deflection_mm.is_none()
        && !opts.relative
        && opts.include_edges
        && opts.max_edge_points == 32
        && (opts.angular_deflection_rad <= 0.0 || (opts.angular_deflection_rad - 0.5).abs() < 1e-6)
}

fn geometry(error: impl std::fmt::Display) -> OcctError {
    OcctError::GeometryError(error.to_string())
}

fn bounds(body: &Body) -> Result<BoundingBox> {
    let (min, max) = body.bounds().map_err(geometry)?;
    Ok(BoundingBox::new(min, max))
}

fn parallel_map<'a, T: Sync, R: Send + Sync>(
    items: &'a [T],
    map: impl Fn(&'a T) -> R + Sync,
) -> Vec<R> {
    let workers = thread::available_parallelism()
        .map_or(1, usize::from)
        .min(8)
        .min(items.len());
    if workers <= 1 {
        return items.iter().map(map).collect();
    }
    let next = AtomicUsize::new(0);
    let results: Vec<_> = items.iter().map(|_| OnceLock::new()).collect();
    let work = || {
        // Geometry costs can differ greatly between adjacent assembly parts.
        loop {
            let index = next.fetch_add(1, Ordering::Relaxed);
            let Some(item) = items.get(index) else { break };
            results[index].get_or_init(|| map(item));
        }
    };
    thread::scope(|scope| {
        for _ in 0..workers {
            thread::Builder::new()
                .stack_size(8 << 20)
                .spawn_scoped(scope, &work)
                .expect("could not start SolidCore worker");
        }
    });
    results
        .into_iter()
        .map(|result| {
            result
                .into_inner()
                .expect("SolidCore worker missed an item")
        })
        .collect()
}

fn transpose(matrix: Matrix) -> Matrix {
    from_fn(|i| from_fn(|j| matrix[j][i]))
}

fn array(v: solidcore::Vec3) -> Vec3 {
    [v.x, v.y, v.z]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a.into_iter().zip(b).map(|(a, b)| a * b).sum()
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    from_fn(|i| a[i] - b[i])
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(a: Vec3) -> Option<Vec3> {
    let length = dot(a, a).sqrt();
    (length.is_finite() && length > 1e-15).then(|| a.map(|x| x / length))
}

fn eigen(tensor: [[f64; 3]; 3]) -> Result<(Vec3, [Vec3; 3])> {
    let (values, vectors) =
        EigenMatrix::from_row_major(3, 3, tensor.into_iter().flatten().collect())
            .and_then(|mut matrix| matrix.compute_3x3_eigen_vectors())
            .map_err(geometry)?;
    let mut order = [0, 1, 2];
    order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
    let axes = order.map(|i| {
        let v = array(vectors[i]);
        let largest = v.iter().max_by(|a, b| a.abs().total_cmp(&b.abs()));
        if largest.is_some_and(|x| *x < 0.0) {
            v.map(|x| -x)
        } else {
            v
        }
    });
    Ok((
        order.map(|i| values[i]),
        [axes[0], axes[1], cross(axes[0], axes[1])],
    ))
}

fn axis_matrix(axes: [Vec3; 3]) -> Matrix {
    from_fn(|i| {
        if i == 3 {
            IDENTITY[3]
        } else {
            [axes[i][0], axes[i][1], axes[i][2], 0.0]
        }
    })
}

fn bounds_in_frame(body: &Body, frame: Matrix) -> Result<BoundingBox> {
    let copy = body.copy().map_err(geometry)?;
    // This rotated import copy is only used to measure geometric extents.
    Kernel::default()
        .with_sampled_trim_raise(|kernel| {
            transform_matrix(kernel, &mut copy.kernel(), &transpose(frame), true)
        })
        .map_err(geometry)?;
    bounds(&copy)
}

fn check_imported_solid(body: &Body) -> std::result::Result<(), String> {
    fn check(brep: &mut solidcore::Brep) -> solidcore::Result<Option<SolidTest>> {
        if !is_manifold_solid(brep)? {
            return Ok(Some(SolidTest::NotManifold));
        }
        let result = Kernel::default()
            .with_sampled_trim_raise(|kernel| check_brep(kernel, brep, CheckLevel::Level0))?;
        if !result.pointers.is_passed() || result.assert_valid.is_none() {
            return Ok(Some(SolidTest::PointersInvalid));
        }
        if result.assert_valid != Some(true) {
            return Ok(Some(SolidTest::Invalid));
        }
        no_unsure_region(brep)?;
        Ok(None)
    }
    solid_test(check(&mut body.kernel()))
}

fn solid_test(test: solidcore::Result<Option<SolidTest>>) -> std::result::Result<(), String> {
    match test {
        Ok(None) => Ok(()),
        Ok(Some(test)) => Err(format!("the body is not a closed solid facing out: {test}")),
        Err(error) => Err(error.to_string()),
    }
}

fn check_orientation(
    body: &Body,
    properties: Option<&MassPropertiesEstimate>,
    bounds: BoundingBox,
) -> std::result::Result<(), String> {
    // Only take the signed estimate when it is well clear of zero. Use the
    // enclosure for thin solids or when integration did not give a result.
    let margin = 100.0 * ACCURACY * bounds.volume();
    if properties.is_some_and(|p| p.volume.is_finite() && p.volume > margin.max(0.0)) {
        return Ok(());
    }
    solid_test(Kernel::default().with_sampled_trim_raise(|kernel| {
        volume_sign(kernel, &mut body.kernel()).map(|sign| match sign {
            VolumeSign::Positive(_) => None,
            VolumeSign::Negative(_) => Some(SolidTest::VolumeNegative),
            VolumeSign::Undecided(_) => Some(SolidTest::VolumeUndecided),
        })
    }))
}

impl SolidCoreDoc {
    pub(crate) fn node_ids(&self) -> Vec<String> {
        self.tree.collect_part_ids()
    }

    pub(crate) fn read_summary(&self, header: &StepHeaderMetadata) -> Result<StepReadResult> {
        self.summary_cache
            .get_or_init(|| self.compute_summary(header).map_err(|e| e.to_string()))
            .clone()
            .map_err(OcctError::GeometryError)
    }

    fn compute_summary(&self, header: &StepHeaderMetadata) -> Result<StepReadResult> {
        let mut solids = Vec::with_capacity(self.parts.len());
        let mut measured_warnings = Vec::new();
        // All geometry jobs share the same worker limit, including jobs for a single part.
        let pending: Vec<_> = self
            .parts
            .iter()
            .filter(|part| part.summary.get().is_none())
            .collect();
        let work = parallel_map(&pending, |part| SummaryMeasurements::new(part))
            .into_iter()
            .collect::<Result<Vec<_>>>()?;
        let mut schedule: Vec<_> = work.iter().collect();
        // Start more complex parts first so they do not delay the rest of the summary.
        schedule.sort_by_key(|work| std::cmp::Reverse(work.part.metadata.face_count));
        let jobs: Vec<_> = schedule
            .into_iter()
            .flat_map(|part| {
                [
                    Some(SummaryJob::Mass(part)),
                    Some(SummaryJob::OriginalBounds(part)),
                    part.part
                        .translation()
                        .is_none()
                        .then_some(SummaryJob::AssemblyBounds(part)),
                    part.check_body
                        .is_some()
                        .then_some(SummaryJob::Validate(part)),
                ]
            })
            .flatten()
            .collect();
        parallel_map(&jobs, SummaryJob::run);
        let measured = work
            .into_iter()
            .map(SummaryMeasurements::finish)
            .collect::<Result<Vec<_>>>()?;
        parallel_map(&measured, MeasuredPart::save_summary)
            .into_iter()
            .collect::<Result<()>>()?;
        for part in &self.parts {
            let summary = part.summary.get().expect("all parts have a summary");
            solids.push(summary.record.clone());
            let warnings = [
                summary.validity_warning.as_ref(),
                part.mass()?.warning.as_ref(),
            ];
            if warnings.iter().any(|warning| warning.is_some()) {
                measured_warnings.push((part.warning_offset, warnings));
            }
        }
        // Measurements are lazy, but keep their diagnostics next to the import diagnostics.
        measured_warnings.sort_by_key(|(offset, _)| *offset);
        let mut warnings = self.warnings.clone();
        for ((offset, _), messages) in measured_warnings.into_iter().rev() {
            warnings.splice(offset..offset, messages.into_iter().flatten().cloned());
        }
        let total_solids = solids.iter().map(|solid| solid.solid_count).sum();
        Ok(StepReadResult {
            units: "mm".into(),
            declared_unit: header.declared_unit.clone(),
            unit_scale_to_mm: self.unit_scale_to_mm,
            header: header.clone(),
            tree: self.tree.clone(),
            part_ids: self.node_ids(),
            overall_bounding_box_mm: solids
                .iter()
                .map(|p| p.assembly_bounds_mm)
                .reduce(|a, b| a.union(&b)),
            total_volume_mm3: solids.iter().map(|p| p.volume_mm3).sum(),
            total_surface_area_mm2: solids.iter().map(|p| p.surface_area_mm2).sum(),
            total_face_count: solids.iter().map(|p| p.face_count).sum(),
            total_edge_count: solids.iter().map(|p| p.edge_count).sum(),
            total_vertex_count: solids.iter().map(|p| p.vertex_count).sum(),
            diagnostics: StepReadDiagnostics {
                reader_mode: "solidcore_step".into(),
                occt_version: Some(VERSION.into()),
                warnings,
                has_solids: total_solids > 0,
                total_meshes: solids.len(),
                total_solids,
            },
            solids,
        })
    }

    fn part(&self, node: &str) -> Result<&Part> {
        let part = if node == "__body__" {
            self.parts
                .iter()
                .find(|p| p.metadata.kind == MeshKind::Solid)
                .or_else(|| self.parts.first())
        } else if let Ok(index) = node.parse::<usize>() {
            self.parts.get(index)
        } else {
            self.parts.iter().find(|p| p.metadata.node_id == node)
        };
        part.ok_or_else(|| OcctError::NodeNotFound(node.into()))
    }

    fn selection(&self, node: Option<&str>) -> Result<&[Part]> {
        match node {
            None | Some("" | "__body__") => Ok(&self.parts),
            Some(node) => Ok(std::slice::from_ref(self.part(node)?)),
        }
    }

    pub(crate) fn node_brep(&self, node: Option<&str>) -> Result<(Brep, Matrix)> {
        let (arc, mat) = self.node_brep_arc(node)?;
        Ok(((*arc).clone(), mat))
    }

    /// Zero-copy accessor returning a shared `Arc<Brep>` for the selected node (or merged whole document)
    /// along with its row-major 4x4 placement matrix.
    pub fn node_brep_arc(&self, node: Option<&str>) -> Result<(Arc<Brep>, Matrix)> {
        let parts = self.selection(node)?;
        if let [part] = parts {
            return Ok((Arc::clone(&part.record()?.brep), part.metadata.transform));
        }
        let merged = self
            .merged_brep_cache
            .get_or_init(|| self.build_merged_brep(parts).map_err(|e| e.to_string()))
            .clone()
            .map_err(OcctError::GeometryError)?;
        Ok((merged, IDENTITY))
    }

    /// Compute the two-stage `SolidFingerprint` (`pricing_key`, `manufacturing_key`, etc.) for a node
    /// directly from the cached SolidCore document without re-parsing STEP.
    pub fn node_fingerprint(
        &self,
        header: &StepHeaderMetadata,
        node_id: &str,
    ) -> Result<crate::fingerprint::SolidFingerprint> {
        let target = self.part(node_id)?;
        let summary = self.read_summary(header)?;
        let solid = summary
            .solids
            .iter()
            .find(|s| s.node_id == target.metadata.node_id)
            .ok_or_else(|| OcctError::NodeNotFound(node_id.into()))?;
        let topo = self.extract_brep_topology(Some(&target.metadata.node_id))?;
        Ok(crate::fingerprint::fingerprint_solid(solid, Some(&topo)))
    }

    /// Compute two-stage assembly deduplication (`pricing_key` + `manufacturing_key`) across all
    /// parsed solids in this document without re-parsing STEP.
    pub fn assembly_deduplication(
        &self,
        header: &StepHeaderMetadata,
    ) -> Result<crate::fingerprint::AssemblyDeduplication> {
        let summary = self.read_summary(header)?;
        let mut topologies = std::collections::HashMap::with_capacity(summary.solids.len());
        for solid in &summary.solids {
            if let Ok(topo) = self.extract_brep_topology(Some(&solid.node_id)) {
                topologies.insert(solid.node_id.clone(), topo);
            }
        }
        Ok(crate::fingerprint::deduplicate_solids(
            &summary.solids,
            Some(&topologies),
        ))
    }

    fn build_merged_brep(&self, parts: &[Part]) -> Result<Arc<Brep>> {
        // Merge index spaces, keeping coincident assembly parts separate.
        use solidcore_record::brep::{Loop, Shell};
        let mut whole = (*parts[0].record()?.brep).clone();
        for part in &parts[1..] {
            let mut b = (*part.record()?.brep).clone();
            let (shell, face, edge, vertex) = (
                whole.shells.len() as u32,
                whole.faces.len() as u32,
                whole.edges.len() as u32,
                whole.vertices.len() as u32,
            );
            whole.tolerance = whole.tolerance.max(b.tolerance);
            for (i, mut region) in b.regions.drain(..).enumerate() {
                for id in &mut region.shells {
                    *id += shell;
                }
                if i == 0 {
                    whole.regions[0].shells.extend(region.shells);
                } else {
                    whole.regions.push(region);
                }
            }
            for member in &mut b.shells {
                match member {
                    Shell::Faces { faces, wires } => {
                        for f in faces {
                            f.face += face;
                        }
                        for id in wires {
                            *id += edge;
                        }
                    }
                    Shell::Wire { edges } => {
                        for id in edges {
                            *id += edge;
                        }
                    }
                    Shell::Vertex { vertex: id } => *id += vertex,
                }
            }
            for f in &mut b.faces {
                for boundary in &mut f.loops {
                    match boundary {
                        Loop::Edges { edges } => {
                            for u in edges {
                                u.edge += edge;
                            }
                        }
                        Loop::Vertex { vertex: id } => *id += vertex,
                    }
                }
            }
            for e in &mut b.edges {
                for id in &mut e.vertices {
                    *id += vertex;
                }
                for u in &mut e.uses {
                    u.face += face;
                }
            }
            whole.shells.extend(b.shells);
            whole.faces.extend(b.faces);
            whole.edges.extend(b.edges);
            whole.vertices.extend(b.vertices);
        }
        Ok(Arc::new(whole))
    }

    pub(crate) fn export_node_step(&self, node: &str) -> Result<Vec<u8>> {
        Self::write_step(std::slice::from_ref(self.part(node)?))
    }

    fn write_step(parts: &[Part]) -> Result<Vec<u8>> {
        let bodies = parts
            .iter()
            .map(|p| {
                Ok(ExportBody {
                    name: p.metadata.name.clone(),
                    record: p.record()?.brep.as_ref(),
                    color: p.metadata.color_rgba.map(|[r, g, b, a]| Colour {
                        rgb: [r, g, b],
                        opacity: a,
                        name: String::new(),
                    }),
                    faces: vec![],
                    layer: String::new(),
                    material: None,
                })
            })
            .collect::<Result<_>>()?;
        let header = Header {
            file_name: format!("{}.step", parts[0].metadata.name),
            originating_system: "D2O".into(),
            ..Header::default()
        };
        product::bodies(bodies, &header)
            .map(String::into_bytes)
            .map_err(|e| OcctError::ExportFailed(e.to_string()))
    }

    pub(crate) fn bounding_box(&self, node: Option<&str>) -> Result<BoundingBox> {
        let parts = self.selection(node)?;
        let mut boxes = parallel_map(parts, Part::assembly_bounds).into_iter();
        let first = boxes.next().ok_or(OcctError::NoSolid)??;
        boxes.try_fold(first, |bounds, bbox| Ok(bounds.union(&bbox?)))
    }

    pub(crate) fn oriented_bounding_box(&self, node: Option<&str>) -> Result<OrientedBoundingBox> {
        let parts = self.selection(node)?;
        let mut points = Vec::new();
        for part in parts {
            let size = part.assembly_bounds()?.diagonal();
            let mesh = part.mesh(MeshTolerance::display((size * 0.002).max(0.01)))?;
            points.extend(mesh.positions.into_iter().map(Vec3::from));
        }
        if points.is_empty() {
            return Err(OcctError::NoSolid);
        }
        let n = points.len() as f64;
        let mean: Vec3 = from_fn(|i| points.iter().map(|p| p[i]).sum::<f64>() / n);
        let covariance = from_fn(|i| {
            from_fn(|j| {
                points
                    .iter()
                    .map(|p| (p[i] - mean[i]) * (p[j] - mean[j]))
                    .sum::<f64>()
                    / n
            })
        });
        let (_, principal) = eigen(covariance)?;
        let mut bbox = self.bounding_box(node)?;
        let mut axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        // Preserve a good world-aligned box when the covariance basis makes it worse.
        let frame = axis_matrix(principal);
        let projected = parts
            .iter()
            .map(|p| bounds_in_frame(p.body(), frame))
            .try_fold(None, |acc: Option<BoundingBox>, p| {
                p.map(|b| Some(acc.map_or(b, |a| a.union(&b))))
            })?
            .ok_or(OcctError::NoSolid)?;
        if projected.volume() < bbox.volume() {
            bbox = projected;
            axes = principal;
        }
        let c = bbox.center();
        Ok(OrientedBoundingBox {
            center: from_fn(|i| (0..3).map(|j| axes[j][i] * c[j]).sum()),
            axes,
            half_extents: bbox.extents().map(|x| x * 0.5),
            extents: bbox.extents(),
            volume_mm3: bbox.volume(),
        })
    }

    pub(crate) fn tessellate(&self, opts: &TessellationOptions) -> Result<DisplayMeshResult> {
        let parts = self.selection(opts.node_id.as_deref())?;
        let tree = match opts.node_id.as_deref() {
            None | Some("" | "__body__") => self.tree.clone(),
            Some(_) => {
                prune_tree(&self.tree, &parts[0].metadata.node_id).ok_or(OcctError::NoSolid)?
            }
        };
        let meshes = parallel_map(parts, |part| part.display_mesh(opts))
            .into_iter()
            .collect::<Result<_>>()?;
        Ok(DisplayMeshResult {
            units: "mm".into(),
            tree,
            meshes,
        })
    }

    pub(crate) fn estimate_mesh(
        &self,
        node: Option<&str>,
        tolerance_mm: f64,
    ) -> Result<MeshEstimate> {
        let tolerance_mm = if tolerance_mm > 1e-6 {
            tolerance_mm
        } else {
            0.002
        };
        let ratio = 0.1 / (tolerance_mm / 2.0);
        let mut result = MeshEstimate {
            estimated_triangles: 0,
            coarse_triangles: 0,
            face_count: 0,
        };
        let mut estimated = 0.0;
        for part in self.selection(node)? {
            let mesh = part.mesh(MeshTolerance {
                chord: 0.1,
                angle: Some(0.5),
            })?;
            let brep = &part.record()?.brep;
            result.face_count += brep.faces.len();
            result.coarse_triangles += mesh.triangles.len();
            for id in mesh.tri_face {
                use solidcore_record::brep::Surface;
                estimated += match brep.faces[id as usize].surface {
                    Surface::Plane { .. } | Surface::PlaneThrough { .. } => 1.0,
                    Surface::Cylinder { .. } | Surface::Cone { .. } => ratio.sqrt(),
                    _ => ratio,
                };
            }
        }
        result.estimated_triangles = estimated as usize;
        Ok(result)
    }
}

fn prune_tree(tree: &PartTreeNode, id: &str) -> Option<PartTreeNode> {
    if tree.id == id {
        return Some(PartTreeNode {
            mesh_indices: vec![0],
            ..tree.clone()
        });
    }
    let children: Vec<_> = tree
        .children
        .iter()
        .filter_map(|n| prune_tree(n, id))
        .collect();
    (!children.is_empty()).then(|| PartTreeNode {
        children,
        ..tree.clone()
    })
}

impl SourcePart {
    fn original_bounds(&self, body: &Body) -> std::result::Result<BoundingBox, &str> {
        self.original_bounds
            .get_or_init(|| {
                body.bounds()
                    .map(|(min, max)| BoundingBox::new(min, max))
                    .map_err(|error| error.to_string())
            })
            .as_ref()
            .copied()
            .map_err(String::as_str)
    }
}

impl Part {
    fn body(&self) -> &Body {
        self.placed
            .as_ref()
            .map_or(&self.source.body, |(body, _)| body)
    }

    fn record(&self) -> Result<&PartRecord> {
        let Some((body, source_order)) = &self.placed else {
            return Ok(&self.source.record);
        };
        self.placed_brep
            .get_or_init(|| {
                let (brep, order) = body.to_record().map_err(|error| error.to_string())?;
                let types: std::collections::HashMap<_, _> = source_order
                    .faces
                    .iter()
                    .copied()
                    .zip(self.source.record.surface_types.iter().copied())
                    .collect();
                let surface_types = order
                    .faces
                    .iter()
                    .map(|id| types.get(id).copied().flatten())
                    .collect();
                Ok(PartRecord {
                    brep: Arc::new(brep),
                    order,
                    surface_types,
                })
            })
            .as_ref()
            .map_err(geometry)
    }

    fn assembly_bounds(&self) -> Result<BoundingBox> {
        let Some((body, _)) = &self.placed else {
            return self
                .source
                .original_bounds(&self.source.body)
                .map_err(geometry);
        };
        self.assembly_bounds
            .get_or_init(|| {
                if let Some(translation) = self.translation() {
                    let local = self
                        .source
                        .original_bounds(&self.source.body)
                        .map_err(str::to_owned)?;
                    return Ok(BoundingBox::new(
                        from_fn(|i| local.min[i] + translation[i]),
                        from_fn(|i| local.max[i] + translation[i]),
                    ));
                }
                body.bounds()
                    .map(|(min, max)| BoundingBox::new(min, max))
                    .map_err(|error| error.to_string())
            })
            .as_ref()
            .copied()
            .map_err(geometry)
    }

    fn translation(&self) -> Option<Vec3> {
        let transform = self.metadata.transform;
        (0..3)
            .all(|i| (0..3).all(|j| (transform[i][j] - IDENTITY[i][j]).abs() <= 1e-12))
            .then(|| from_fn(|i| transform[i][3]))
    }

    fn mass(&self) -> Result<&PartMass> {
        if let Some(mass) = self.mass.get() {
            return Ok(mass);
        }
        let body = &self.source.body;
        let mut warning = None;
        let local = if self.metadata.closed_shells {
            match body.mass_properties(ACCURACY) {
                Ok(properties) => Some(properties),
                Err(error) => {
                    warning = Some(format!(
                        "STEP body #{} mass properties: {error}",
                        self.source.item
                    ));
                    None
                }
            }
        } else {
            None
        };
        let mut area = match &local {
            Some(properties) => properties.area.abs(),
            None => body.area(ACCURACY).map_err(geometry)?.abs(),
        };
        let mut world = None;
        if self.placed.is_some()
            && !affine::is_rigid(&transpose(self.metadata.transform), 1e-9, 1e-9)
        {
            // Mapped items can scale the geometry as well as place it.
            if self.metadata.closed_shells {
                let properties = self.body().mass_properties(ACCURACY).map_err(geometry)?;
                area = properties.area.abs();
                world = Some(properties);
            } else {
                area = self.body().area(ACCURACY).map_err(geometry)?.abs();
            }
        }
        Ok(self.mass.get_or_init(|| PartMass {
            local,
            world,
            area,
            warning,
        }))
    }

    fn finish_summary(
        &self,
        local: BoundingBox,
        assembly: BoundingBox,
        mass: &PartMass,
        validity_error: Option<String>,
    ) -> Result<()> {
        let body = &self.source.body;
        let mut record = self.metadata.clone();
        let validity_warning = validity_error
            .map(|error| format!("STEP body #{} validity: {error}", self.source.item));
        record.bounding_box_mm = local;
        record.assembly_bounds_mm = assembly;
        record.valid_solid = record.closed_shells && validity_warning.is_none();
        record.volume_mm3 = mass.volume();
        record.surface_area_mm2 = mass.area;
        if let Some(properties) = &mass.local {
            record.center_of_mass_mm =
                affine::apply_point(&transpose(record.transform), properties.centroid);
            if let Ok((values, axes)) = eigen(properties.inertia_tensor()) {
                if values.iter().all(|x| x.is_finite() && *x > 0.0) {
                    record.principal_moments = Some(values);
                    if record.valid_solid {
                        let (bounds, frame) =
                            stock_frame(body, record.bounding_box_mm, record.transform, axes)?;
                        record.bounding_box_mm = bounds;
                        record.stock_frame = Some(frame);
                    }
                }
            }
        }
        if let Some(properties) = &mass.world {
            record.center_of_mass_mm = properties.centroid;
            record.principal_moments = eigen(properties.inertia_tensor())
                .ok()
                .map(|(values, _)| values);
        }
        record.exact = record.valid_solid
            && record.surface_area_mm2.is_finite()
            && record.surface_area_mm2 > 0.0
            && record.volume_mm3.is_finite()
            && record.volume_mm3 > 0.0;
        self.summary.get_or_init(|| PartSummary {
            record,
            validity_warning,
        });
        Ok(())
    }

    fn mesh(&self, tolerance: MeshTolerance) -> Result<Mesh> {
        let size = self.assembly_bounds()?.diagonal();
        let (plan, stats) = solidcore_tess::plan(&self.record()?.brep, &tolerance, size)
            .map_err(|e| OcctError::TessellationFailed(e.to_string()))?;
        let (mesh, refused) = plan.evaluate();
        if !stats.unmeshed.is_empty() || !refused.is_empty() || mesh.triangles.is_empty() {
            return Err(OcctError::TessellationFailed(format!(
                "{}: unmeshed faces {:?}, evaluation failures {:?}",
                self.metadata.node_id, stats.unmeshed, refused
            )));
        }
        Ok(mesh)
    }

    fn display_mesh(&self, opts: &TessellationOptions) -> Result<DisplayMesh> {
        if is_default_display_mesh_opts(opts) {
            return self
                .default_mesh
                .get_or_init(|| self.compute_display_mesh(opts).map_err(|e| e.to_string()))
                .clone()
                .map_err(OcctError::TessellationFailed);
        }
        self.compute_display_mesh(opts)
    }

    fn compute_display_mesh(&self, opts: &TessellationOptions) -> Result<DisplayMesh> {
        let bbox = self.assembly_bounds()?;
        let size = bbox.diagonal();
        let chord = opts
            .linear_deflection_mm
            .filter(|x| x.is_finite() && *x > 0.0)
            .map_or_else(
                || (size * 0.005).clamp(0.01, 0.5),
                |x| if opts.relative { x * size } else { x },
            );
        let angle = if opts.angular_deflection_rad > 0.0 {
            opts.angular_deflection_rad
        } else {
            0.5
        };
        let mesh = self.mesh(MeshTolerance {
            chord,
            angle: Some(angle),
        })?;
        let brep = &self.record()?.brep;
        let mut out = DisplayMesh {
            node_id: self.metadata.node_id.clone(),
            name: self.metadata.name.clone(),
            kind: Some(self.metadata.kind),
            positions: mesh
                .positions
                .iter()
                .flat_map(|p| [p.x as f32, p.y as f32, p.z as f32])
                .collect(),
            normals: mesh
                .normals
                .iter()
                .flat_map(|p| [p.x as f32, p.y as f32, p.z as f32])
                .collect(),
            bounding_box_mm: Some(bbox),
            face_count: brep.faces.len(),
            triangle_count: mesh.triangles.len(),
            edge_offsets: vec![0],
            ..DisplayMesh::default()
        };
        let mut faces = vec![Vec::new(); out.face_count];
        for (triangle, id) in mesh.triangles.into_iter().zip(mesh.tri_face) {
            faces[id as usize].push(triangle);
        }
        for (id, triangles) in faces.into_iter().enumerate() {
            out.face_ranges
                .push([(out.indices.len() / 3) as u32, triangles.len() as u32]);
            out.triangle_face_ids
                .extend(std::iter::repeat_n(id as u32, triangles.len()));
            out.indices.extend(triangles.into_iter().flatten());
        }
        if opts.include_edges {
            let cap = if opts.max_edge_points == 0 {
                usize::MAX
            } else {
                opts.max_edge_points
            };
            let mut vertices: std::collections::HashMap<_, _> = out
                .positions
                .chunks_exact(3)
                .enumerate()
                .map(|(index, p)| (position_key([p[0], p[1], p[2]]), index as u32))
                .collect();
            let mut query = None;
            for (id, edge) in mesh.edges.iter().enumerate() {
                let count = edge.len().min(cap);
                for i in 0..count {
                    let fraction = i as f64 / (count - 1).max(1) as f64;
                    let p = edge[(fraction * (edge.len() - 1) as f64).round() as usize];
                    let xyz = [p.x as f32, p.y as f32, p.z as f32];
                    let index = vertices.entry(position_key(xyz)).or_insert_with(|| {
                        let index = (out.positions.len() / 3) as u32;
                        let query =
                            query.get_or_insert_with(|| solidcore_ops::query::Query::new(brep));
                        let normal =
                            mesh.edge_faces
                                .get(id)
                                .into_iter()
                                .flatten()
                                .find_map(|&face| {
                                    let uv = query.face_uv(face as usize, p, brep.tolerance)?;
                                    query.face_normal(face as usize, uv)
                                });
                        out.positions.extend(xyz);
                        out.normals.extend(
                            normal.map_or([0.0; 3], |n| [n.x as f32, n.y as f32, n.z as f32]),
                        );
                        index
                    });
                    out.edge_points.push(*index);
                }
                out.edge_offsets.push(out.edge_points.len() as u32);
            }
        }
        out.edge_count = out.edge_offsets.len() - 1;
        out.vertex_count = out.positions.len() / 3;
        Ok(out)
    }
}

fn position_key(point: [f32; 3]) -> [u32; 3] {
    point.map(|p| if p == 0.0 { 0 } else { p.to_bits() })
}

fn stock_candidate_can_improve(
    body: &Body,
    local: BoundingBox,
    axes: [Vec3; 3],
    target_volume: f64,
) -> bool {
    use solidcore::topology::{edge, vertex};

    let body = body.kernel();
    let center = local.center();
    let roundoff = local
        .min
        .into_iter()
        .chain(local.max)
        .map(f64::abs)
        .fold(1.0, f64::max)
        * 1e-10;
    let point_box = |point| {
        let offset = sub(array(point), center);
        let p = axes.map(|axis| dot(axis, offset));
        BoundingBox::new(p, p)
    };
    let cannot_improve = |bounds: BoundingBox| {
        bounds
            .extents()
            .into_iter()
            .map(|span| (span - roundoff).max(0.0))
            .product::<f64>()
            >= target_volume
    };
    // Points on the body give a lower bound on the candidate box volume. Use
    // them only to reject a frame. The kernel still measures every accepted box.
    let mut bounds = body
        .vertex_list()
        .iter()
        .filter_map(|&id| vertex::point(&body, id).ok())
        .map(point_box)
        .reduce(|a, b| a.union(&b));
    if bounds.is_some_and(cannot_improve) {
        return false;
    }
    let kernel = solidcore::Kernel::default();
    for &id in body.edge_list() {
        let (Ok(Some(curve)), Ok(interval)) = (edge::curve(&body, id), edge::interval(&body, id))
        else {
            continue;
        };
        // Closed edges can have just one vertex. Sample their exact curves too.
        for i in 1..8 {
            let t = interval.min() + (interval.max() - interval.min()) * (i as f64 / 8.0);
            if let Ok(point) = curve.evaluate_point(&kernel, t) {
                let p = point_box(point);
                bounds = Some(bounds.map_or(p, |b| b.union(&p)));
            }
        }
        if bounds.is_some_and(cannot_improve) {
            return false;
        }
    }
    true
}

fn stock_frame(
    body: &Body,
    local: BoundingBox,
    placement: Matrix,
    axes: [Vec3; 3],
) -> Result<(BoundingBox, StockFrame)> {
    let rotation = axis_matrix(axes);
    let mut chosen = (local, IDENTITY, "part_step_axes");
    let target_volume = 0.95 * local.volume();
    // A signed permutation of the part axes has the same box volume.
    if axes
        .iter()
        .any(|axis| axis.iter().all(|x| x.abs() < 1.0 - 1e-12))
        && stock_candidate_can_improve(body, local, axes, target_volume)
    {
        let candidate = bounds_in_frame(body, rotation)?;
        if candidate.volume() < target_volume {
            chosen = (candidate, rotation, "principal_axes");
        }
    }
    let (bbox, rotation, source) = chosen;
    let inv = affine::inverse(&transpose(placement)).map_err(geometry)?;
    let mut frame = transpose(affine::then(&inv, &transpose(rotation)).map_err(geometry)?);
    let center = bbox.center();
    for i in 0..3 {
        frame[i][3] -= center[i];
    }
    let half = bbox.extents().map(|x| x * 0.5);
    Ok((
        bbox,
        StockFrame {
            schema: 1,
            source: source.into(),
            units: "mm".into(),
            assembly_to_stock: frame,
            finished_bounds_mm: BoundingBox::new(half.map(|x| -x), half),
        },
    ))
}
