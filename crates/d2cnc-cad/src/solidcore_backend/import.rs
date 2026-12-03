use super::trims::KernelTrims;
use super::*;
use solidcore::geom::assert_array::ObjectKey;
use solidcore::surface::face_surface::face_surface;
use solidcore_ops::step_assembly::{placed_bodies, PlacedBody};
use solidcore_record::brep::Surface;
use solidcore_record::step::product::{
    self as structure, ItemKind, ProductStructure, MAX_ASSEMBLY_DEPTH,
};
use solidcore_step::topology::{Failure, Solid, Solids};
use solidcore_step::{p21, topology};
use std::collections::{BTreeMap, BTreeSet};

struct Import<'a> {
    exchange: &'a p21::Exchange,
    colors: BTreeMap<u64, [f32; 4]>,
    solids: BTreeMap<u64, Solid>,
    pending: Vec<PendingPart>,
    warnings: Vec<String>,
}

struct PendingPart {
    id: String,
    name: String,
    placed: PlacedBody,
    warning_offset: (usize, usize),
}

impl SolidCoreDoc {
    pub(crate) fn from_step_bytes(bytes: &[u8], header: &StepHeaderMetadata) -> Result<Self> {
        let text = String::from_utf8_lossy(bytes);
        let exchange = p21::parse(text.trim_start_matches('\u{feff}'))
            .map_err(|e| OcctError::InvalidStep(e.to_string()))?;
        // The STEP reader closes the pcurve loops and completes periodic seams
        // on the assembled record before returning it with its face origins.
        let structure = structure::read(&exchange);
        let read = structure
            .as_ref()
            .ok()
            .and_then(|structure| read_manifold_solids(&exchange, structure))
            .unwrap_or_else(|| topology::read_solids_with(&exchange, &KernelTrims));
        let failed_material: BTreeMap<_, _> = read
            .failures
            .iter()
            .filter(|f| {
                exchange.get(f.item).is_some_and(|entity| {
                    matches!(
                        entity.name(),
                        "MANIFOLD_SOLID_BREP" | "BREP_WITH_VOIDS" | "FACETED_BREP" | "CLOSED_SHELL"
                    )
                })
            })
            .map(|f| (f.item, f.message.clone()))
            .collect();
        let mut import = Import {
            exchange: &exchange,
            colors: BTreeMap::new(),
            solids: read
                .solids
                .into_iter()
                .map(|solid| (solid.item, solid))
                .collect(),
            pending: Vec::new(),
            warnings: read
                .failures
                .into_iter()
                .map(|f| format!("#{}: {}", f.item, f.message))
                .collect(),
        };
        let structure = match structure {
            Ok(structure) => Some(structure),
            Err(message) => {
                import
                    .warnings
                    .push(format!("STEP product structure: {message}"));
                None
            }
        };
        let mut tree = PartTreeNode {
            id: "0".into(),
            ..PartTreeNode::default()
        };
        if let Some(structure) = &structure {
            import.colors = structure
                .styles
                .iter()
                .filter_map(|item| {
                    let rgba = item.surface.iter().find_map(|style| {
                        let rgb = match style.fill.as_ref().or(style.rendering.as_ref())? {
                            structure::Colour::Rgb { rgb, .. } => *rgb,
                            structure::Colour::PreDefined { rgb, .. } => (*rgb)?,
                        };
                        let [r, g, b] = rgb.map(|x| x.clamp(0.0, 1.0) as f32);
                        let a = (1.0 - style.transparency.unwrap_or(0.0)).clamp(0.0, 1.0);
                        Some([r, g, b, a as f32])
                    })?;
                    Some((item.item, rgba))
                })
                .collect();
            let placed = placed_bodies(structure).map_err(OcctError::InvalidStep)?;
            if !placed.is_empty() {
                let mut direct_bodies = BTreeMap::new();
                let mut remaining = placed.into_iter();
                let mut nodes = Vec::<PartTreeNode>::new();
                let instances = structure.instances().map_err(OcctError::InvalidStep)?;
                let mut child_counts = vec![0; instances.len()];
                let mut child_totals = vec![0; instances.len()];
                for parent in instances.iter().filter_map(|i| i.parent) {
                    child_totals[parent] += 1;
                }
                let mut root_count = 0;
                for instance in &instances {
                    let definition = &structure.definitions[instance.definition];
                    let product = &structure.products[definition.product];
                    let mut name = preferred(&product.name, &product.id);
                    if let Some(index) = instance.occurrence {
                        let occurrence = &structure.occurrences[index];
                        name = preferred(&occurrence.name, name);
                    }
                    let id = if let Some(parent) = instance.parent {
                        let child = child_counts[parent];
                        child_counts[parent] += 1;
                        format!("{}.{child}", nodes[parent].id)
                    } else {
                        let id = format!("0.{root_count}");
                        root_count += 1;
                        id
                    };
                    let entities = match direct_bodies.entry(instance.definition) {
                        std::collections::btree_map::Entry::Occupied(entry) => entry.into_mut(),
                        std::collections::btree_map::Entry::Vacant(entry) => {
                            entry.insert(definition_bodies(structure, &definition.shapes)?)
                        }
                    };
                    let mut bodies = Vec::new();
                    for &entity in entities.iter() {
                        let placed =
                            remaining
                                .next()
                                .filter(|p| p.entity == entity)
                                .ok_or_else(|| {
                                    OcctError::InvalidStep(
                                        "inconsistent STEP assembly traversal".into(),
                                    )
                                })?;
                        for piece in topology::items(&exchange, entity) {
                            if import.solids.contains_key(&piece) {
                                bodies.push(PlacedBody {
                                    entity: piece,
                                    ..placed
                                });
                            } else if let Some(error) = failed_material.get(&piece) {
                                return Err(OcctError::InvalidStep(format!(
                                    "STEP solid #{piece}: {error}"
                                )));
                            }
                        }
                    }
                    nodes.push(import.node(id, name, &bodies, child_totals[nodes.len()]));
                }
                if remaining.next().is_some() {
                    return Err(OcctError::InvalidStep(
                        "unassigned STEP assembly bodies".into(),
                    ));
                }
                // Instances are in preorder, so the children are complete when their parent is visited.
                for (index, instance) in instances.iter().enumerate().rev() {
                    let mut node = std::mem::take(&mut nodes[index]);
                    // Component nodes were inserted in reverse order. Body leaves keep their order.
                    let body_count = node.children.len() - child_totals[index];
                    node.children[body_count..].reverse();
                    node.children.rotate_left(body_count);
                    if let Some(parent) = instance.parent {
                        nodes[parent].children.push(node);
                    } else {
                        tree.children.push(node);
                    }
                }
                tree.children.reverse();
            }
        }
        if import.pending.is_empty() {
            import.read_loose_geometry(header);
            if let Some((item, error)) = failed_material
                .iter()
                .find(|(item, _)| !import.solids.contains_key(*item))
            {
                return Err(OcctError::InvalidStep(format!(
                    "STEP solid #{item}: {error}"
                )));
            }
            let bodies: Vec<_> = import
                .solids
                .keys()
                .map(|&entity| PlacedBody {
                    entity,
                    transform: IDENTITY,
                })
                .collect();
            if bodies.is_empty() {
                let message = if import.warnings.is_empty() {
                    "STEP file contains no supported geometry".into()
                } else {
                    import.warnings.join("; ")
                };
                return Err(OcctError::InvalidStep(message));
            }
            import
                .warnings
                .push("STEP geometry loaded without product placements".into());
            let node = import.node("0.0".into(), "Part", &bodies, 0);
            if node.mesh_indices.is_empty() {
                tree.children = node.children;
            } else {
                tree.children.push(node);
            }
        }
        // Renumber meshes in the same depth-first order as the tree.
        fn order_meshes(tree: &mut PartTreeNode, order: &mut Vec<usize>) {
            for mesh in &mut tree.mesh_indices {
                order.push(*mesh);
                *mesh = order.len() - 1;
            }
            for child in &mut tree.children {
                order_meshes(child, order);
            }
        }
        let mut order = Vec::new();
        order_meshes(&mut tree, &mut order);
        let mut seen = BTreeSet::new();
        let unique: Vec<_> = import
            .pending
            .iter()
            .map(|p| p.placed.entity)
            .filter(|id| seen.insert(*id))
            .collect();
        let converted = parallel_map(&unique, |id| import.convert(&import.solids[id]));
        let sources: BTreeMap<_, _> = unique
            .into_iter()
            .zip(converted)
            .map(|(id, source)| Ok((id, Arc::new(source?))))
            .collect::<Result<_>>()?;
        let parts = parallel_map(&order, |&index| {
            let pending = &import.pending[index];
            import.build_part(pending, &sources[&pending.placed.entity])
        })
        .into_iter()
        .enumerate()
        .map(|(index, part)| {
            let mut part = part?;
            part.metadata.mesh_index = index;
            Ok(part)
        })
        .collect::<Result<_>>()?;
        let unit_scale_to_mm = structure
            .as_ref()
            .and_then(|s| {
                s.representations
                    .iter()
                    .find(|r| r.items.iter().any(|i| matches!(i.kind, ItemKind::Body(_))))
            })
            .map_or(header.unit_scale_to_mm, |r| r.units.units.len);
        Ok(Self {
            tree,
            parts,
            warnings: import.warnings,
            unit_scale_to_mm,
            summary_cache: OnceLock::new(),
            merged_brep_cache: OnceLock::new(),
        })
    }
}

/// Ordinary closed shells have one known face list and one unit context per
/// solid. Keep the STEP reader's file-wide budgets and use its batch path for
/// other forms, including wrappers and solids with ambiguous representations.
fn read_manifold_solids(ex: &p21::Exchange, structure: &ProductStructure) -> Option<Solids> {
    let mut ids: Vec<_> = ex
        .entities
        .iter()
        .filter_map(|(&id, entity)| topology::is_solid_item(entity.name()).then_some(id))
        .collect();
    if !(2..=topology::MAX_SOLIDS).contains(&ids.len()) {
        return None;
    }
    ids.sort_unstable();
    let mut representations = BTreeMap::new();
    for (index, rep) in structure.representations.iter().enumerate() {
        for item in &rep.items {
            if matches!(item.kind, ItemKind::Body(_))
                && representations.insert(item.entity, index).is_some()
            {
                return None;
            }
        }
    }
    let mut products = vec![None; structure.representations.len()];
    for definition in &structure.definitions {
        for &rep in &definition.shapes {
            if products[rep]
                .replace(&structure.products[definition.product].name)
                .is_some()
            {
                return None;
            }
        }
    }
    let mut faces = 0;
    let mut jobs = Vec::with_capacity(ids.len());
    for id in ids {
        let entity = ex.get(id)?;
        if entity.name() != "MANIFOLD_SOLID_BREP" {
            return None;
        }
        let shell = ex.get(entity.params().get(1)?.as_ref_id()?)?;
        if shell.name() != "CLOSED_SHELL" {
            return None;
        }
        faces += shell.params().get(1)?.as_list()?.len();
        if faces > topology::MAX_FILE_FACES {
            return None;
        }
        let rep = *representations.get(&id)?;
        let mut linked_products = structure.links.iter().filter_map(|link| {
            let entity = ex.get(link.entity)?;
            if entity.is_complex()
                || !matches!(
                    entity.name(),
                    "SHAPE_REPRESENTATION_RELATIONSHIP" | "REPRESENTATION_RELATIONSHIP"
                )
            {
                None
            } else if link.rep_1 == rep {
                products[link.rep_2]
            } else if link.rep_2 == rep {
                products[link.rep_1]
            } else {
                None
            }
        });
        let product = products[rep].or_else(|| linked_products.next());
        if products[rep].is_none() && linked_products.next().is_some() {
            return None;
        }
        let context = structure.representations[rep]
            .context
            .map(|context| solidcore_step::units::context(ex, context))
            .unwrap_or_default();
        jobs.push((id, context, product));
    }
    let mut read = Solids::default();
    for (id, result) in parallel_map(&jobs, |&(id, context, product)| {
        let result = topology::read_solid_with(ex, id, context, &KernelTrims).map(|mut solid| {
            solid.product = product.cloned();
            if solid.name.is_empty() {
                solid.name = solid.product.clone().unwrap_or_default();
            }
            solid
        });
        (id, result)
    }) {
        match result {
            Ok(solid) => read.solids.push(solid),
            Err(message) => read.failures.push(Failure { item: id, message }),
        }
    }
    Some(read)
}

fn preferred<'a>(name: &'a str, fallback: &'a str) -> &'a str {
    let name = name.trim();
    if name.is_empty() {
        fallback.trim()
    } else {
        name
    }
}

/// Maximum face count for running the optional planar-healer pass in `import_body`.
/// Large faceted / tessellated solids (e.g. thousands of planar facets in an assembly STEP)
/// incur super-linear healing time while already having valid reader-completed seams.
const PLANAR_HEAL_MAX_FACES: usize = 512;

fn import_body(record: &Brep) -> std::result::Result<(Body, Order), String> {
    // The planar healer tightens the face extents used by assembly distance.
    // These records have no curved trim for the healer to replace.
    if record.faces.len() <= PLANAR_HEAL_MAX_FACES
        && record.faces.iter().all(|face| {
            matches!(
                face.surface,
                Surface::Plane { .. } | Surface::PlaneThrough { .. }
            )
        })
    {
        match Body::from_record(record, false) {
            Ok(body) => return Ok(body),
            Err(solidcore_ops::Error::Unsupported(
                "the healer changed the record's topology, so its record order is not known",
            )) => {}
            Err(error) => return Err(error.to_string()),
        }
    }
    let kernel = solidcore::Kernel::default();
    let mut exact = None;
    for (index, face) in record.faces.iter().enumerate() {
        let (Surface::Cone { .. }, Some(form)) = (&face.surface, &face.nurbs) else {
            continue;
        };
        let analytic = face_surface(
            &kernel,
            &solidcore_convert::surface(&face.surface).map_err(|error| error.to_string())?,
            Some(&solidcore_convert::surface(form).map_err(|error| error.to_string())?),
            face.domain,
            &[],
        )
        .map_err(|error| error.to_string())?;
        if !analytic
            .surface
            .assert_valid(&kernel, None, 0, ObjectKey(0))
            .map_err(|error| error.to_string())?
        {
            // Retain the exact NURBS that carries the trims when the analytic
            // form fails the kernel's check, for example at a rounded apex.
            // The portable record still carries the analytic face label.
            let face = &mut exact.get_or_insert_with(|| record.clone()).faces[index];
            face.surface = form.clone();
            face.nurbs = None;
        }
    }
    // The reader has completed seams and checked record structure and geometry.
    // The general healer can remove faces from this already assembled boundary.
    Body::from_record(exact.as_ref().unwrap_or(record), true).map_err(|error| error.to_string())
}

fn definition_bodies(structure: &ProductStructure, shapes: &[usize]) -> Result<Vec<u64>> {
    fn linked(s: &ProductStructure, rep: usize) -> impl Iterator<Item = usize> + '_ {
        s.links.iter().filter_map(move |link| {
            if link.transformation.is_some() {
                None
            } else if link.rep_1 == rep {
                Some(link.rep_2)
            } else if link.rep_2 == rep {
                Some(link.rep_1)
            } else {
                None
            }
        })
    }

    fn items(
        s: &ProductStructure,
        rep: usize,
        seen: &mut BTreeSet<usize>,
        out: &mut Vec<u64>,
        depth: usize,
    ) -> Result<()> {
        if depth > MAX_ASSEMBLY_DEPTH {
            return Err(OcctError::InvalidStep(
                "mapped items nested too deeply".into(),
            ));
        }
        if !seen.insert(rep) {
            return Ok(());
        }
        for item in &s.representations[rep].items {
            match item.kind {
                ItemKind::Body(_) => out.push(item.entity),
                ItemKind::Mapped { map, .. } => {
                    let mapped = s.maps[map].representation;
                    let mut seen = BTreeSet::new();
                    for target in std::iter::once(mapped).chain(linked(s, mapped)) {
                        items(s, target, &mut seen, out, depth + 1)?;
                    }
                }
                ItemKind::Other(_) => {}
            }
        }
        Ok(())
    }

    // Follow the same representation order as placed_bodies, keeping occurrence names and paths.
    let mut seen = BTreeSet::new();
    let mut walked = BTreeSet::new();
    let mut stack = shapes.to_vec();
    let mut out = Vec::new();
    while let Some(rep) = stack.pop() {
        if seen.insert(rep) {
            items(structure, rep, &mut walked, &mut out, 0)?;
            stack.extend(linked(structure, rep));
        }
    }
    Ok(out)
}

impl Import<'_> {
    fn read_loose_geometry(&mut self, header: &StepHeaderMetadata) {
        let mut context = solidcore_step::units::Context::default();
        context.units.len = header.unit_scale_to_mm;
        for id in topology::roots(self.exchange) {
            if self.solids.contains_key(&id) {
                continue;
            }
            match topology::read_solid_with(self.exchange, id, context, &KernelTrims) {
                Ok(solid) => {
                    self.solids.insert(id, solid);
                }
                Err(message) => self.warnings.push(format!("#{id}: {message}")),
            }
        }
    }

    fn node(
        &mut self,
        id: String,
        name: &str,
        bodies: &[PlacedBody],
        child_count: usize,
    ) -> PartTreeNode {
        if let [placed] = bodies {
            if child_count == 0 {
                return self.leaf(id, name, placed);
            }
        }
        let children = bodies
            .iter()
            .enumerate()
            .map(|(index, placed)| {
                let child_id = format!("{id}.{}", index + child_count);
                self.leaf(child_id, "", placed)
            })
            .collect();
        PartTreeNode {
            id,
            name: name.into(),
            children,
            ..PartTreeNode::default()
        }
    }

    fn surface_type(&self, face: u64) -> Option<SurfaceType> {
        let face = self.exchange.get(face)?;
        let mut surface = face.params().get(2)?.as_ref_id()?;
        for _ in 0..MAX_ASSEMBLY_DEPTH {
            let entity = self.exchange.get(surface)?;
            match entity.name() {
                "RECTANGULAR_TRIMMED_SURFACE" => surface = entity.params().get(1)?.as_ref_id()?,
                "SURFACE_OF_REVOLUTION" => return Some(SurfaceType::SurfaceOfRevolution),
                "SURFACE_OF_LINEAR_EXTRUSION" => return Some(SurfaceType::SurfaceOfExtrusion),
                "OFFSET_SURFACE" => return Some(SurfaceType::Offset),
                "BEZIER_SURFACE" => return Some(SurfaceType::Bezier),
                _ => return None,
            }
        }
        None
    }

    fn leaf(&mut self, id: String, name: &str, placed: &PlacedBody) -> PartTreeNode {
        let solid = &self.solids[&placed.entity];
        let name = preferred(name, &solid.name);
        let index = self.pending.len();
        let name = if name.is_empty() {
            format!("Part {}", index + 1)
        } else {
            name.into()
        };
        let warning_offset = (self.warnings.len(), index);
        self.warnings.extend(
            solid
                .notes
                .iter()
                .map(|note| format!("STEP body #{}: {note}", solid.item)),
        );
        self.pending.push(PendingPart {
            id: id.clone(),
            name: name.clone(),
            placed: *placed,
            warning_offset,
        });
        PartTreeNode {
            id,
            name,
            mesh_indices: vec![index],
            kind: Some(self.kind(solid)),
            children: Vec::new(),
        }
    }

    fn kind(&self, solid: &Solid) -> MeshKind {
        if !solid.sheet {
            MeshKind::Solid
        } else if self.exchange.get(solid.item).is_some_and(|e| {
            matches!(
                e.name(),
                "ADVANCED_FACE" | "FACE_SURFACE" | "FACE" | "ORIENTED_FACE"
            )
        }) {
            MeshKind::Faces
        } else {
            MeshKind::Shell
        }
    }

    fn convert(&self, solid: &Solid) -> Result<SourcePart> {
        let conversion_error = |error| geometry(format!("STEP body #{}: {error}", solid.item));
        let (body, order) = import_body(&solid.brep).map_err(conversion_error)?;
        let solid_count = body.solid_count().map_err(geometry)?;
        if !solid.sheet && solid_count == 0 {
            return Err(OcctError::InvalidStep(format!(
                "STEP solid #{} has no solid after healing",
                solid.item
            )));
        }
        let surface_types = solid
            .face_origin
            .iter()
            .map(|&face| self.surface_type(face))
            .collect();
        Ok(SourcePart {
            item: solid.item,
            body,
            record: PartRecord {
                brep: Arc::new(solid.brep.clone()),
                order,
                surface_types,
            },
            solid_count,
            original_bounds: OnceLock::new(),
        })
    }

    fn build_part(&self, pending: &PendingPart, source: &Arc<SourcePart>) -> Result<Part> {
        let PendingPart {
            id,
            name,
            placed,
            warning_offset,
        } = pending;
        let solid = &self.solids[&placed.entity];
        let placement = if placed.transform == IDENTITY {
            None
        } else {
            let (body, order) = source
                .body
                .copy_with_order(&source.record.order)
                .map_err(geometry)?;
            if affine::is_rigid(&placed.transform, 1e-9, 1e-9) {
                // Use the STEP reader's trim policy while moving this new copy.
                Kernel::default()
                    .with_sampled_trim_raise(|kernel| {
                        transform_matrix(kernel, &mut body.kernel(), &placed.transform, true)
                    })
                    .map_err(geometry)?;
            } else {
                body.transform(&placed.transform).map_err(geometry)?;
            }
            Some((body, order))
        };
        let brep = &source.record.brep;
        let record = SolidRecord {
            node_id: id.clone(),
            name: name.clone(),
            mesh_index: warning_offset.1,
            kind: self.kind(solid),
            exact: false,
            valid_solid: false,
            closed_shells: !solid.sheet,
            solid_count: source.solid_count,
            face_count: brep.faces.len(),
            edge_count: brep.edges.len(),
            vertex_count: brep.vertices.len(),
            volume_mm3: 0.0,
            surface_area_mm2: 0.0,
            center_of_mass_mm: [0.0; 3],
            bounding_box_mm: BoundingBox::default(),
            assembly_bounds_mm: BoundingBox::default(),
            transform: transpose(placed.transform),
            color_rgba: self.colors.get(&solid.item).copied(),
            principal_moments: None,
            stock_frame: None,
        };
        Ok(Part {
            metadata: record,
            source: Arc::clone(source),
            placed: placement,
            placed_brep: OnceLock::new(),
            warning_offset: *warning_offset,
            assembly_bounds: OnceLock::new(),
            mass: OnceLock::new(),
            summary: OnceLock::new(),
            default_mesh: OnceLock::new(),
            topology_cache: OnceLock::new(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeated_step_entities_share_source_and_keep_occurrence_order() {
        let bytes = include_bytes!("../../../../../test_files/as1_pe.stp");
        let header = crate::parse_step_header(bytes);
        let doc = SolidCoreDoc::from_step_bytes(bytes, &header).unwrap();
        let mut sources = BTreeMap::new();
        for part in &doc.parts {
            if let Some(first) = sources.insert(part.source.item, &part.source) {
                assert!(Arc::ptr_eq(first, &part.source));
            }
            assert!(part.source.original_bounds.get().is_none());
            assert!(part.assembly_bounds.get().is_none());
            assert!(part.placed_brep.get().is_none());
        }
        assert!(sources.len() < doc.parts.len());
        assert!(doc.parts.iter().any(|part| part.placed.is_some()));

        let bounds = doc.bounding_box(None).unwrap();
        let summary = doc.read_summary(&header).unwrap();
        assert_eq!(summary.overall_bounding_box_mm, Some(bounds));
        assert!(doc
            .parts
            .iter()
            .all(|part| part.placed_brep.get().is_none()));

        let display = doc.tessellate(&TessellationOptions::default()).unwrap();
        assert_eq!(summary.part_ids, display.tree.collect_part_ids());
        assert_eq!(summary.solids.len(), display.meshes.len());
        for (index, (solid, mesh)) in summary.solids.iter().zip(&display.meshes).enumerate() {
            assert_eq!(solid.mesh_index, index);
            assert_eq!(solid.node_id, mesh.node_id);
            assert_eq!(mesh.bounding_box_mm, Some(solid.assembly_bounds_mm));
        }

        // Zero-copy Arc<Brep> and SolidFingerprint verification.
        let first_id = &summary.part_ids[0];
        let (arc1, _m1) = doc.node_brep_arc(Some(first_id)).unwrap();
        let (arc2, _m2) = doc.node_brep_arc(Some(first_id)).unwrap();
        assert!(Arc::ptr_eq(&arc1, &arc2));
        let fp = doc.node_fingerprint(&header, first_id).unwrap();
        assert!(!fp.pricing_key.is_empty());
        assert!(!fp.manufacturing_key.is_empty());
    }
}
