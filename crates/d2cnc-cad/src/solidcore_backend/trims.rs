use solidcore::kernel::CancelToken;
use solidcore::surface::surface::p4::NoObject;
use solidcore::surface::surface::p5::DropPointOptions;
use solidcore::topology::{edge, EdgeId};
use solidcore::Kernel;
use solidcore_convert::brep::{to_kernel_with_bare_uses, to_record};
use solidcore_ops::pcurve::{self, TrimFace, Trims};
use solidcore_record::brep::{
    check_curve2, Brep, Budget, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace,
    Region, Shell, Vertex, VERSION,
};
use std::collections::HashMap;

// A per-face budget bounds the kernel's subdivision and point-drop work.
const TRIM_FUEL: u64 = 500_000;

pub(super) struct KernelTrims;

fn cover_gaps(
    kernel: &Kernel,
    body: &mut solidcore::Brep,
    bare_edges: impl Iterator<Item = EdgeId>,
) -> Result<(), String> {
    let face = body.face_list()[0];
    for edge_id in bare_edges {
        let face = body.face(face).map_err(|error| error.to_string())?;
        let Some(surface) = &face.surface else {
            return Err("kernel trim face has no surface".into());
        };
        let Some(curve) =
            edge::evaluation_curve(body, edge_id).map_err(|error| error.to_string())?
        else {
            return Err("kernel trim edge has no curve".into());
        };
        let interval = body
            .edge(edge_id)
            .map_err(|error| error.to_string())?
            .interval;
        let domain = &face.uv_domain;
        let mut gap = 0.0_f64;
        for station in 0..=8 {
            let point = curve
                .evaluate_point(kernel, interval.evaluate(f64::from(station) / 8.0))
                .map_err(|error| error.to_string())?;
            let drop = surface
                .drop_point::<NoObject>(kernel, point, domain, &DropPointOptions::default())
                .map_err(|error| error.to_string())?;
            if drop.success {
                let foot = surface
                    .evaluate_point(kernel, drop.result_uv)
                    .map_err(|error| error.to_string())?;
                gap = gap.max(point.distance(foot));
            }
        }
        if gap > solidcore_step::topology::MAX_FIT_TOLERANCE {
            return Err(format!("edge-to-surface gap {gap:.6} mm exceeds 1 mm"));
        }
        edge::set_tolerance(body, edge_id, gap, true, true).map_err(|error| error.to_string())?;
    }
    Ok(())
}

impl Trims for KernelTrims {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        let mut bare = Vec::new();
        let mut edges: Vec<_> = face
            .edges
            .iter()
            .map(|edge| Edge {
                curve: edge.curve.clone(),
                nurbs: edge.nurbs.cloned(),
                interval: edge.interval,
                vertices: edge.vertices,
                tolerance: edge.tolerance,
                uses: Vec::new(),
            })
            .collect();
        let loops = face
            .loops
            .iter()
            .enumerate()
            .map(|(l, uses)| {
                uses.iter()
                    .enumerate()
                    .map(|(i, usage)| {
                        let edge = &mut edges[usage.edge as usize];
                        let pcurve = usage
                            .pcurve
                            .clone()
                            .or_else(|| {
                                pcurve::folded_pcurve(
                                    face.surface,
                                    face.nurbs,
                                    edge.nurbs.as_ref().unwrap_or(&edge.curve),
                                    edge.interval,
                                )
                                .filter(|c| check_curve2(c, &mut Budget::input()).is_ok())
                            })
                            .unwrap_or_else(|| {
                                bare.push((0, l as u32, i as u32));
                                let [lo, hi] = edge.interval;
                                Curve2::Spline {
                                    knots: vec![lo, lo, hi, hi],
                                    points: vec![[0.0; 2]; 2],
                                }
                            });
                        edge.uses.push(EdgeUseRef {
                            face: 0,
                            r#loop: l as u32,
                            position: i as u32,
                            upper: !usage.forward,
                        });
                        OrientedEdge {
                            edge: usage.edge,
                            forward: usage.forward,
                            pcurve,
                        }
                    })
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        let mut result: Vec<Vec<Curve2>> = loops
            .iter()
            .map(|uses| uses.iter().map(|usage| usage.pcurve.clone()).collect())
            .collect();
        if bare.is_empty() {
            return Ok(result);
        }
        // A single face is a sheet. Bare uses carry placeholders in the record,
        // but only the exact trims are installed on the temporary kernel body.
        let record = Brep {
            version: VERSION,
            tolerance: face.tolerance,
            regions: vec![Region {
                shells: vec![0],
                void: false,
            }],
            shells: vec![Shell::Faces {
                faces: vec![OrientedFace {
                    face: 0,
                    forward: true,
                }],
                wires: Vec::new(),
            }],
            faces: vec![Face {
                surface: face.surface.clone(),
                nurbs: face.nurbs.cloned(),
                domain: face.domain,
                loops: loops
                    .iter()
                    .map(|edges| Loop::Edges {
                        edges: edges.clone(),
                    })
                    .collect(),
            }],
            edges,
            vertices: face
                .vertices
                .iter()
                .enumerate()
                .map(|(i, &point)| Vertex {
                    point,
                    tolerance: face
                        .vertex_tolerances
                        .get(i)
                        .copied()
                        .unwrap_or(face.tolerance),
                })
                .collect(),
        };
        let fit = |precover| {
            let mut kernel = Kernel::default();
            kernel.set_cancel_token(CancelToken::with_fuel(TRIM_FUEL));
            let (mut body, input_order) =
                to_kernel_with_bare_uses(&mut kernel, &record, true, &bare)
                    .map_err(|error| error.to_string())?;
            if precover {
                let mut seen = std::collections::HashSet::new();
                let bare_edges = bare
                    .iter()
                    .map(|&(_, l, i)| {
                        input_order.edges[loops[l as usize][i as usize].edge as usize]
                    })
                    .filter(|&edge| seen.insert(edge));
                cover_gaps(&kernel, &mut body, bare_edges)?;
            }
            // to_record builds missing trims before it extracts the face.
            let (made, order) = kernel
                .with_sampled_trim_raise(|kernel| to_record(kernel, &mut body))
                .map_err(|error| error.to_string())?;
            Ok::<_, String>((made, order, input_order))
        };
        // Keep the original fit tolerance where the kernel can fit at that tolerance.
        // If it cannot, measure the bare edges and retry with their gaps covered.
        let (made, order, input_order) = fit(false).or_else(|_| fit(true))?;
        let mut fitted = HashMap::new();
        for l in &made.faces[0].loops {
            if let Loop::Edges { edges } = l {
                for usage in edges {
                    let key = (order.edges[usage.edge as usize], usage.forward);
                    if fitted.insert(key, usage).is_some() {
                        return Err("kernel trim returned a repeated oriented edge use".into());
                    }
                }
            }
        }
        for (_, l, i) in bare {
            let (l, i) = (l as usize, i as usize);
            let usage = &loops[l][i];
            let key = (input_order.edges[usage.edge as usize], usage.forward);
            let fitted = fitted
                .get(&key)
                .ok_or_else(|| format!("kernel trim lost edge use {l}/{i}"))?;
            let from = made.edges[fitted.edge as usize].interval;
            let to = record.edges[usage.edge as usize].interval;
            let mut pcurve = fitted.pcurve.clone();
            if from != to {
                let (Curve2::Spline { knots, .. } | Curve2::RationalSpline { knots, .. }) =
                    &mut pcurve;
                let scale = (to[1] - to[0]) / (from[1] - from[0]);
                for knot in knots {
                    *knot = if *knot == from[1] {
                        to[1]
                    } else {
                        to[0] + (*knot - from[0]) * scale
                    };
                }
            }
            result[l][i] = pcurve;
        }
        Ok(result)
    }
}
