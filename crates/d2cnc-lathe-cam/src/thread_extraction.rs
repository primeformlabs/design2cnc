//! Geometry-first configuration evidence, never a machining certificate.
//!
//! Uses the existing helical-edge detector and independent trimmed B-rep ray sections.
//! Sampling establishes configuration estimates, not a global error bound or a thread
//! standard. Unknown properties carry reasons instead of single-start/default guesses.
//! Ported 1:1 from `lathe_cam/thread_extraction.py`.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_classifier::boundary_extent::boundary_interval;
use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_np::{
    norm, np_cross, np_diff, np_dot, np_interp, np_linspace, np_max, np_mean, np_median, np_min,
    np_polyfit, np_ptp, np_roll, np_unwrap, rfft_abs,
};
use sc_occ::gp::{gp_Dir, gp_Lin, gp_Pnt, gp_Vec};
use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
use sc_occ::IntCurvesFace::IntCurvesFace_ShapeIntersector;
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED};
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::{TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape};
use sc_occ::TopoDS::topods;
use sc_py::{
    py_round, py_round0, py_sha256_hex, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::thread_geometry::detect_modeled_threads;

pub const VERSION: &str = "thread-evidence/v1";

// Two same-side hits of one ray closer than this are one boundary: a crest or root face that overlaps the flank by a
// CAD trim tolerance (d2o#1309). Farther apart, the hits stay ambiguous.
pub const SLIVER_TOL_MM: f64 = 0.015;

// step-classifier#290: the axial profile of a thread that a radial ray crosses more than once (undercut flanks).
pub const AXIAL_RADIUS_FRACTIONS: [f64; 3] = [0.25, 0.5, 0.75];
pub const AXIAL_ANGLES: usize = 8;
pub const AXIAL_REPEAT_TOL_MM: f64 = 0.015;

fn vec3_field(edge: &JsonMap<String, Value>, key: &str) -> [f64; 3] {
    let arr = edge
        .get(key)
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    [
        arr.first().and_then(Value::as_f64).unwrap_or(0.0),
        arr.get(1).and_then(Value::as_f64).unwrap_or(0.0),
        arr.get(2).and_then(Value::as_f64).unwrap_or(0.0),
    ]
}

fn f64_field(edge: &JsonMap<String, Value>, key: &str) -> f64 {
    edge.get(key).and_then(Value::as_f64).unwrap_or(0.0)
}

fn str_field<'a>(edge: &'a JsonMap<String, Value>, key: &str) -> &'a str {
    edge.get(key).and_then(Value::as_str).unwrap_or("")
}

fn face_id_set(edge: &JsonMap<String, Value>) -> BTreeSet<i64> {
    edge.get("face_ids")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default()
}

fn orthonormal_uv(d: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let mut min_idx = 0usize;
    let mut min_abs = d[0].abs();
    for i in 1..3 {
        if d[i].abs() < min_abs {
            min_abs = d[i].abs();
            min_idx = i;
        }
    }
    let mut e = [0.0; 3];
    e[min_idx] = 1.0;
    let u_raw = np_cross(d, e);
    let u_norm = norm(&u_raw);
    let u = [u_raw[0] / u_norm, u_raw[1] / u_norm, u_raw[2] / u_norm];
    let v = np_cross(d, u);
    (u, v)
}

// py: lathe_cam/thread_extraction.py::property_value @ 4690d4cc3d44
pub fn property_value(
    value: Option<Value>,
    reason: &str,
    method: &str,
    confidence: &str,
    evidence: Option<JsonMap<String, Value>>,
    uncertainty: Option<Value>,
) -> JsonMap<String, Value> {
    let val = value.unwrap_or(Value::Null);
    let is_some = !val.is_null();
    let mut out = JsonMap::new();
    out.insert("value".to_string(), val);
    out.insert(
        "status".to_string(),
        Value::String(if is_some { "measured" } else { "unknown" }.to_string()),
    );
    out.insert(
        "confidence".to_string(),
        Value::String(if is_some { confidence } else { "unknown" }.to_string()),
    );
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    out.insert("method".to_string(), Value::String(method.to_string()));
    out.insert(
        "evidence".to_string(),
        Value::Object(evidence.unwrap_or_default()),
    );
    out.insert(
        "uncertainty".to_string(),
        uncertainty.unwrap_or(Value::Null),
    );
    out
}

// py: lathe_cam/thread_extraction.py::_groups @ 8c814f4de7c7
pub fn _groups(edges: &[JsonMap<String, Value>]) -> Vec<Vec<JsonMap<String, Value>>> {
    // Group connected flanks and overlapping equal-radius starts, never by filename.
    let mut groups: Vec<Vec<JsonMap<String, Value>>> = Vec::new();
    for edge in edges {
        let e_dir = vec3_field(edge, "axis_direction");
        let e_orig = vec3_field(edge, "axis_origin");
        let e_zmin = f64_field(edge, "z_min_mm");
        let e_zmax = f64_field(edge, "z_max_mm");
        let e_rad = f64_field(edge, "radius_mm");
        let e_lead = f64_field(edge, "measured_lead_mm");
        let e_side = str_field(edge, "side");
        let e_faces = face_id_set(edge);

        let mut matching_pos: Vec<usize> = Vec::new();
        for (gpos, group) in groups.iter().enumerate() {
            for other in group {
                let o_dir = vec3_field(other, "axis_direction");
                let o_orig = vec3_field(other, "axis_origin");
                let diff_d = [
                    e_dir[0] - o_dir[0],
                    e_dir[1] - o_dir[1],
                    e_dir[2] - o_dir[2],
                ];
                let diff_o = [
                    e_orig[0] - o_orig[0],
                    e_orig[1] - o_orig[1],
                    e_orig[2] - o_orig[2],
                ];
                let same_axis = norm(&diff_d) < 1e-5 && norm(&np_cross(diff_o, e_dir)) < 0.01;
                let overlap = e_zmax.min(f64_field(other, "z_max_mm"))
                    - e_zmin.max(f64_field(other, "z_min_mm"));
                let o_faces = face_id_set(other);
                let linked = !e_faces.is_disjoint(&o_faces);
                if same_axis
                    && e_side == str_field(other, "side")
                    && (linked
                        || (overlap > 0.1
                            && (e_rad - f64_field(other, "radius_mm")).abs() < 0.01
                            && (e_lead - f64_field(other, "measured_lead_mm")).abs() < 0.01))
                {
                    matching_pos.push(gpos);
                    break;
                }
            }
        }
        let mut merged = vec![edge.clone()];
        for &gpos in &matching_pos {
            merged.extend(groups[gpos].iter().cloned());
        }
        for &gpos in matching_pos.iter().rev() {
            groups.remove(gpos);
        }
        groups.push(merged);
    }

    // One thread that a cross hole or a flat interrupts (link_interrupted_threads, step-classifier#218).
    let mut linked: IndexMap<String, Vec<JsonMap<String, Value>>> = IndexMap::new();
    for (gid, group) in groups.into_iter().enumerate() {
        let key = group
            .iter()
            .find_map(|e| {
                e.get("interrupted_thread_id")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .map(ToString::to_string)
            })
            .unwrap_or_else(|| format!("__group_{gid}"));
        linked.entry(key).or_default().extend(group);
    }
    let mut out: Vec<Vec<JsonMap<String, Value>>> = linked.into_values().collect();
    out.sort_by(|a, b| {
        let sa = str_field(&a[0], "side");
        let sb = str_field(&b[0], "side");
        let za = a
            .iter()
            .map(|e| f64_field(e, "z_min_mm"))
            .fold(f64::INFINITY, f64::min);
        let zb = b
            .iter()
            .map(|e| f64_field(e, "z_min_mm"))
            .fold(f64::INFINITY, f64::min);
        let ra = f64_field(&a[0], "radius_mm");
        let rb = f64_field(&b[0], "radius_mm");
        sa.cmp(sb)
            .then_with(|| PyFloat(za).cmp(&PyFloat(zb)))
            .then_with(|| PyFloat(ra).cmp(&PyFloat(rb)))
    });
    out
}

// py: lathe_cam/thread_extraction.py::_segments @ d119f120d9aa
pub fn _segments(group: &[JsonMap<String, Value>]) -> Vec<[f64; 2]> {
    // The axial intervals of the helical edges of a group: two or more when an interruption splits it.
    let mut intervals: Vec<(f64, f64)> = group
        .iter()
        .map(|e| (f64_field(e, "z_min_mm"), f64_field(e, "z_max_mm")))
        .collect();
    intervals.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    let mut out: Vec<[f64; 2]> = Vec::new();
    for (lo, hi) in intervals {
        if let Some(last) = out.last_mut() {
            if lo <= last[1] + 1e-6 {
                last[1] = last[1].max(hi);
                continue;
            }
        }
        out.push([lo, hi]);
    }
    out
}

// py: lathe_cam/thread_extraction.py::_clean @ edf30f1ad9c7
pub fn _clean(lo: f64, hi: f64, excluded: &[[f64; 2]]) -> Vec<[f64; 2]> {
    // The parts of [lo, hi] outside the excluded intervals, longest first.
    let mut parts: Vec<[f64; 2]> = vec![[lo, hi]];
    for &[a, b] in excluded {
        let mut next: Vec<[f64; 2]> = Vec::new();
        for p in parts {
            let left = [p[0], p[1].min(a)];
            if left[1] > left[0] {
                next.push(left);
            }
            let right = [p[0].max(b), p[1]];
            if right[1] > right[0] {
                next.push(right);
            }
        }
        parts = next;
    }
    parts.sort_by(|a, b| (a[0] - a[1]).total_cmp(&(b[0] - b[1])));
    parts
}

// py: lathe_cam/thread_extraction.py::link_interrupted_threads @ b461eee022e2
pub fn link_interrupted_threads(
    geometry: &StepGeometry,
    edges: &mut [JsonMap<String, Value>],
) -> ScResult<()> {
    // One thread that a cross hole or a flat interrupts (step-classifier#218).
    let groups = _groups(edges);
    if groups.len() < 2 {
        return Ok(());
    }
    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut neighbours: BTreeMap<i64, BTreeSet<i64>> =
        faces.keys().map(|&i| (i, BTreeSet::new())).collect();
    for &(a, b) in &geometry.face_adjacency {
        if let Some(s) = neighbours.get_mut(&a) {
            s.insert(b);
        }
        if let Some(s) = neighbours.get_mut(&b) {
            s.insert(a);
        }
    }

    let frame = |group: &[JsonMap<String, Value>]| -> ([f64; 3], [f64; 3]) {
        let raw = vec3_field(&group[0], "axis_direction");
        let n = norm(&raw);
        let dir = [raw[0] / n, raw[1] / n, raw[2] / n];
        (dir, vec3_field(&group[0], "axis_origin"))
    };
    let coaxial = |face: &FaceFeature, direction: [f64; 3], origin: [f64; 3]| -> bool {
        let (Some(fd), Some(fo)) = (face.axis_direction, face.axis_origin) else {
            return false;
        };
        let fd_a = [fd.0, fd.1, fd.2];
        if np_dot(&fd_a, &direction).abs() < 1.0 - 1e-7 {
            return false;
        }
        let sub = [fo.0 - origin[0], fo.1 - origin[1], fo.2 - origin[2]];
        norm(&np_cross(sub, direction)) < 1e-5
    };
    let turned = |face: &FaceFeature, direction: [f64; 3], origin: [f64; 3]| -> bool {
        if face.surface_type == "plane" {
            return face
                .normal
                .is_some_and(|n| np_dot(&[n.0, n.1, n.2], &direction).abs() > 1.0 - 1e-7);
        }
        matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus")
            && coaxial(face, direction, origin)
    };
    let span = |face: &FaceFeature, direction: [f64; 3], origin: [f64; 3]| -> Option<[f64; 2]> {
        let values = boundary_interval(
            geometry,
            (direction[0], direction[1], direction[2]),
            Some(face),
        )?;
        let base = np_dot(&origin, &direction);
        Some([values.0 - base, values.1 - base])
    };
    let lead_of = |group: &[JsonMap<String, Value>]| -> f64 {
        let vals: Vec<f64> = group
            .iter()
            .map(|e| f64_field(e, "signed_lead_mm"))
            .collect();
        np_mean(&vals)
    };
    let radii_of = |group: &[JsonMap<String, Value>]| -> Vec<PyFloat> {
        let set: BTreeSet<PyFloat> = group
            .iter()
            .map(|e| PyFloat(py_round(f64_field(e, "radius_mm"), 2)))
            .collect();
        set.into_iter().collect()
    };

    let mut parent: Vec<usize> = (0..groups.len()).collect();
    let root = |parent: &[usize], mut i: usize| -> usize {
        while parent[i] != i {
            i = parent[i];
        }
        i
    };
    let mut found: IndexMap<(usize, usize), Vec<(i64, [f64; 2])>> = IndexMap::new();

    for i in 0..groups.len() {
        for j in (i + 1)..groups.len() {
            let a = &groups[i];
            let b = &groups[j];
            let (da, oa) = frame(a);
            let (db, ob) = frame(b);
            let side_a = str_field(&a[0], "side");
            let side_b = str_field(&b[0], "side");
            let diff_d = [da[0] - db[0], da[1] - db[1], da[2] - db[2]];
            let diff_o = [ob[0] - oa[0], ob[1] - oa[1], ob[2] - oa[2]];
            let la = lead_of(a);
            let lb = lead_of(b);
            if !matches!(side_a, "external" | "internal")
                || side_a != side_b
                || norm(&diff_d) > 1e-5
                || norm(&np_cross(diff_o, da)) > 0.01
                || (la - lb).abs() > (0.005_f64).max(la.abs() * 0.002)
                || radii_of(a) != radii_of(b)
            {
                continue;
            }
            let za_min = a
                .iter()
                .map(|e| f64_field(e, "z_min_mm"))
                .fold(f64::INFINITY, f64::min);
            let zb_min = b
                .iter()
                .map(|e| f64_field(e, "z_min_mm"))
                .fold(f64::INFINITY, f64::min);
            let (first, second) = if za_min <= zb_min { (a, b) } else { (b, a) };
            let gap_lo = first
                .iter()
                .map(|e| f64_field(e, "z_max_mm"))
                .fold(f64::NEG_INFINITY, f64::max);
            let gap_hi = second
                .iter()
                .map(|e| f64_field(e, "z_min_mm"))
                .fold(f64::INFINITY, f64::min);
            if gap_hi <= gap_lo {
                continue;
            }
            let fa: BTreeSet<i64> = first.iter().flat_map(face_id_set).collect();
            let fb: BTreeSet<i64> = second.iter().flat_map(face_id_set).collect();
            let na: BTreeSet<i64> = fa
                .iter()
                .flat_map(|x| {
                    neighbours
                        .get(x)
                        .into_iter()
                        .flat_map(|s| s.iter().copied())
                })
                .collect();
            let nb: BTreeSet<i64> = fb
                .iter()
                .flat_map(|x| {
                    neighbours
                        .get(x)
                        .into_iter()
                        .flat_map(|s| s.iter().copied())
                })
                .collect();
            let mut between: Vec<(i64, [f64; 2])> = Vec::new();
            for &f in na.intersection(&nb) {
                let face = faces[&f];
                let extent = if turned(face, da, oa) {
                    None
                } else {
                    span(face, da, oa)
                };
                if let Some(ext) = extent {
                    if ext[0] <= gap_lo + 1e-6 && ext[1] >= gap_hi - 1e-6 {
                        between.push((f, ext));
                    }
                }
            }
            if between.is_empty() {
                continue;
            }
            // The same helix on both sides: a shift of whole leads at the same angle maps one onto the other.
            let mut combined: Vec<JsonMap<String, Value>> = first.clone();
            combined.extend(second.iter().cloned());
            let mut sampler = _Sections::__init__(geometry, &combined)?;
            let step = la.abs();
            let first_segs = _segments(first);
            let last_first = *first_segs.last().unwrap();
            let excl: Vec<[f64; 2]> = between.iter().map(|&(_, x)| x).collect();
            let cleaned = _clean(last_first[0], last_first[1], &excl);
            if cleaned.is_empty() {
                continue;
            }
            let za = np_mean(&cleaned[0]);
            let second_segs = _segments(second);
            let zb_mid = np_mean(&second_segs[0]);
            let zb = za + (py_round0((zb_mid - za) / step)? as f64) * step;
            let thetas = np_linspace(0.113, 2.0 * PI + 0.113, 16, false);
            let mut pairs: Vec<((f64, f64), (f64, f64))> = Vec::new();
            for t in thetas {
                if let (Some(p), Some(q)) = (sampler.at(za, t)?, sampler.at(zb, t)?) {
                    pairs.push((p, q));
                }
            }
            let max_diff = pairs
                .iter()
                .map(|(p, q)| (p.0 - q.0).abs())
                .fold(0.0_f64, f64::max);
            if pairs.len() < 8 || max_diff > 0.015 {
                continue;
            }
            let rj = root(&parent, j);
            let ri = root(&parent, i);
            parent[rj] = ri;
            found.insert((i, j), between);
        }
    }

    let mut components: IndexMap<usize, Vec<usize>> = IndexMap::new();
    for i in 0..groups.len() {
        components.entry(root(&parent, i)).or_default().push(i);
    }
    for members in components.values() {
        if members.len() < 2 {
            continue;
        }
        let member_set: BTreeSet<usize> = members.iter().copied().collect();
        let group: Vec<JsonMap<String, Value>> = members
            .iter()
            .flat_map(|&gi| groups[gi].iter().cloned())
            .collect();
        let group_edge_ids: BTreeSet<i64> = group
            .iter()
            .filter_map(|e| e.get("edge_id").and_then(Value::as_i64))
            .collect();
        let (direction, origin) = frame(&group);
        let mut interruptions: IndexMap<i64, [f64; 2]> = IndexMap::new();
        for (&(i, _j), items) in &found {
            if member_set.contains(&i) {
                for &(f, x) in items {
                    interruptions.insert(f, x);
                }
            }
        }
        let owned: BTreeSet<i64> = group.iter().flat_map(face_id_set).collect();
        let rmin = group
            .iter()
            .map(|e| f64_field(e, "radius_mm"))
            .fold(f64::INFINITY, f64::min);
        let rmax = group
            .iter()
            .map(|e| f64_field(e, "radius_mm"))
            .fold(f64::NEG_INFINITY, f64::max);
        let abs_lead = lead_of(&group).abs();
        let lo = interruptions
            .values()
            .map(|x| x[0])
            .fold(f64::INFINITY, f64::min)
            - abs_lead;
        let hi = interruptions
            .values()
            .map(|x| x[1])
            .fold(f64::NEG_INFINITY, f64::max)
            + abs_lead;
        let inter_set: BTreeSet<i64> = interruptions.keys().copied().collect();
        let mut fragments: BTreeSet<i64> = BTreeSet::new();
        let mut frontier: BTreeSet<i64> = inter_set.union(&owned).copied().collect();
        while !frontier.is_empty() {
            let mut near: BTreeSet<i64> = BTreeSet::new();
            for &x in &frontier {
                if let Some(ns) = neighbours.get(&x) {
                    for &n in ns {
                        if !owned.contains(&n) && !inter_set.contains(&n) && !fragments.contains(&n)
                        {
                            near.insert(n);
                        }
                    }
                }
            }
            frontier.clear();
            for f in near {
                let face = faces[&f];
                let thread_face = face.surface_type == "bspline"
                    || (face.surface_type == "cylinder"
                        && coaxial(face, direction, origin)
                        && face
                            .radius
                            .is_some_and(|r| rmin - 0.01 <= r && r <= rmax + 0.01));
                let extent = if thread_face {
                    span(face, direction, origin)
                } else {
                    None
                };
                if let Some(ext) = extent {
                    if lo - 1e-6 <= ext[0] && ext[1] <= hi + 1e-6 {
                        fragments.insert(f);
                        frontier.insert(f);
                    }
                }
            }
        }
        let min_eid = group
            .iter()
            .filter_map(|e| e.get("edge_id").and_then(Value::as_i64))
            .min()
            .unwrap_or(0);
        let key = format!("interrupted-{min_eid}");
        let inter_ids: Vec<Value> = inter_set.iter().copied().map(Value::from).collect();
        let inter_ranges: Vec<Value> = interruptions
            .values()
            .map(|x| Value::Array(vec![Value::from(x[0]), Value::from(x[1])]))
            .collect();
        let frag_ids: Vec<Value> = fragments.iter().copied().map(Value::from).collect();
        for edge in edges.iter_mut() {
            if edge
                .get("edge_id")
                .and_then(Value::as_i64)
                .is_some_and(|eid| group_edge_ids.contains(&eid))
            {
                edge.insert(
                    "interrupted_thread_id".to_string(),
                    Value::String(key.clone()),
                );
                edge.insert(
                    "interruption_face_ids".to_string(),
                    Value::Array(inter_ids.clone()),
                );
                edge.insert(
                    "interruption_ranges_mm".to_string(),
                    Value::Array(inter_ranges.clone()),
                );
                edge.insert(
                    "fragment_face_ids".to_string(),
                    Value::Array(frag_ids.clone()),
                );
            }
        }
    }
    Ok(())
}

pub struct _Sections {
    pub intersector: IntCurvesFace_ShapeIntersector,
    pub origin: [f64; 3],
    pub direction: [f64; 3],
    pub u: [f64; 3],
    pub v: [f64; 3],
    pub side: String,
    pub radii: Vec<f64>,
    pub lead: f64,
    pub faces_seen: BTreeSet<i64>,
    pub cylinder_ids: BTreeSet<i64>,
    pub faces: TopTools_IndexedMapOfShape,
}

impl _Sections {
    // py: lathe_cam/thread_extraction.py::_Sections.__init__ @ 537933a6e2a0
    pub fn __init__(geometry: &StepGeometry, group: &[JsonMap<String, Value>]) -> ScResult<Self> {
        let shape = geometry
            .shape_ref()
            .ok_or_else(|| ScError::ValueError("geometry shape missing".to_string()))?;
        let mut intersector = IntCurvesFace_ShapeIntersector::new();
        intersector
            .Load(shape, 1e-7)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let origin = vec3_field(&group[0], "axis_origin");
        let raw_dir = vec3_field(&group[0], "axis_direction");
        let dn = norm(&raw_dir);
        let direction = [raw_dir[0] / dn, raw_dir[1] / dn, raw_dir[2] / dn];
        let (u, v) = orthonormal_uv(direction);
        let side = str_field(&group[0], "side").to_string();
        let radii: Vec<f64> = group.iter().map(|e| f64_field(e, "radius_mm")).collect();
        let leads: Vec<f64> = group
            .iter()
            .map(|e| f64_field(e, "measured_lead_mm"))
            .collect();
        let lead = np_median(&leads);
        // Scope the intersector to faces whose 3D bounds overlap this thread group's full ray
        // sampling cylinder (`[z_lo - 2.5*lead, z_hi + 2.5*lead]`, radius `<= max_r + 2.5*lead`)
        // plus every face explicitly belonging to the thread group. This is conservative for every
        // radial/axial ray in `_Sections::at` and `_axial_profile` while excluding distant features.
        let z_lo = group
            .iter()
            .map(|e| f64_field(e, "z_min_mm"))
            .fold(f64::INFINITY, f64::min);
        let z_hi = group
            .iter()
            .map(|e| f64_field(e, "z_max_mm"))
            .fold(f64::NEG_INFINITY, f64::max);
        let max_r = radii.iter().copied().fold(0.0_f64, f64::max);
        if z_lo.is_finite() && z_hi.is_finite() && lead.is_finite() && max_r.is_finite() {
            let z_pad = (lead.abs() * 2.5).max(1.0);
            let r_env = max_r + z_pad;
            let za = z_lo - z_pad;
            let zb = z_hi + z_pad;
            let mut env_min = [0.0_f64; 3];
            let mut env_max = [0.0_f64; 3];
            for k in 0..3 {
                let pa = origin[k] + za * direction[k];
                let pb = origin[k] + zb * direction[k];
                let r_k = r_env * (1.0 - direction[k] * direction[k]).max(0.0).sqrt() + 0.5;
                env_min[k] = pa.min(pb) - r_k;
                env_max[k] = pa.max(pb) + r_k;
            }
            let mut keep_faces: BTreeSet<i64> = group.iter().flat_map(face_id_set).collect();
            for e in group {
                for key in ["interruption_face_ids", "fragment_face_ids"] {
                    if let Some(arr) = e.get(key).and_then(Value::as_array) {
                        for v in arr {
                            if let Some(id) = v.as_i64() {
                                keep_faces.insert(id);
                            }
                        }
                    }
                }
            }
            intersector.retain_faces_in_world_bounds(env_min, env_max, &keep_faces);
        }
        let cylinder_ids: BTreeSet<i64> = geometry
            .face_features
            .iter()
            .filter(|f| f.surface_type == "cylinder")
            .map(|f| f.index)
            .collect();
        let mut faces = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        Ok(Self {
            intersector,
            origin,
            direction,
            u,
            v,
            side,
            radii,
            lead,
            faces_seen: BTreeSet::new(),
            cylinder_ids,
            faces,
        })
    }

    // py: lathe_cam/thread_extraction.py::_Sections.at @ 7ed514b4846a
    pub fn at(&mut self, z: f64, theta: f64) -> ScResult<Option<(f64, f64)>> {
        let (ct, st) = (theta.cos(), theta.sin());
        let radial = [
            ct * self.u[0] + st * self.v[0],
            ct * self.u[1] + st * self.v[1],
            ct * self.u[2] + st * self.v[2],
        ];
        let origin = [
            self.origin[0] + z * self.direction[0],
            self.origin[1] + z * self.direction[1],
            self.origin[2] + z * self.direction[2],
        ];
        let min_r = self.radii.iter().copied().fold(f64::INFINITY, f64::min);
        let max_r = self.radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let dir = gp_Dir::new(radial[0], radial[1], radial[2])
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let lin = gp_Lin::new(&gp_Pnt::new(origin[0], origin[1], origin[2]), &dir);
        self.intersector
            .Perform(&lin, (min_r - self.lead).max(0.0), max_r + self.lead)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !self.intersector.IsDone() {
            return Ok(None);
        }
        let mut hits: Vec<(f64, f64, i64)> = Vec::new();
        for k in 1..=self.intersector.NbPnt() {
            let face = self
                .intersector
                .Face(k)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let mut point = gp_Pnt::new(0.0, 0.0, 0.0);
            let mut du = gp_Vec::new(0.0, 0.0, 0.0);
            let mut dv = gp_Vec::new(0.0, 0.0, 0.0);
            let surf = BRepAdaptor_Surface::new(&face)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            surf.D1(
                self.intersector.UParameter(k),
                self.intersector.VParameter(k),
                &mut point,
                &mut du,
                &mut dv,
            )
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let normal = du.Crossed(&dv);
            let flip = if face.Orientation() == TopAbs_REVERSED {
                -1.0
            } else {
                1.0
            };
            let n = [flip * normal.X(), flip * normal.Y(), flip * normal.Z()];
            let nr = np_dot(&n, &radial);
            if nr.abs() < 1e-9 {
                continue;
            }
            if (nr < 0.0) != (self.side == "internal") {
                continue;
            }
            let fid = i64::from(self.faces.FindIndex(&face) - 1);
            hits.push((
                self.intersector.WParameter(k),
                -np_dot(&n, &self.direction) / nr,
                fid,
            ));
        }
        // Duplicates at seams are harmless; multiple distinct same-side surfaces
        // in the search band are ambiguous, not a nearest-surface guess.
        // Two hits within 0.1 micrometre are one point: a ray through a sharp crest edge touches both flanks.
        if hits.is_empty() {
            return Ok(None);
        }
        let min_w = hits.iter().map(|h| h.0).fold(f64::INFINITY, f64::min);
        let max_w = hits.iter().map(|h| h.0).fold(f64::NEG_INFINITY, f64::max);
        let spread = max_w - min_w;
        if spread > 1e-4 {
            // A narrow crest or root face that the CAD model trims a few micrometres past the flank (d2o#1309):
            // the boundary is that cylinder face, the outermost hit of an external thread, the innermost of an
            // internal thread. Other distinct hits stay ambiguous.
            let envelope = if self.side == "external" {
                sc_py::py_max_by_key(hits.iter().copied(), |h| sc_py::PyFloat(h.0)).unwrap()
            } else {
                hits.iter()
                    .copied()
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .unwrap()
            };
            if spread > SLIVER_TOL_MM || !self.cylinder_ids.contains(&envelope.2) {
                return Ok(None);
            }
            for h in &hits {
                self.faces_seen.insert(h.2);
            }
            return Ok(Some((envelope.0, envelope.1)));
        }
        for h in &hits {
            self.faces_seen.insert(h.2);
        }
        Ok(Some((hits[0].0, hits[0].1)))
    }

    // py: lathe_cam/thread_extraction.py::_Sections.line_hits @ da4c209fe7e2
    pub fn line_hits(
        &mut self,
        point: [f64; 3],
        direction: [f64; 3],
        lo: f64,
        hi: f64,
    ) -> ScResult<Option<Vec<(f64, [f64; 3], i64)>>> {
        // All intersections of one line with the solid, sorted: (parameter, unit outward normal, face id).
        let dir = gp_Dir::new(direction[0], direction[1], direction[2])
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let lin = gp_Lin::new(&gp_Pnt::new(point[0], point[1], point[2]), &dir);
        self.intersector
            .Perform(&lin, lo, hi)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !self.intersector.IsDone() {
            return Ok(None);
        }
        let mut hits: Vec<(f64, [f64; 3], i64)> = Vec::new();
        for k in 1..=self.intersector.NbPnt() {
            let face = self
                .intersector
                .Face(k)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let mut point3 = gp_Pnt::new(0.0, 0.0, 0.0);
            let mut du = gp_Vec::new(0.0, 0.0, 0.0);
            let mut dv = gp_Vec::new(0.0, 0.0, 0.0);
            let surf = BRepAdaptor_Surface::new(&face)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            surf.D1(
                self.intersector.UParameter(k),
                self.intersector.VParameter(k),
                &mut point3,
                &mut du,
                &mut dv,
            )
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let normal = du.Crossed(&dv);
            let flip = if face.Orientation() == TopAbs_REVERSED {
                -1.0
            } else {
                1.0
            };
            let n = [flip * normal.X(), flip * normal.Y(), flip * normal.Z()];
            let nn = norm(&n).max(1e-12);
            let fid = i64::from(self.faces.FindIndex(&face) - 1);
            hits.push((
                self.intersector.WParameter(k),
                [n[0] / nn, n[1] / nn, n[2] / nn],
                fid,
            ));
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        Ok(Some(hits))
    }
}

// py: lathe_cam/thread_extraction.py::_axial_profile @ 45e0e55617bc
pub fn _axial_profile(
    sampler: &mut _Sections,
    group: &[JsonMap<String, Value>],
    signed_lead: f64,
) -> ScResult<JsonMap<String, Value>> {
    // The thread profile from rays parallel to the axis.
    let face_ids: BTreeSet<i64> = group.iter().flat_map(face_id_set).collect();
    let lead = signed_lead.abs();
    let lo = group
        .iter()
        .map(|e| f64_field(e, "z_min_mm"))
        .fold(f64::INFINITY, f64::min);
    let hi = group
        .iter()
        .map(|e| f64_field(e, "z_max_mm"))
        .fold(f64::NEG_INFINITY, f64::max);
    // The interior, away from the partial end turns.
    let (a, b) = (lo + lead, hi - lead);
    if b - a < 2.0 * lead {
        return Err(ScError::ValueError(
            "Less than two leads of interior thread; the axial profile is not established."
                .to_string(),
        ));
    }
    let u = sampler.u;
    let v = sampler.v;
    let origin = sampler.origin;
    let direction = sampler.direction;
    let min_sr = sampler.radii.iter().copied().fold(f64::INFINITY, f64::min);
    let max_sr = sampler
        .radii
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    let radial_at = |theta: f64| -> [f64; 3] {
        let (ct, st) = (theta.cos(), theta.sin());
        [
            ct * u[0] + st * v[0],
            ct * u[1] + st * v[1],
            ct * u[2] + st * v[2],
        ]
    };

    let mut radii: Vec<f64> = Vec::new();
    for z in np_linspace(a, b, 9, true) {
        let pt = [
            origin[0] + z * direction[0],
            origin[1] + z * direction[1],
            origin[2] + z * direction[2],
        ];
        for theta in np_linspace(0.137, 2.0 * PI + 0.137, 24, false) {
            let hits = sampler
                .line_hits(
                    pt,
                    radial_at(theta),
                    (min_sr - lead).max(0.0),
                    max_sr + lead,
                )?
                .unwrap_or_default();
            let on: Vec<f64> = hits
                .iter()
                .filter(|h| face_ids.contains(&h.2))
                .map(|h| h.0)
                .collect();
            if on.is_empty() {
                return Err(ScError::ValueError(
                    "A radial ray of the axial profile check meets no thread face.".to_string(),
                ));
            }
            radii.extend(on);
        }
    }
    let inner = np_min(&radii);
    let outer = np_max(&radii);
    if outer - inner < 0.05 {
        return Err(ScError::ValueError(
            "The thread depth is too small for the axial profile check.".to_string(),
        ));
    }
    // The crest is at the outer radius of an external thread, at the inner radius of an internal thread.
    let toward_crest = if sampler.side == "external" {
        1.0
    } else {
        -1.0
    };
    let theta0 = 0.417;
    let mut rays: BTreeMap<(usize, usize), Vec<(f64, f64)>> = BTreeMap::new();
    for j in 0..AXIAL_ANGLES {
        let theta = theta0 + 2.0 * PI * (j as f64) / (AXIAL_ANGLES as f64);
        let rad = radial_at(theta);
        for (fi, &f) in AXIAL_RADIUS_FRACTIONS.iter().enumerate() {
            let r = inner + f * (outer - inner);
            let start = [
                origin[0] + (lo - lead) * direction[0] + r * rad[0],
                origin[1] + (lo - lead) * direction[1] + r * rad[1],
                origin[2] + (lo - lead) * direction[2] + r * rad[2],
            ];
            let Some(hits) = sampler.line_hits(start, direction, 0.0, hi - lo + 2.0 * lead)? else {
                return Err(ScError::ValueError(
                    "An axial ray of the thread profile failed.".to_string(),
                ));
            };
            let mut crossings: Vec<(f64, bool)> = Vec::new();
            for (w, n, fid) in hits {
                let z = lo - lead + w;
                if !(a <= z && z <= b) || !face_ids.contains(&fid) {
                    continue;
                }
                let leaves = np_dot(&n, &direction) > 0.0;
                // A ray through a face edge meets both faces at one point.
                if let Some(&(prev_z, prev_leaves)) = crossings.last() {
                    if (prev_z - z).abs() < 1e-6 && prev_leaves == leaves {
                        continue;
                    }
                }
                crossings.push((z, leaves));
            }
            while crossings.first().is_some_and(|c| !c.1) {
                crossings.remove(0);
            }
            while crossings.last().is_some_and(|c| c.1) {
                crossings.pop();
            }
            if crossings.len() < 4
                || crossings
                    .iter()
                    .enumerate()
                    .any(|(k, c)| c.1 != (k % 2 == 0))
            {
                return Err(ScError::ValueError(
                    "An axial ray of the thread does not alternate between material and groove."
                        .to_string(),
                ));
            }
            // Each groove: the flank where the ray leaves the material, then the flank where it enters again.
            let grooves: Vec<(f64, f64)> = crossings
                .chunks_exact(2)
                .map(|c| (c[0].0, c[1].0))
                .collect();
            rays.insert((j, fi), grooves);
        }
    }

    let mut pitches: Vec<f64> = Vec::new();
    for grooves in rays.values() {
        let lefts: Vec<f64> = grooves.iter().map(|g| g.0).collect();
        let steps = np_diff(&lefts);
        if steps.is_empty() || np_ptp(&steps) > AXIAL_REPEAT_TOL_MM {
            return Err(ScError::ValueError(
                "The grooves along an axial ray do not repeat at one pitch.".to_string(),
            ));
        }
        pitches.extend(steps);
    }
    let pitch = np_median(&pitches);
    let starts = py_round0(lead / pitch)?;
    if !(1..=12).contains(&starts)
        || (lead - (starts as f64) * pitch).abs() > (0.01_f64).max(lead * 0.002)
    {
        return Err(ScError::ValueError(
            "The axial groove pitch does not divide the lead; starts are not established."
                .to_string(),
        ));
    }

    let mut leading_halves: Vec<f64> = Vec::new();
    let mut trailing_halves: Vec<f64> = Vec::new();
    let mut fit_residual = 0.0_f64;
    let mut screw_residual = 0.0_f64;
    let middle_idx = 1usize;
    let r_vals: [f64; 3] = [
        inner + AXIAL_RADIUS_FRACTIONS[0] * (outer - inner),
        inner + AXIAL_RADIUS_FRACTIONS[1] * (outer - inner),
        inner + AXIAL_RADIUS_FRACTIONS[2] * (outer - inner),
    ];
    let ray0_first = rays[&(0, middle_idx)][0].0;

    for j in 0..AXIAL_ANGLES {
        for &(left, right) in &rays[&(j, middle_idx)] {
            let centre = (left + right) / 2.0;
            if !(a + pitch <= centre && centre <= b - pitch) {
                continue; // A groove at the window end can be cut short at another radius.
            }
            let mut walls: Vec<(f64, f64)> = Vec::with_capacity(3);
            for fi in 0..AXIAL_RADIUS_FRACTIONS.len() {
                let groove = *rays[&(j, fi)]
                    .iter()
                    .min_by(|x, y| {
                        let dx = ((x.0 + x.1) / 2.0 - centre).abs();
                        let dy = ((y.0 + y.1) / 2.0 - centre).abs();
                        dx.total_cmp(&dy)
                    })
                    .unwrap();
                if ((groove.0 + groove.1) / 2.0 - centre).abs() > pitch / 4.0 {
                    return Err(ScError::ValueError(
                        "A groove of the axial profile has no match at another radius.".to_string(),
                    ));
                }
                walls.push(groove);
            }
            for (is_leading, sign) in [(true, -1.0_f64), (false, 1.0_f64)] {
                let z_vals: Vec<f64> = walls
                    .iter()
                    .map(|w| if is_leading { w.0 } else { w.1 })
                    .collect();
                let poly = np_polyfit(&r_vals, &z_vals, 1).map_err(ScError::ValueError)?;
                let (slope, intercept) = (poly[0], poly[1]);
                for (&rv, &zv) in r_vals.iter().zip(z_vals.iter()) {
                    fit_residual = fit_residual.max((zv - (slope * rv + intercept)).abs());
                }
                // Positive: the groove widens toward the crest. Negative: an undercut flank.
                let deg = (sign * toward_crest * slope).atan().to_degrees();
                if is_leading {
                    leading_halves.push(deg);
                } else {
                    trailing_halves.push(deg);
                }
            }
        }
        // Screw motion: the grooves at this angle are the grooves at the first angle, moved along the lead.
        let shift = signed_lead * (2.0 * PI * (j as f64) / (AXIAL_ANGLES as f64)) / (2.0 * PI);
        for &(left, _) in &rays[&(j, middle_idx)] {
            let offset = (left - ray0_first - shift).rem_euclid(pitch);
            screw_residual = screw_residual.max(offset.min(pitch - offset));
        }
    }

    let widths: Vec<f64> = rays
        .values()
        .flat_map(|grooves| grooves.iter().map(|&(l, r)| r - l))
        .collect();
    let width_spread = rays
        .values()
        .map(|grooves| {
            let ws: Vec<f64> = grooves.iter().map(|&(l, r)| r - l).collect();
            np_ptp(&ws)
        })
        .fold(0.0_f64, f64::max);
    if fit_residual > 0.01 {
        return Err(ScError::ValueError(
            "The axial profile flanks are not straight.".to_string(),
        ));
    }
    if np_ptp(&leading_halves).max(np_ptp(&trailing_halves)) > 2.0 {
        return Err(ScError::ValueError(
            "The axial profile flank angles vary.".to_string(),
        ));
    }
    if screw_residual > AXIAL_REPEAT_TOL_MM || width_spread > AXIAL_REPEAT_TOL_MM {
        return Err(ScError::ValueError(
            "The axial profile does not repeat along the lead; the profile varies.".to_string(),
        ));
    }
    let leading = np_median(&leading_halves);
    let trailing = np_median(&trailing_halves);

    let mut out = JsonMap::new();
    out.insert(
        "method".to_string(),
        Value::String("axial ray sections".to_string()),
    );
    out.insert("major_diameter_mm".to_string(), Value::from(2.0 * outer));
    out.insert("minor_diameter_mm".to_string(), Value::from(2.0 * inner));
    out.insert("pitch_mm".to_string(), Value::from(lead / (starts as f64)));
    out.insert("starts".to_string(), Value::from(starts));
    out.insert(
        "flank_angle_deg".to_string(),
        Value::from(leading + trailing),
    );
    out.insert(
        "half_angles_deg".to_string(),
        Value::Array(vec![Value::from(leading), Value::from(trailing)]),
    );
    out.insert(
        "undercut".to_string(),
        Value::Bool(leading < 0.0 || trailing < 0.0),
    );
    out.insert(
        "interior_mm".to_string(),
        Value::Array(vec![Value::from(a), Value::from(b)]),
    );
    out.insert(
        "axial_fit_residual_mm".to_string(),
        Value::from(fit_residual),
    );
    out.insert(
        "screw_motion_residual_mm".to_string(),
        Value::from(screw_residual),
    );
    out.insert(
        "groove_width_spread_mm".to_string(),
        Value::from(width_spread),
    );
    out.insert(
        "groove_width_range_mm".to_string(),
        Value::Array(vec![
            Value::from(np_min(&widths)),
            Value::from(np_max(&widths)),
        ]),
    );
    out.insert(
        "radius_fractions".to_string(),
        Value::Array(
            AXIAL_RADIUS_FRACTIONS
                .iter()
                .copied()
                .map(Value::from)
                .collect(),
        ),
    );
    out.insert("angles".to_string(), Value::from(AXIAL_ANGLES as i64));
    Ok(out)
}

// py: lathe_cam/thread_extraction.py::_period_count @ 454019129106
pub fn _period_count(values: &[f64], max_starts: usize) -> (Option<i64>, Option<f64>) {
    // Infer number of repeating lobes, independently of edge count or lead.
    let amplitude = np_ptp(values);
    if amplitude < 0.02 {
        return (None, None);
    }
    let mean = np_mean(values);
    let centered: Vec<f64> = values.iter().map(|&v| v - mean).collect();
    // Fundamental frequency, not the strongest harmonic of an asymmetric profile.
    let spectrum = rfft_abs(&centered);
    let max_spec = np_max(&spectrum);
    let first_sig = spectrum
        .iter()
        .enumerate()
        .skip(1)
        .find(|&(_, &s)| s > max_spec * 0.08)
        .map(|(i, _)| i);
    let Some(count) = first_sig else {
        return (None, None);
    };
    if count > max_starts {
        return (None, None);
    }
    let n = values.len();
    let min_v = np_min(values);
    let rolled = np_roll(values, -1);
    // A once-per-revolution Fourier component does not prove single-start:
    // unevenly spaced/unequal ridges can have that fundamental too. Require the
    // same number of uniformly spaced lobes at several profile heights.
    for fraction in [0.25, 0.5, 0.75] {
        let threshold = min_v + fraction * amplitude;
        let crossings: Vec<usize> = (0..n)
            .filter(|&i| values[i] < threshold && rolled[i] >= threshold)
            .collect();
        if crossings.len() != count {
            return (None, None);
        }
        let mut positions: Vec<f64> = Vec::with_capacity(count + 1);
        for &i in &crossings {
            let next = values[(i + 1) % n];
            positions.push((i as f64) + (threshold - values[i]) / (next - values[i]));
        }
        positions.push(positions[0] + (n as f64));
        let spacing = np_diff(&positions);
        let expected_step = (n as f64) / (count as f64);
        let max_err = spacing
            .iter()
            .map(|&s| (s - expected_step).abs())
            .fold(0.0_f64, f64::max);
        if max_err > (2.0_f64).max(expected_step * 0.02) {
            return (None, None);
        }
    }
    let shift = (n as f64) / (count as f64);
    let query: Vec<f64> = (0..n)
        .map(|i| ((i as f64) + shift).rem_euclid(n as f64))
        .collect();
    let xp: Vec<f64> = (0..=n).map(|i| i as f64).collect();
    let mut fp: Vec<f64> = Vec::with_capacity(n + 1);
    fp.extend_from_slice(values);
    fp.push(values[0]);
    let shifted = np_interp(&query, &xp, &fp);
    let residual = values
        .iter()
        .zip(shifted.iter())
        .map(|(&a, &b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    let accepted = if residual <= (0.015_f64).max(amplitude * 0.025) {
        Some(count as i64)
    } else {
        None
    };
    (accepted, Some(residual))
}

// py: lathe_cam/thread_extraction.py::_boundaries @ b9068ba1f7fc
pub fn _boundaries(
    geometry: &StepGeometry,
    group: &[JsonMap<String, Value>],
    sampler: &_Sections,
) -> ScResult<([f64; 2], Vec<JsonMap<String, Value>>)> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry shape missing".to_string()))?;
    // The edge index of geometry.edge_features (geometry_loader): the edge-to-face map order. A plain edge map
    // has another order when the STEP has loose curves before the solid (d2o#1309).
    let mut edges = TopTools_IndexedDataMapOfShapeListOfShape::new();
    topexp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, &mut edges)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let face_ids: BTreeSet<i64> = group.iter().flat_map(face_id_set).collect();
    let mut zs: Vec<f64> = Vec::new();
    let mut end_edges: Vec<JsonMap<String, Value>> = Vec::new();
    let helix_ids: BTreeSet<i64> = group
        .iter()
        .filter_map(|e| e.get("edge_id").and_then(Value::as_i64))
        .collect();
    let helix_lo = group
        .iter()
        .map(|e| f64_field(e, "z_min_mm"))
        .fold(f64::INFINITY, f64::min);
    let helix_hi = group
        .iter()
        .map(|e| f64_field(e, "z_max_mm"))
        .fold(f64::NEG_INFINITY, f64::max);

    for edge in &geometry.edge_features {
        let shared: Vec<i64> = edge
            .face_ids
            .iter()
            .copied()
            .filter(|fid| face_ids.contains(fid))
            .collect();
        if shared.is_empty() {
            continue;
        }
        let edge_shape = edges
            .FindKey((edge.index + 1) as i32)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let topo_edge =
            topods::Edge(&edge_shape).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let curve =
            BRepAdaptor_Curve::new(&topo_edge).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let ts = np_linspace(curve.FirstParameter(), curve.LastParameter(), 65, true);
        let mut points: Vec<[f64; 3]> = Vec::with_capacity(65);
        let mut z = Vec::with_capacity(65);
        let mut r = Vec::with_capacity(65);
        let mut raw_angles = Vec::with_capacity(65);
        for t in ts {
            let p = curve
                .Value(t)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let pt = [p.X(), p.Y(), p.Z()];
            points.push(pt);
            let rel = [
                pt[0] - sampler.origin[0],
                pt[1] - sampler.origin[1],
                pt[2] - sampler.origin[2],
            ];
            let zi = np_dot(&rel, &sampler.direction);
            let perp = [
                rel[0] - zi * sampler.direction[0],
                rel[1] - zi * sampler.direction[1],
                rel[2] - zi * sampler.direction[2],
            ];
            z.push(zi);
            r.push(norm(&perp));
            raw_angles.push(np_dot(&rel, &sampler.v).atan2(np_dot(&rel, &sampler.u)));
        }
        let z_min = np_min(&z);
        let z_max = np_max(&z);
        if !helix_ids.contains(&edge.index)
            && shared
                .iter()
                .all(|&fid| geometry.face_features[fid as usize].surface_type == "cylinder")
            && (z_min < helix_lo - sampler.lead || z_max > helix_hi + sampler.lead)
        {
            // A crest or root cylinder that is also a plain turned diameter (the thread runs out on it, more than
            // one lead past the helical edges, d2o#1309): only its part along the helical edges bounds the thread.
            for &zi in &z {
                if zi >= helix_lo - 1e-6 && zi <= helix_hi + 1e-6 {
                    zs.push(zi);
                }
            }
            continue;
        }
        zs.extend_from_slice(&z);
        let angles = np_unwrap(&raw_angles);
        let mut short_helix = false;
        if np_ptp(&angles) > 0.1 && np_ptp(&r) < 0.03 {
            if let Ok(fit) = np_polyfit(&angles, &z, 1) {
                let max_res = z
                    .iter()
                    .zip(angles.iter())
                    .map(|(&zi, &ai)| (zi - (fit[0] * ai + fit[1])).abs())
                    .fold(0.0_f64, f64::max);
                short_helix =
                    ((fit[0] * 2.0 * PI).abs() - sampler.lead).abs() < 0.01 && max_res < 0.01;
            }
        }
        if !helix_ids.contains(&edge.index) && !short_helix && np_ptp(&z) < sampler.lead * 1.1 {
            let samples: Vec<Value> = points
                .iter()
                .step_by(4)
                .map(|p| {
                    Value::Array(vec![
                        Value::from(p[0]),
                        Value::from(p[1]),
                        Value::from(p[2]),
                    ])
                })
                .collect();
            let mut row = JsonMap::new();
            row.insert("edge_id".to_string(), Value::from(edge.index));
            row.insert(
                "axial_range_mm".to_string(),
                Value::Array(vec![Value::from(z_min), Value::from(z_max)]),
            );
            row.insert(
                "radial_range_mm".to_string(),
                Value::Array(vec![Value::from(np_min(&r)), Value::from(np_max(&r))]),
            );
            row.insert("samples_world_mm".to_string(), Value::Array(samples));
            end_edges.push(row);
        }
    }
    Ok(([np_min(&zs), np_max(&zs)], end_edges))
}

// py: lathe_cam/thread_extraction.py::extract_thread_configuration @ 20524eeed701
pub fn extract_thread_configuration(
    geometry: &StepGeometry,
    edges: Option<&[JsonMap<String, Value>]>,
    progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    extract_thread_configuration_impl(geometry, edges, progress, false)
}

/// Spindle-frame variant for lathe qualification: skips heavy B-rep section ray-casting on
/// off-axis modeled thread groups (not coaxial with spindle axis `Z` through `(0, 0, 0)`),
/// since lathe qualification routes or rejects them immediately by axis without using section
/// measurements.
pub fn extract_thread_configuration_for_spindle(
    geometry: &StepGeometry,
    edges: Option<&[JsonMap<String, Value>]>,
    progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    extract_thread_configuration_impl(geometry, edges, progress, true)
}

fn extract_thread_configuration_impl(
    geometry: &StepGeometry,
    edges: Option<&[JsonMap<String, Value>]>,
    mut progress: Option<&mut dyn FnMut(&str)>,
    skip_off_axis_sections: bool,
) -> ScResult<JsonMap<String, Value>> {
    let detected;
    let edge_slice: &[JsonMap<String, Value>] = match edges {
        Some(e) => e,
        None => {
            detected = detect_modeled_threads(geometry, false)?;
            &detected
        }
    };
    let groups = _groups(edge_slice);
    let mut regions: Vec<JsonMap<String, Value>> = Vec::new();
    let prop_names = [
        "axis",
        "side",
        "major_diameter_mm",
        "minor_diameter_mm",
        "lead_mm",
        "starts",
        "pitch_mm",
        "handedness",
        "axial_extent_mm",
        "flank_angle_deg",
        "flank_profile",
        "modeled_runout",
        "standard",
        "tolerance_class",
        "full_form_length_mm",
    ];

    for group in &groups {
        if let Some(cb) = progress.as_deref_mut() {
            let msg = format!(
                "Measuring {} thread configuration from B-rep",
                str_field(&group[0], "side")
            );
            cb(&msg);
        }
        let mut props: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        for &k in &prop_names {
            props.insert(
                k.to_string(),
                property_value(
                    None,
                    "Not established by this B-rep extraction.",
                    "",
                    "unknown",
                    None,
                    None,
                ),
            );
        }
        let face_ids: Vec<i64> = group
            .iter()
            .flat_map(face_id_set)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let mut base_evidence = JsonMap::new();
        base_evidence.insert(
            "edge_ids".to_string(),
            Value::Array(
                group
                    .iter()
                    .map(|e| e.get("edge_id").cloned().unwrap_or(Value::Null))
                    .collect(),
            ),
        );
        base_evidence.insert(
            "face_ids".to_string(),
            Value::Array(face_ids.iter().copied().map(Value::from).collect()),
        );

        let set_measured = |props: &mut IndexMap<String, JsonMap<String, Value>>,
                            name: &str,
                            value: Value,
                            reason: &str,
                            method: &str,
                            confidence: &str,
                            extra: Option<JsonMap<String, Value>>,
                            uncertainty: Option<Value>| {
            let mut ev = base_evidence.clone();
            if let Some(ex) = extra {
                for (k, v) in ex {
                    ev.insert(k, v);
                }
            }
            props.insert(
                name.to_string(),
                property_value(
                    Some(value),
                    reason,
                    method,
                    confidence,
                    Some(ev),
                    uncertainty,
                ),
            );
        };

        let mut axis_val = JsonMap::new();
        axis_val.insert(
            "origin".to_string(),
            group[0].get("axis_origin").cloned().unwrap_or(Value::Null),
        );
        axis_val.insert(
            "direction".to_string(),
            group[0]
                .get("axis_direction")
                .cloned()
                .unwrap_or(Value::Null),
        );
        set_measured(
            &mut props,
            "axis",
            Value::Object(axis_val),
            "Coaxial helical boundaries; direction defines this measurement frame, not machine setup.",
            "B-rep helical edges",
            "high",
            None,
            None,
        );
        let side_str = str_field(&group[0], "side");
        if side_str != "unresolved" {
            set_measured(
                &mut props,
                "side",
                Value::String(side_str.to_string()),
                "Oriented adjacent B-rep surface normals identify material side.",
                "B-rep helical edges",
                "high",
                None,
                None,
            );
        }
        let leads: Vec<f64> = group
            .iter()
            .map(|e| f64_field(e, "signed_lead_mm"))
            .collect();
        let mean_lead = np_mean(&leads);
        let consistent = np_ptp(&leads) < (0.005_f64).max(mean_lead.abs() * 0.002);
        if consistent {
            let mut ex = JsonMap::new();
            ex.insert(
                "signed_leads_mm".to_string(),
                Value::Array(leads.iter().copied().map(Value::from).collect()),
            );
            let max_fit = group
                .iter()
                .map(|e| f64_field(e, "fit_residual_mm"))
                .fold(f64::NEG_INFINITY, f64::max);
            ex.insert("fit_residual_mm".to_string(), Value::from(max_fit));
            set_measured(
                &mut props,
                "lead_mm",
                Value::from(mean_lead.abs()),
                "Axial advance per complete revolution; not assumed to be pitch.",
                "B-rep helical edges",
                "high",
                Some(ex),
                None,
            );
            set_measured(
                &mut props,
                "handedness",
                Value::String(if mean_lead > 0.0 { "right" } else { "left" }.to_string()),
                "Sign of dz/dtheta in a right-handed orthonormal axis frame; invariant to edge traversal reversal.",
                "B-rep helical edges",
                "high",
                None,
                None,
            );
        } else {
            props.insert(
                "lead_mm".to_string(),
                property_value(
                    None,
                    "Helical edges disagree on signed lead; variable or conflicting geometry.",
                    "",
                    "unknown",
                    Some(base_evidence.clone()),
                    None,
                ),
            );
        }

        let mut diagnostic: Vec<String> = Vec::new();
        let mut sampler_opt: Option<_Sections> = None;
        let is_off_axis_for_spindle = if skip_off_axis_sections {
            let orig = vec3_field(&group[0], "axis_origin");
            let dir = vec3_field(&group[0], "axis_direction");
            let dn = norm(&dir);
            let dir_z = if dn > 1e-12 { dir[2] / dn } else { 0.0 };
            dir_z.abs() < 1.0 - 1e-7 || sc_py::py_hypot(orig[0], orig[1]) > 1e-5
        } else {
            false
        };
        let section_res: ScResult<()> = if is_off_axis_for_spindle {
            Ok(())
        } else {
            (|| {
            sampler_opt = Some(_Sections::__init__(geometry, group)?);
            let sampler = sampler_opt.as_mut().unwrap();
            let (extent, end_edges) = _boundaries(geometry, group, sampler)?;
            set_measured(
                &mut props,
                "axial_extent_mm",
                Value::Array(vec![Value::from(extent[0]), Value::from(extent[1])]),
                "Extent of sampled trimmed thread-face boundaries, including partial end turns.",
                "65 samples per boundary edge",
                "medium",
                None,
                Some(Value::String(
                    "Sampling estimate; not a certified global extremum or usable full-form length."
                        .to_string(),
                )),
            );
            let mid_ext = (extent[0] + extent[1]) / 2.0;
            let mut termination_ranges: Vec<Value> = Vec::with_capacity(2);
            for low in [true, false] {
                let end: Vec<&JsonMap<String, Value>> = end_edges
                    .iter()
                    .filter(|e| {
                        let rng = e["axial_range_mm"].as_array().unwrap();
                        let mid = (rng[0].as_f64().unwrap() + rng[1].as_f64().unwrap()) / 2.0;
                        (mid < mid_ext) == low
                    })
                    .collect();
                if end.is_empty() {
                    termination_ranges.push(Value::Null);
                } else {
                    let lo_e = end
                        .iter()
                        .map(|e| e["axial_range_mm"].as_array().unwrap()[0].as_f64().unwrap())
                        .fold(f64::INFINITY, f64::min);
                    let hi_e = end
                        .iter()
                        .map(|e| e["axial_range_mm"].as_array().unwrap()[1].as_f64().unwrap())
                        .fold(f64::NEG_INFINITY, f64::max);
                    termination_ranges
                        .push(Value::Array(vec![Value::from(lo_e), Value::from(hi_e)]));
                }
            }
            let mut runout_val = JsonMap::new();
            runout_val.insert(
                "end_boundaries".to_string(),
                Value::Array(end_edges.into_iter().map(Value::Object).collect()),
            );
            runout_val.insert(
                "termination_ranges_mm".to_string(),
                Value::Array(termination_ranges),
            );
            runout_val.insert("style".to_string(), Value::String("unresolved".to_string()));
            set_measured(
                &mut props,
                "modeled_runout",
                Value::Object(runout_val),
                "Modeled termination boundaries recovered. Intentional runout/relief versus clipped thread end is not established.",
                "trimmed B-rep boundary traces",
                "medium",
                None,
                None,
            );
            if !consistent || props["side"]["value"].is_null() {
                return Err(ScError::ValueError(
                    "Inconsistent lead or unresolved material side prevents independent section validation."
                        .to_string(),
                ));
            }
            // Exporters split long helical edges at seams. Their intersection can
            // be empty despite one continuous thread; sample the region union.
            let lo = group
                .iter()
                .map(|e| f64_field(e, "z_min_mm"))
                .fold(f64::INFINITY, f64::min);
            let hi = group
                .iter()
                .map(|e| f64_field(e, "z_max_mm"))
                .fold(f64::NEG_INFINITY, f64::max);
            let lead = sampler.lead;
            let mut centre = (lo + hi) / 2.0;
            let mut half_window = lead.min((hi - lo) * 0.4);
            if let Some(excl_arr) = group[0]
                .get("interruption_ranges_mm")
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty())
            {
                let excluded: Vec<[f64; 2]> = excl_arr
                    .iter()
                    .filter_map(|v| {
                        let a = v.as_array()?;
                        Some([a[0].as_f64()?, a[1].as_f64()?])
                    })
                    .collect();
                // An interrupted thread (step-classifier#218): sample the longest part away from the interruption.
                let best = sc_py::py_max_by_key(
                    _segments(group)
                        .into_iter()
                        .flat_map(|seg| _clean(seg[0], seg[1], &excluded)),
                    |p| sc_py::PyFloat(p[1] - p[0]),
                )
                .ok_or_else(|| {
                    ScError::ValueError("No uninterrupted thread segment found.".to_string())
                })?;
                centre = (best[0] + best[1]) / 2.0;
                half_window = lead.min((best[1] - best[0]) * 0.4);
            }

            let mut all_hits: Vec<(f64, f64)> = Vec::new();
            let mut counts: Vec<Option<i64>> = Vec::new();
            let mut residuals: Vec<Option<f64>> = Vec::new();
            let mut rings: Vec<Vec<f64>> = Vec::new();
            // Multiple axial stations and doubled angular resolution avoid counting
            // two flanks/edges as starts and check section sampling consistency.
            for z in [centre - half_window * 0.31, centre + half_window * 0.27] {
                let mut hits: Vec<(f64, f64)> = Vec::with_capacity(384);
                for t in np_linspace(0.137, 2.0 * PI + 0.137, 384, false) {
                    let Some(h) = sampler.at(z, t)? else {
                        return Err(ScError::ValueError(
                            "A section contains missing or multiple same-side intersections; non-regular or interrupted thread."
                                .to_string(),
                        ));
                    };
                    hits.push(h);
                }
                let radii: Vec<f64> = hits.iter().map(|h| h.0).collect();
                all_hits.extend_from_slice(&hits);
                let half_radii: Vec<f64> = radii.iter().step_by(2).copied().collect();
                for vals in [&half_radii, &radii] {
                    let (count, residual) = _period_count(vals, 12);
                    counts.push(count);
                    residuals.push(residual);
                }
                rings.push(radii);
            }

            let axial_z = np_linspace(centre - half_window, centre + half_window, 257, true);
            let mut axial: Vec<(f64, f64)> = Vec::with_capacity(257);
            for &z in &axial_z {
                let Some(h) = sampler.at(z, 0.417)? else {
                    return Err(ScError::ValueError(
                        "Axial section has missing/ambiguous intersections; pitch is unresolved."
                            .to_string(),
                    ));
                };
                axial.push(h);
            }
            all_hits.extend_from_slice(&axial);
            let minimum = all_hits.iter().map(|h| h.0).fold(f64::INFINITY, f64::min);
            let maximum = all_hits
                .iter()
                .map(|h| h.0)
                .fold(f64::NEG_INFINITY, f64::max);
            let mut convergence = 0.0_f64;
            for r in &rings {
                let half: Vec<f64> = r.iter().step_by(2).copied().collect();
                convergence = convergence.max((np_min(r) - np_min(&half)).abs());
                convergence = convergence.max((np_max(r) - np_max(&half)).abs());
            }
            for (name, radius) in [
                ("major_diameter_mm", maximum),
                ("minor_diameter_mm", minimum),
            ] {
                let mut ex = JsonMap::new();
                ex.insert(
                    "diameter_resolution_change_mm".to_string(),
                    Value::from(2.0 * convergence),
                );
                let mut unc = JsonMap::new();
                unc.insert(
                    "kind".to_string(),
                    Value::String("sampling_estimate_not_global_bound".to_string()),
                );
                unc.insert(
                    "resolution_change_mm".to_string(),
                    Value::from(2.0 * convergence),
                );
                set_measured(
                    &mut props,
                    name,
                    Value::from(2.0 * radius),
                    "Material-boundary extrema from independent radial sections, not helical-edge radius or nominal designation.",
                    "two 384-ray rings plus 257-ray axial section",
                    if convergence < 0.005 { "medium" } else { "low" },
                    Some(ex),
                    Some(Value::Object(unc)),
                );
            }
            let slopes: Vec<f64> = all_hits
                .iter()
                .filter(|h| {
                    minimum + 0.15 * (maximum - minimum) < h.0
                        && h.0 < maximum - 0.15 * (maximum - minimum)
                })
                .map(|h| h.1)
                .collect();
            let positive: Vec<f64> = slopes
                .iter()
                .filter(|&&s| s > 0.1)
                .map(|&s| s.atan().to_degrees())
                .collect();
            let negative: Vec<f64> = slopes
                .iter()
                .filter(|&&s| s < -0.1)
                .map(|&s| (-s).atan().to_degrees())
                .collect();
            let mut fp_val = JsonMap::new();
            fp_val.insert(
                "axial_section".to_string(),
                Value::Array(
                    axial_z
                        .iter()
                        .step_by(4)
                        .zip(axial.iter().step_by(4))
                        .map(|(&z, h)| Value::Array(vec![Value::from(z), Value::from(h.0)]))
                        .collect(),
                ),
            );
            fp_val.insert(
                "coordinate_frame".to_string(),
                Value::String("axis axial coordinate / radius in mm".to_string()),
            );
            set_measured(
                &mut props,
                "flank_profile",
                Value::Object(fp_val),
                "Actual axial thread section; no standard or crest/root tolerance inferred.",
                "trimmed B-rep radial intersections",
                "medium",
                None,
                None,
            );
            if !positive.is_empty()
                && !negative.is_empty()
                && np_ptp(&positive).max(np_ptp(&negative)) < 2.0
            {
                let mut ex = JsonMap::new();
                ex.insert(
                    "flank_angle_spread_deg".to_string(),
                    Value::Array(vec![
                        Value::from(np_ptp(&positive)),
                        Value::from(np_ptp(&negative)),
                    ]),
                );
                set_measured(
                    &mut props,
                    "flank_angle_deg",
                    Value::from(180.0 - np_median(&positive) - np_median(&negative)),
                    "Included axial flank angle from both flank surface derivatives away from crests/roots.",
                    "B-rep D1 normals at ray intersections",
                    "medium",
                    Some(ex),
                    None,
                );
            } else {
                props.insert(
                    "flank_angle_deg".to_string(),
                    property_value(
                        None,
                        "Both stable straight flanks were not established; retain measured section instead.",
                        "",
                        "unknown",
                        None,
                        None,
                    ),
                );
            }
            // Periodicity failure must not erase independently recovered diameters,
            // profile or extent. Only starts/pitch depend on this cross-check.
            if hi - lo < lead * 2.1 {
                return Err(ScError::ValueError(
                    "Less than 2.1 lead lengths of edge evidence; starts/pitch are not independently established."
                        .to_string(),
                ));
            }
            let unique_counts: BTreeSet<i64> = counts.iter().filter_map(|&c| c).collect();
            if counts.iter().any(Option::is_none) || unique_counts.len() != 1 {
                return Err(ScError::ValueError(
                    "Angular periodicity is inconsistent between sections/resolutions; starts cannot be established."
                        .to_string(),
                ));
            }
            let count = counts[0].unwrap();
            let lead_val = props["lead_mm"]["value"].as_f64().unwrap();
            let pitch = lead_val / (count as f64);
            let radii: Vec<f64> = axial.iter().map(|h| h.0).collect();
            // Interpolation across a sharp crest introduces false errors for
            // starts that do not divide the sample grid. Intersect the STEP at
            // the actual shifted coordinates instead.
            let mut shifted: Vec<f64> = Vec::new();
            for &z in axial_z[..128].iter().step_by(2) {
                let Some(h) = sampler.at(z + pitch, 0.417)? else {
                    return Err(ScError::ValueError(
                        "Pitch-shifted axial section has missing/ambiguous intersections."
                            .to_string(),
                    ));
                };
                shifted.push(h.0);
            }
            let axial_error = radii[..128]
                .iter()
                .step_by(2)
                .zip(shifted.iter())
                .map(|(&r0, &r1)| (r0 - r1).abs())
                .fold(0.0_f64, f64::max);
            let amplitude = np_ptp(&radii);
            if amplitude < 0.02 || axial_error > (0.015_f64).max(amplitude * 0.025) {
                return Err(ScError::ValueError(
                    "Axial repetition does not agree with lead / angular start count.".to_string(),
                ));
            }
            let mut screw_error = 0.0_f64;
            for theta in np_linspace(0.113, 2.0 * PI + 0.113, 16, false) {
                let a_hit = sampler.at(centre, theta)?;
                let b_hit = sampler.at(centre + mean_lead * 0.137, theta + 2.0 * PI * 0.137)?;
                let (Some(ah), Some(bh)) = (a_hit, b_hit) else {
                    return Err(ScError::ValueError(
                        "Screw-motion lead/hand validation has an ambiguous intersection."
                            .to_string(),
                    ));
                };
                screw_error = screw_error.max((ah.0 - bh.0).abs());
            }
            if screw_error > (0.015_f64).max(amplitude * 0.025) {
                props.insert(
                    "handedness".to_string(),
                    property_value(
                        None,
                        "Signed edge lead disagrees with independent screw-motion section check.",
                        "",
                        "unknown",
                        None,
                        None,
                    ),
                );
                return Err(ScError::ValueError(
                    "Signed lead/hand disagrees with the original B-rep radial sections."
                        .to_string(),
                ));
            }
            let mut periodic_evidence = JsonMap::new();
            periodic_evidence.insert(
                "angular_counts".to_string(),
                Value::Array(
                    counts
                        .iter()
                        .map(|c| c.map(Value::from).unwrap_or(Value::Null))
                        .collect(),
                ),
            );
            periodic_evidence.insert(
                "angular_residuals_mm".to_string(),
                Value::Array(
                    residuals
                        .iter()
                        .map(|r| r.map(Value::from).unwrap_or(Value::Null))
                        .collect(),
                ),
            );
            periodic_evidence.insert(
                "axial_repeat_residual_mm".to_string(),
                Value::from(axial_error),
            );
            periodic_evidence.insert(
                "screw_motion_residual_mm".to_string(),
                Value::from(screw_error),
            );
            periodic_evidence.insert(
                "section_face_ids".to_string(),
                Value::Array(
                    sampler
                        .faces_seen
                        .iter()
                        .copied()
                        .map(Value::from)
                        .collect(),
                ),
            );
            set_measured(
                &mut props,
                "starts",
                Value::from(count),
                "Repeated angular lobes agree at two stations/resolutions and with independent axial repetition.",
                "trimmed B-rep radial intersections",
                "medium",
                Some(periodic_evidence.clone()),
                None,
            );
            set_measured(
                &mut props,
                "pitch_mm",
                Value::from(pitch),
                "Lead divided by independently validated start count, cross-checked against axial repetition.",
                "independent angular and axial sections",
                "medium",
                Some(periodic_evidence),
                None,
            );
            Ok(())
            })()
        };

        if let Err(exc) = section_res {
            let exc_str = match &exc {
                ScError::ValueError(m) | ScError::RuntimeError(m) => m.clone(),
                ScError::Custom { kind, message } if kind == "OccError" => message.clone(),
                other => other.to_string(),
            };
            diagnostic.push(exc_str.clone());
            let mut profile: Option<JsonMap<String, Value>> = None;
            let has_interruption = group[0]
                .get("interruption_ranges_mm")
                .and_then(Value::as_array)
                .is_some_and(|a| !a.is_empty());
            if let Some(sampler) = sampler_opt.as_mut() {
                if consistent
                    && !props["side"]["value"].is_null()
                    && props["major_diameter_mm"]["value"].is_null()
                    && !has_interruption
                {
                    // step-classifier#290: undercut flanks make the radial sections ambiguous; measure along the axis.
                    match _axial_profile(sampler, group, mean_lead) {
                        Ok(p) => profile = Some(p),
                        Err(second) => {
                            let smsg = match &second {
                                ScError::ValueError(m) | ScError::RuntimeError(m) => m.clone(),
                                ScError::Custom { kind, message } if kind == "OccError" => {
                                    message.clone()
                                }
                                other => other.to_string(),
                            };
                            diagnostic.push(format!("Axial profile: {smsg}"));
                        }
                    }
                }
            }
            if let Some(prof) = profile {
                let mut axial_extra = JsonMap::new();
                axial_extra.insert("axial_profile".to_string(), Value::Object(prof.clone()));
                let note =
                    "Rays parallel to the axis at three radii and eight angles; the radial sections were ambiguous.";
                for name in ["major_diameter_mm", "minor_diameter_mm"] {
                    let mut unc = JsonMap::new();
                    unc.insert(
                        "kind".to_string(),
                        Value::String("sampling_estimate_not_global_bound".to_string()),
                    );
                    set_measured(
                        &mut props,
                        name,
                        prof[name].clone(),
                        &format!(
                            "Material-boundary extrema of radial rays on the thread faces. {note}"
                        ),
                        "axial ray sections",
                        "medium",
                        Some(axial_extra.clone()),
                        Some(Value::Object(unc)),
                    );
                }
                set_measured(
                    &mut props,
                    "flank_angle_deg",
                    prof["flank_angle_deg"].clone(),
                    &format!(
                        "Included axial flank angle from the flank positions at three radii. A negative angle: undercut flanks (the groove is wider at the root than at the crest). {note}"
                    ),
                    "axial ray sections",
                    "medium",
                    Some(axial_extra.clone()),
                    None,
                );
                set_measured(
                    &mut props,
                    "starts",
                    prof["starts"].clone(),
                    &format!("Groove pitch along the axis divides the lead. {note}"),
                    "axial ray sections",
                    "medium",
                    Some(axial_extra.clone()),
                    None,
                );
                set_measured(
                    &mut props,
                    "pitch_mm",
                    prof["pitch_mm"].clone(),
                    &format!("Lead divided by the start count of the axial groove pitch. {note}"),
                    "axial ray sections",
                    "medium",
                    Some(axial_extra),
                    None,
                );
            }
            for key in [
                "starts",
                "pitch_mm",
                "major_diameter_mm",
                "minor_diameter_mm",
                "flank_profile",
                "flank_angle_deg",
            ] {
                if props[key]["value"].is_null() {
                    props
                        .get_mut(key)
                        .unwrap()
                        .insert("reason".to_string(), Value::String(exc_str.clone()));
                }
            }
        }

        props.insert(
            "standard".to_string(),
            property_value(
                None,
                "Geometry cannot uniquely establish a thread standard/designation; confirm required specification.",
                "",
                "unknown",
                None,
                None,
            ),
        );
        props.insert(
            "tolerance_class".to_string(),
            property_value(
                None,
                "Nominal B-rep carries no verified manufacturing tolerance class.",
                "",
                "unknown",
                None,
                None,
            ),
        );
        props.insert(
            "full_form_length_mm".to_string(),
            property_value(
                None,
                "Boundary extent includes incomplete turns; full-form limit and functional runout require confirmation.",
                "",
                "unknown",
                None,
                None,
            ),
        );

        let mut inferred: Vec<JsonMap<String, Value>> = Vec::new();
        if let Some(angle) = props["flank_angle_deg"]["value"].as_f64() {
            if (angle - 60.0).abs() < 1.0 {
                let mut inf = JsonMap::new();
                inf.insert(
                    "property".to_string(),
                    Value::String("form_family".to_string()),
                );
                inf.insert(
                    "value".to_string(),
                    Value::String("60-degree form candidate".to_string()),
                );
                inf.insert("status".to_string(), Value::String("inferred".to_string()));
                inf.insert(
                    "reason".to_string(),
                    Value::String(
                        "Measured angle only; metric versus Unified/custom standard is not determined."
                            .to_string(),
                    ),
                );
                inferred.push(inf);
            }
        }

        let sha_repr = match geometry.source_sha256.as_deref() {
            Some(s) => format!("'{s}'"),
            None => "None".to_string(),
        };
        let fids_repr = face_ids
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join(", ");
        let key_str = format!("[{sha_repr}, [{fids_repr}]]");
        let region_id = format!("thread-{}", &py_sha256_hex(key_str.as_bytes())[..12]);

        let mut props_map = JsonMap::new();
        for (k, v) in props {
            props_map.insert(k, Value::Object(v));
        }
        let mut reg = JsonMap::new();
        reg.insert("region_id".to_string(), Value::String(region_id));
        reg.insert(
            "geometry_sha256".to_string(),
            geometry
                .source_sha256
                .clone()
                .map(Value::String)
                .unwrap_or(Value::Null),
        );
        reg.insert("properties".to_string(), Value::Object(props_map));
        reg.insert(
            "inferred_specifications".to_string(),
            Value::Array(inferred.into_iter().map(Value::Object).collect()),
        );
        reg.insert(
            "diagnostics".to_string(),
            Value::Array(diagnostic.into_iter().map(Value::String).collect()),
        );
        reg.insert(
            "face_ids".to_string(),
            Value::Array(face_ids.into_iter().map(Value::from).collect()),
        );
        if group[0]
            .get("interrupted_thread_id")
            .and_then(Value::as_str)
            .is_some_and(|s| !s.is_empty())
        {
            // One thread that a cross hole or a flat interrupts (step-classifier#218).
            let mut inter = JsonMap::new();
            for key in [
                "interruption_face_ids",
                "interruption_ranges_mm",
                "fragment_face_ids",
            ] {
                inter.insert(
                    key.to_string(),
                    group[0].get(key).cloned().unwrap_or(Value::Null),
                );
            }
            let segs: Vec<Value> = _segments(group)
                .into_iter()
                .map(|s| Value::Array(vec![Value::from(s[0]), Value::from(s[1])]))
                .collect();
            inter.insert("segments_mm".to_string(), Value::Array(segs));
            reg.insert("interruption".to_string(), Value::Object(inter));
        }
        regions.push(reg);
    }

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String(VERSION.to_string()),
    );
    out.insert(
        "geometry_sha256".to_string(),
        geometry
            .source_sha256
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    out.insert(
        "regions".to_string(),
        Value::Array(regions.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "scope".to_string(),
        Value::String(
            "configuration evidence only; threaded machining remains unsupported".to_string(),
        ),
    );
    out.insert(
        "limitations".to_string(),
        Value::Array(vec![
            Value::String(
                "Regular constant-lead threads with detected helical boundaries only.".to_string(),
            ),
            Value::String(
                "At most 12 starts; short, interrupted, variable-lead or ambiguous regions remain unresolved."
                    .to_string(),
            ),
            Value::String(
                "Sampled extrema are not globally certified surface bounds.".to_string(),
            ),
        ]),
    );
    Ok(out)
}
