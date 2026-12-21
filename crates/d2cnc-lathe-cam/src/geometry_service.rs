//! OCC geometry operations for lathe CAM — CAD binding stays behind this boundary.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::{Arc, OnceLock};

use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{gp_Ax1, gp_Ax3, gp_Dir, gp_Pln, gp_Pnt};
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Cut, BRepAlgoAPI_Section};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::GeomAbs_CurveType;
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_SOLID};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Shape, TopoDS_Wire};
use sc_py::{py_round0, py_sorted_by_key, IndexMap, JsonMap, PyFloat, Value};

pub const CAM_PROFILE_REPRESENTATION_ID: &str = "lathe-profile/v1:od_id_polyline";

pub const ACCEPTANCE_BUDGETS: [(&str, f64); 7] = [
    ("import_healing_tol_mm", 0.0),
    ("curve_approx_tol_mm", 0.05),
    ("boolean_residual_volume_frac", 1.0e-4),
    ("boolean_residual_max_component_extent_mm", 0.25),
    ("boolean_empty_volume_mm3", 1.0e-3),
    ("profile_to_solid_dev_mm", 0.15),
    ("section_to_profile_tol_mm", 0.05),
];

pub fn budget_value(key: &str) -> f64 {
    ACCEPTANCE_BUDGETS
        .iter()
        .find(|&&(k, _)| k == key)
        .map(|&(_, v)| v)
        .unwrap_or(0.0)
}

/// Optional 2D meridian-comparison fast-path hook wired by `meridian_replay::compare`.
pub type MeridianCompareFn = fn(&TopoDS_Shape, &TopoDS_Shape) -> Option<GeometryServiceResult>;

static MERIDIAN_COMPARE: OnceLock<MeridianCompareFn> = OnceLock::new();
static MERIDIAN_COMPARE_FALLBACK: OnceLock<MeridianCompareFn> = OnceLock::new();

pub fn register_meridian_compare(func: MeridianCompareFn) {
    let _ = MERIDIAN_COMPARE.set(func);
}

pub fn register_meridian_compare_fallback(func: MeridianCompareFn) {
    let _ = MERIDIAN_COMPARE_FALLBACK.set(func);
}

#[derive(Clone)]
pub struct GeometryServiceResult {
    pub status: String,
    pub reason: String,
    pub diagnostics: JsonMap<String, Value>,
    pub payload: JsonMap<String, Value>,
    pub filled_face: Option<Arc<TopoDS_Shape>>,
    pub solid: Option<Arc<TopoDS_Shape>>,
}

impl std::fmt::Debug for GeometryServiceResult {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GeometryServiceResult")
            .field("status", &self.status)
            .field("reason", &self.reason)
            .field("diagnostics", &self.diagnostics)
            .field("payload", &self.payload)
            .field("filled_face", &self.filled_face.is_some())
            .field("solid", &self.solid.is_some())
            .finish()
    }
}

impl GeometryServiceResult {
    pub fn new(status: impl Into<String>, reason: impl Into<String>) -> Self {
        Self {
            status: status.into(),
            reason: reason.into(),
            diagnostics: JsonMap::new(),
            payload: JsonMap::new(),
            filled_face: None,
            solid: None,
        }
    }

    // py: lathe_cam/geometry_service.py::GeometryServiceResult.to_dict @ ea412bd14ac0
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut budgets = JsonMap::new();
        for (k, v) in ACCEPTANCE_BUDGETS {
            budgets.insert(k.to_string(), serde_json::json!(v));
        }
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String(self.status.clone()));
        out.insert("reason".to_string(), Value::String(self.reason.clone()));
        out.insert(
            "diagnostics".to_string(),
            Value::Object(self.diagnostics.clone()),
        );
        out.insert("payload".to_string(), Value::Object(self.payload.clone()));
        out.insert("acceptance_budgets".to_string(), Value::Object(budgets));
        out
    }
}

fn budgets_json() -> JsonMap<String, Value> {
    let mut budgets = JsonMap::new();
    for (k, v) in ACCEPTANCE_BUDGETS {
        budgets.insert(k.to_string(), serde_json::json!(v));
    }
    budgets
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn rz_pair(p: &JsonMap<String, Value>) -> (f64, f64) {
    (
        val_f64(p.get("z_mm")).unwrap_or(0.0),
        val_f64(p.get("r_mm")).unwrap_or(0.0),
    )
}

fn rz_map(z_mm: f64, r_mm: f64) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("z_mm".to_string(), serde_json::json!(z_mm));
    m.insert("r_mm".to_string(), serde_json::json!(r_mm));
    m
}

// py: lathe_cam/geometry_service.py::acceptance_budgets @ 22f1e70a3540
pub fn acceptance_budgets() -> IndexMap<String, f64> {
    ACCEPTANCE_BUDGETS
        .iter()
        .map(|&(k, v)| (k.to_string(), v))
        .collect()
}

// py: lathe_cam/geometry_service.py::candidate_turning_axes @ 55938311efbc
pub fn candidate_turning_axes(part_ref: &StepGeometry) -> GeometryServiceResult {
    if part_ref.shape_ref().is_none() {
        return GeometryServiceResult::new("unresolved", "no_brep_shape_on_part_ref");
    }
    let center = part_ref.center_of_mass.unwrap_or((0.0, 0.0, 0.0));
    let mut candidates: Vec<JsonMap<String, Value>> = Vec::new();
    for face in &part_ref.face_features {
        if face.surface_type != "cylinder" && face.surface_type != "cone" {
            continue;
        }
        let (Some(ao), Some(ad)) = (face.axis_origin, face.axis_direction) else {
            continue;
        };
        let mut row = JsonMap::new();
        row.insert(
            "label".to_string(),
            Value::String(format!("{}_{}", face.surface_type, face.index)),
        );
        row.insert("origin".to_string(), serde_json::json!([ao.0, ao.1, ao.2]));
        row.insert(
            "direction".to_string(),
            serde_json::json!([ad.0, ad.1, ad.2]),
        );
        row.insert("score".to_string(), serde_json::json!(face.area));
        row.insert(
            "source".to_string(),
            Value::String("analytic_face".to_string()),
        );
        candidates.push(row);
    }
    if let (Some(bmin), Some(bmax)) = (part_ref.bounds_min, part_ref.bounds_max) {
        let extents = [bmax.0 - bmin.0, bmax.1 - bmin.1, bmax.2 - bmin.2];
        let mut axis_i = 0;
        for i in 1..3 {
            if extents[i] > extents[axis_i] {
                axis_i = i;
            }
        }
        let direction = [
            if axis_i == 0 { 1.0 } else { 0.0 },
            if axis_i == 1 { 1.0 } else { 0.0 },
            if axis_i == 2 { 1.0 } else { 0.0 },
        ];
        let mut row = JsonMap::new();
        row.insert(
            "label".to_string(),
            Value::String("bbox_principal".to_string()),
        );
        row.insert(
            "origin".to_string(),
            serde_json::json!([center.0, center.1, center.2]),
        );
        row.insert("direction".to_string(), serde_json::json!(direction));
        row.insert("score".to_string(), serde_json::json!(0.0));
        row.insert("source".to_string(), Value::String("bbox".to_string()));
        candidates.push(row);
    }
    let sorted = py_sorted_by_key(
        candidates,
        |row| {
            let score = val_f64(row.get("score")).unwrap_or(0.0);
            let label = row
                .get("label")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            (PyFloat(-score), label)
        },
        false,
    );
    let count = sorted.len();
    let mut res = GeometryServiceResult::new("ok", "candidates_only");
    res.payload.insert(
        "candidates".to_string(),
        Value::Array(sorted.into_iter().map(Value::Object).collect()),
    );
    res.diagnostics
        .insert("candidate_count".to_string(), serde_json::json!(count));
    res
}

// py: lathe_cam/geometry_service.py::section_material_region @ 0c7818ee31a3
pub fn section_material_region(
    part_ref: &StepGeometry,
    axis_origin: (f64, f64, f64),
    axis_direction: (f64, f64, f64),
) -> GeometryServiceResult {
    let Some(shape) = part_ref.shape_ref() else {
        return GeometryServiceResult::new("unresolved", "no_brep_shape_on_part_ref");
    };
    let origin = _as_xyz(axis_origin);
    let Some(direction) = _normalize(_as_xyz(axis_direction)) else {
        return GeometryServiceResult::new("unresolved", "invalid_axis_direction");
    };
    let Some(normal) = _perpendicular(direction) else {
        return GeometryServiceResult::new("unresolved", "cannot_build_section_plane_normal");
    };

    let span = _shape_span_mm(part_ref);
    let half = (span * 2.0).max(50.0);

    let section_shape = match (|| -> Result<TopoDS_Shape, String> {
        let dir_n = gp_Dir::new(normal.0, normal.1, normal.2).map_err(|e| e.to_string())?;
        let dir_x =
            gp_Dir::new(direction.0, direction.1, direction.2).map_err(|e| e.to_string())?;
        let ax3 = gp_Ax3::new(&gp_Pnt::new(origin.0, origin.1, origin.2), &dir_n, &dir_x)
            .map_err(|e| e.to_string())?;
        let pln = gp_Pln::from_ax3(&ax3);
        let mut mf = BRepBuilderAPI_MakeFace::from_pln_bounds(&pln, -half, half, -half, half)
            .map_err(|e| e.to_string())?;
        let plane_face = mf.Face().map_err(|e| e.to_string())?;
        let mut section = BRepAlgoAPI_Section::new_shapes(shape, &plane_face, false)
            .map_err(|e| e.to_string())?;
        section.ComputePCurveOn1(true);
        section.Approximation(true);
        section.Build().map_err(|e| e.to_string())?;
        if !section.IsDone() {
            return Err("section_operation_failed".to_string());
        }
        let s = section.Shape().map_err(|e| e.to_string())?;
        if s.IsNull() {
            return Err("section_result_null".to_string());
        }
        Ok(s)
    })() {
        Ok(s) => s,
        Err(ref msg) if msg == "section_operation_failed" => {
            let mut r = GeometryServiceResult::new("unresolved", "section_operation_failed");
            r.diagnostics
                .insert("is_done".to_string(), Value::Bool(false));
            return r;
        }
        Err(ref msg) if msg == "section_result_null" => {
            return GeometryServiceResult::new("unresolved", "section_result_null");
        }
        Err(err) => {
            let mut r = GeometryServiceResult::new("unresolved", "section_exception");
            r.diagnostics
                .insert("error".to_string(), Value::String(err));
            return r;
        }
    };

    let mut edge_polylines: Vec<Vec<JsonMap<String, Value>>> = Vec::new();
    let mut curve_approx_max = 0.0_f64;
    if let Ok(mut explorer) = TopExp_Explorer::new(&section_shape, TopAbs_EDGE) {
        while explorer.More() {
            let cur = explorer.Current();
            explorer.Next();
            let Ok(cur_shape) = cur else { continue };
            let Ok(edge) = topods::Edge(&cur_shape) else {
                continue;
            };
            let Ok(adaptor) = BRepAdaptor_Curve::new(&edge) else {
                continue;
            };
            let u0 = adaptor.FirstParameter();
            let u1 = adaptor.LastParameter();
            let n_samp: usize = 24;
            let mut pts_rz: Vec<JsonMap<String, Value>> = Vec::with_capacity(n_samp + 1);
            let ctype = adaptor.GetType();
            let kind = if ctype == GeomAbs_CurveType::GeomAbs_Line {
                "line"
            } else if ctype == GeomAbs_CurveType::GeomAbs_Circle {
                "circle"
            } else {
                "approx"
            };
            let mut ok_edge = true;
            for i in 0..=n_samp {
                let u = u0 + (u1 - u0) * (i as f64 / n_samp as f64);
                let Ok(p) = adaptor.Value(u) else {
                    ok_edge = false;
                    break;
                };
                let (z_mm, mut r_mm) = _point_to_zr((p.X(), p.Y(), p.Z()), origin, direction);
                if r_mm < -1e-9 {
                    r_mm = r_mm.abs();
                }
                let mut rec = JsonMap::new();
                rec.insert("z_mm".to_string(), serde_json::json!(z_mm));
                rec.insert("r_mm".to_string(), serde_json::json!(r_mm));
                rec.insert("curve_kind".to_string(), Value::String(kind.to_string()));
                pts_rz.push(rec);
            }
            if ok_edge && pts_rz.len() >= 2 {
                if let Ok(mid) = adaptor.Value(0.5 * (u0 + u1)) {
                    let (mz, mr_raw) = _point_to_zr((mid.X(), mid.Y(), mid.Z()), origin, direction);
                    let mr = mr_raw.abs();
                    let (az, ar) = rz_pair(&pts_rz[n_samp / 2]);
                    let err = sc_py::py_hypot(az - mz, ar - mr);
                    curve_approx_max = curve_approx_max.max(err);
                    edge_polylines.push(pts_rz);
                }
            }
        }
    }

    if edge_polylines.is_empty() {
        return GeometryServiceResult::new("unresolved", "no_usable_section_edges");
    }
    let curve_budget = budget_value("curve_approx_tol_mm");
    if curve_approx_max > curve_budget {
        let mut r = GeometryServiceResult::new("unresolved", "curve_approx_exceeds_budget");
        r.diagnostics.insert(
            "curve_approx_max_mm".to_string(),
            serde_json::json!(curve_approx_max),
        );
        r.diagnostics
            .insert("budget_mm".to_string(), serde_json::json!(curve_budget));
        return r;
    }

    let (outer, holes, convert_diag) = _boundaries_from_section_samples(&edge_polylines);
    if outer.is_empty() {
        let mut r = GeometryServiceResult::new("unresolved", "cannot_order_section_boundaries");
        r.diagnostics = convert_diag;
        return r;
    }

    let (filled_diag, filled_face) =
        _make_filled_face_on_plane(&outer, &holes, origin, direction, normal);
    if filled_diag.get("status").and_then(Value::as_str) != Some("ok") {
        let reason = filled_diag
            .get("reason")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("filled_face_failed")
            .to_string();
        let mut r = GeometryServiceResult::new("unresolved", reason);
        r.diagnostics = filled_diag;
        return r;
    }

    let hole_indices: Vec<usize> = (1..=holes.len()).collect();
    let mut res = GeometryServiceResult::new("ok", "section_material_region");
    res.payload.insert(
        "axis_origin".to_string(),
        serde_json::json!([origin.0, origin.1, origin.2]),
    );
    res.payload.insert(
        "axis_direction".to_string(),
        serde_json::json!([direction.0, direction.1, direction.2]),
    );
    res.payload.insert(
        "plane_normal".to_string(),
        serde_json::json!([normal.0, normal.1, normal.2]),
    );
    res.payload.insert(
        "outer_boundary_rz".to_string(),
        Value::Array(outer.iter().cloned().map(Value::Object).collect()),
    );
    res.payload.insert(
        "hole_boundaries_rz".to_string(),
        Value::Array(
            holes
                .iter()
                .map(|h| Value::Array(h.iter().cloned().map(Value::Object).collect()))
                .collect(),
        ),
    );
    res.payload.insert(
        "nesting".to_string(),
        serde_json::json!({"outer": 0, "holes": hole_indices}),
    );
    res.payload.insert(
        "material_side".to_string(),
        Value::String("interior_of_outer_minus_holes".to_string()),
    );
    res.payload.insert(
        "transform".to_string(),
        serde_json::json!({
            "frame": "axis_z_plane_normal",
            "origin": [origin.0, origin.1, origin.2],
            "z_dir": [direction.0, direction.1, direction.2],
            "normal": [normal.0, normal.1, normal.2],
        }),
    );
    res.filled_face = filled_face.map(Arc::new);
    res.diagnostics.insert(
        "edge_count".to_string(),
        serde_json::json!(edge_polylines.len()),
    );
    res.diagnostics.insert(
        "curve_approx_max_mm".to_string(),
        serde_json::json!(curve_approx_max),
    );
    res.diagnostics
        .insert("hole_count".to_string(), serde_json::json!(holes.len()));
    for (k, v) in convert_diag {
        res.diagnostics.insert(k, v);
    }
    res
}

// py: lathe_cam/geometry_service.py::revolve_material_region @ 09b4f17eb3e6
pub fn revolve_material_region(
    region: &JsonMap<String, Value>,
    filled_face: Option<&TopoDS_Shape>,
    axis_origin: (f64, f64, f64),
    axis_direction: (f64, f64, f64),
) -> GeometryServiceResult {
    let owned_face: Option<Arc<TopoDS_Shape>>;
    let face_ref: &TopoDS_Shape = match filled_face {
        Some(f) => f,
        None => {
            let outer: Vec<JsonMap<String, Value>> = region
                .get("outer_boundary_rz")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_object().cloned())
                .collect();
            let holes: Vec<Vec<JsonMap<String, Value>>> = region
                .get("hole_boundaries_rz")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|h| {
                    h.as_array()
                        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
                })
                .collect();
            let built =
                build_filled_face_from_rz_polylines(&outer, &holes, axis_origin, axis_direction);
            if built.status != "ok" {
                return built;
            }
            owned_face = built.filled_face;
            match owned_face.as_deref() {
                Some(f) => f,
                None => {
                    return GeometryServiceResult::new("unresolved", "no_filled_face_for_revolve");
                }
            }
        }
    };

    let origin = _as_xyz(axis_origin);
    let Some(direction) = _normalize(_as_xyz(axis_direction)) else {
        return GeometryServiceResult::new("unresolved", "invalid_axis_direction");
    };

    let solid = match (|| -> Result<TopoDS_Shape, String> {
        let dir = gp_Dir::new(direction.0, direction.1, direction.2).map_err(|e| e.to_string())?;
        let axis = gp_Ax1::new(&gp_Pnt::new(origin.0, origin.1, origin.2), &dir);
        let mut maker = BRepPrimAPI_MakeRevol::new(face_ref, &axis, 2.0 * PI, true)
            .map_err(|e| e.to_string())?;
        maker.Build().map_err(|e| e.to_string())?;
        if !maker.IsDone() {
            return Err("revolve_operation_failed".to_string());
        }
        let s = maker.Shape().map_err(|e| e.to_string())?;
        if s.IsNull() {
            return Err("revolve_result_null".to_string());
        }
        let analyzer = BRepCheck_Analyzer::new(&s).map_err(|e| e.to_string())?;
        if !analyzer.IsValid() {
            return Err("revolve_solid_invalid".to_string());
        }
        Ok(s)
    })() {
        Ok(s) => s,
        Err(ref msg)
            if matches!(
                msg.as_str(),
                "revolve_operation_failed" | "revolve_result_null" | "revolve_solid_invalid"
            ) =>
        {
            return GeometryServiceResult::new("unresolved", msg.as_str());
        }
        Err(err) => {
            let mut r = GeometryServiceResult::new("unresolved", "revolve_exception");
            r.diagnostics
                .insert("error".to_string(), Value::String(err));
            return r;
        }
    };

    let mut res = GeometryServiceResult::new("ok", "revolve_ok");
    res.solid = Some(Arc::new(solid));
    res.payload.insert(
        "axis_origin".to_string(),
        serde_json::json!([origin.0, origin.1, origin.2]),
    );
    res.payload.insert(
        "axis_direction".to_string(),
        serde_json::json!([direction.0, direction.1, direction.2]),
    );
    res
}

// py: lathe_cam/geometry_service.py::build_filled_face_from_rz_polylines @ 72bf2c6f583a
pub fn build_filled_face_from_rz_polylines(
    outer_rz: &[JsonMap<String, Value>],
    holes_rz: &[Vec<JsonMap<String, Value>>],
    axis_origin: (f64, f64, f64),
    axis_direction: (f64, f64, f64),
) -> GeometryServiceResult {
    let origin = _as_xyz(axis_origin);
    let Some(direction) = _normalize(_as_xyz(axis_direction)) else {
        return GeometryServiceResult::new("unresolved", "invalid_rz_polylines");
    };
    if outer_rz.len() < 3 {
        return GeometryServiceResult::new("unresolved", "invalid_rz_polylines");
    }
    let Some(normal) = _perpendicular(direction) else {
        return GeometryServiceResult::new("unresolved", "cannot_build_plane_normal");
    };
    let (filled_diag, filled_face) =
        _make_filled_face_on_plane(outer_rz, holes_rz, origin, direction, normal);
    if filled_diag.get("status").and_then(Value::as_str) != Some("ok") {
        let reason = filled_diag
            .get("reason")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("filled_face_from_polyline_failed")
            .to_string();
        let mut r = GeometryServiceResult::new("unresolved", reason);
        r.diagnostics = filled_diag;
        return r;
    }

    let mut res = GeometryServiceResult::new("ok", "filled_face_from_cam_polylines");
    res.filled_face = filled_face.map(Arc::new);
    res.payload.insert(
        "outer_boundary_rz".to_string(),
        Value::Array(outer_rz.iter().cloned().map(Value::Object).collect()),
    );
    res.payload.insert(
        "hole_boundaries_rz".to_string(),
        Value::Array(
            holes_rz
                .iter()
                .map(|h| Value::Array(h.iter().cloned().map(Value::Object).collect()))
                .collect(),
        ),
    );
    res.payload.insert(
        "representation_id".to_string(),
        Value::String(CAM_PROFILE_REPRESENTATION_ID.to_string()),
    );
    res.diagnostics.insert(
        "source".to_string(),
        Value::String("cam_od_id_polyline".to_string()),
    );
    res
}

// py: lathe_cam/geometry_service.py::compare_solids @ 82412011d97e
pub fn compare_solids(
    original: Option<&TopoDS_Shape>,
    reconstructed: Option<&TopoDS_Shape>,
    original_volume_mm3: Option<f64>,
) -> GeometryServiceResult {
    let Some(original) = original.filter(|s| !s.IsNull()) else {
        return GeometryServiceResult::new("unresolved", "original_shape_missing");
    };
    let Some(reconstructed) = reconstructed.filter(|s| !s.IsNull()) else {
        return GeometryServiceResult::new("unresolved", "reconstructed_shape_missing");
    };

    // Two stocks of revolution on one axis: compare their meridian sections (step-classifier#52).
    // It decides clear agreement only; every other case continues in 3D below.
    if let Some(meridian_compare) = MERIDIAN_COMPARE.get() {
        if let Some(fast) = meridian_compare(original, reconstructed) {
            return fast;
        }
    }

    let orig_vol = match original_volume_mm3 {
        Some(v) => v,
        None => {
            let mut props = GProp_GProps::new();
            match brepgprop::VolumeProperties(original, &mut props) {
                Ok(()) => props.Mass(),
                Err(exc) => {
                    let mut r = GeometryServiceResult::new("unresolved", "original_volume_failed");
                    r.diagnostics
                        .insert("error".to_string(), Value::String(exc.to_string()));
                    return r;
                }
            }
        }
    };

    let missing = _boolean_difference_volume(original, reconstructed);
    let miss_status = missing
        .get("op_status")
        .and_then(Value::as_str)
        .unwrap_or("failed");
    if miss_status != "ok" {
        if let Some(fallback) = MERIDIAN_COMPARE_FALLBACK.get() {
            if let Some(res) = fallback(original, reconstructed) {
                return res;
            }
        }
        let mut r = GeometryServiceResult::new("unresolved", format!("missing_cut_{miss_status}"));
        r.diagnostics
            .insert("missing".to_string(), Value::Object(missing));
        return r;
    }

    let excess = _boolean_difference_volume(reconstructed, original);
    let exc_status = excess
        .get("op_status")
        .and_then(Value::as_str)
        .unwrap_or("failed");
    if exc_status != "ok" {
        if let Some(fallback) = MERIDIAN_COMPARE_FALLBACK.get() {
            if let Some(res) = fallback(original, reconstructed) {
                return res;
            }
        }
        let mut r = GeometryServiceResult::new("unresolved", format!("excess_cut_{exc_status}"));
        r.diagnostics
            .insert("excess".to_string(), Value::Object(excess));
        return r;
    }

    let vol = orig_vol.max(1e-12);
    let miss_v = val_f64(missing.get("volume_mm3")).unwrap_or(0.0);
    let exc_v = val_f64(excess.get("volume_mm3")).unwrap_or(0.0);
    let empty_tol = budget_value("boolean_empty_volume_mm3");
    let frac_tol = budget_value("boolean_residual_volume_frac");
    let extent_tol = budget_value("boolean_residual_max_component_extent_mm");

    let miss_empty = miss_v <= empty_tol;
    let exc_empty = exc_v <= empty_tol;
    let miss_ok = miss_empty
        || (miss_v / vol <= frac_tol
            && val_f64(missing.get("max_extent_mm")).unwrap_or(0.0) <= extent_tol);
    let exc_ok = exc_empty
        || (exc_v / vol <= frac_tol
            && val_f64(excess.get("max_extent_mm")).unwrap_or(0.0) <= extent_tol);

    let mut diagnostics = JsonMap::new();
    diagnostics.insert(
        "original_volume_mm3".to_string(),
        serde_json::json!(orig_vol),
    );
    diagnostics.insert("missing".to_string(), Value::Object(missing));
    diagnostics.insert("excess".to_string(), Value::Object(excess));
    diagnostics.insert(
        "missing_empty_agreement".to_string(),
        Value::Bool(miss_empty),
    );
    diagnostics.insert("excess_empty_agreement".to_string(), Value::Bool(exc_empty));
    diagnostics.insert(
        "acceptance_budgets".to_string(),
        Value::Object(budgets_json()),
    );

    if miss_ok && exc_ok {
        let mut res =
            GeometryServiceResult::new("ok", "boolean_within_acceptance_or_empty_agreement");
        res.diagnostics = diagnostics;
        res.payload
            .insert("agreement".to_string(), Value::Bool(true));
        return res;
    }

    let mut res = GeometryServiceResult::new("incomplete", "boolean_residual_exceeds_acceptance");
    res.diagnostics = diagnostics;
    res.payload
        .insert("agreement".to_string(), Value::Bool(false));
    res
}

// py: lathe_cam/geometry_service.py::section_region_to_turning_polylines @ 489056cc9840
pub fn section_region_to_turning_polylines(
    region: &JsonMap<String, Value>,
) -> GeometryServiceResult {
    let outer: Vec<JsonMap<String, Value>> = region
        .get("outer_boundary_rz")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_object().cloned())
        .collect();
    let holes: Vec<Vec<JsonMap<String, Value>>> = region
        .get("hole_boundaries_rz")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|h| {
            h.as_array()
                .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        })
        .collect();
    if outer.is_empty() {
        return GeometryServiceResult::new("unresolved", "empty_outer_boundary");
    }
    let has_additional = region.get("additional_outers").is_some_and(|v| match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
        _ => true,
    });
    if has_additional {
        let mut r = GeometryServiceResult::new(
            "unsupported_profile_representation",
            "multiple_radial_material_outers",
        );
        r.diagnostics.insert(
            "note".to_string(),
            Value::String(
                "TurningProfile v1 cannot represent multiple outer intervals".to_string(),
            ),
        );
        return r;
    }

    let od = _boundary_to_sorted_silhouette(&outer, "od");
    if holes.len() > 1 {
        let mut r = GeometryServiceResult::new(
            "unsupported_profile_representation",
            "multiple_id_holes_not_in_schema",
        );
        r.diagnostics
            .insert("hole_count".to_string(), serde_json::json!(holes.len()));
        return r;
    }
    let id_poly = if holes.len() == 1 {
        _boundary_to_sorted_silhouette(&holes[0], "id")
    } else {
        Vec::new()
    };

    let mut conv_err = _conversion_error_mm(&outer, &od);
    if !holes.is_empty() && !id_poly.is_empty() {
        conv_err = conv_err.max(_conversion_error_mm(&holes[0], &id_poly));
    }
    let tol = budget_value("section_to_profile_tol_mm");
    if conv_err > tol {
        let mut r = GeometryServiceResult::new("unresolved", "section_to_profile_exceeds_budget");
        r.diagnostics.insert(
            "conversion_error_mm".to_string(),
            serde_json::json!(conv_err),
        );
        r.diagnostics
            .insert("budget_mm".to_string(), serde_json::json!(tol));
        return r;
    }

    let mut res = GeometryServiceResult::new("ok", "converted_to_od_id_polyline");
    res.payload.insert(
        "od_polyline".to_string(),
        Value::Array(od.into_iter().map(Value::Object).collect()),
    );
    res.payload.insert(
        "id_polyline".to_string(),
        Value::Array(id_poly.into_iter().map(Value::Object).collect()),
    );
    res.payload.insert(
        "representation_id".to_string(),
        Value::String(CAM_PROFILE_REPRESENTATION_ID.to_string()),
    );
    res.payload.insert(
        "conversion_error_mm".to_string(),
        serde_json::json!(conv_err),
    );
    res
}

// py: lathe_cam/geometry_service.py::verify_cam_profile_against_solid @ af5338c45a3f
pub fn verify_cam_profile_against_solid(
    part_ref: &StepGeometry,
    axis_origin: (f64, f64, f64),
    axis_direction: (f64, f64, f64),
    od_polyline: &[JsonMap<String, Value>],
    id_polyline: Option<&[JsonMap<String, Value>]>,
) -> GeometryServiceResult {
    if part_ref.shape_ref().is_none() {
        return GeometryServiceResult::new("unresolved", "no_brep_shape_on_part_ref");
    }
    if od_polyline.len() < 2 {
        return GeometryServiceResult::new("unresolved", "od_polyline_too_short");
    }
    let outer: Vec<JsonMap<String, Value>> = od_polyline
        .iter()
        .map(|p| {
            let (z, r) = rz_pair(p);
            rz_map(z, r)
        })
        .collect();
    let id_slice = id_polyline.unwrap_or(&[]);
    let outer_closed = _close_od_with_axis(&outer, id_slice);
    let holes: Vec<Vec<JsonMap<String, Value>>> = if id_slice.len() >= 2 {
        vec![id_slice
            .iter()
            .map(|p| {
                let (z, r) = rz_pair(p);
                rz_map(z, r)
            })
            .collect()]
    } else {
        Vec::new()
    };

    let face_res = build_filled_face_from_rz_polylines(
        if !holes.is_empty() {
            &outer
        } else {
            &outer_closed
        },
        &holes,
        axis_origin,
        axis_direction,
    );
    if face_res.status != "ok" {
        return face_res;
    }

    let revol = revolve_material_region(
        &face_res.payload,
        face_res.filled_face.as_deref(),
        axis_origin,
        axis_direction,
    );
    if revol.status != "ok" {
        return revol;
    }

    let mut compare = compare_solids(
        part_ref.shape_ref(),
        revol.solid.as_deref(),
        part_ref.volume,
    );
    compare.diagnostics.insert(
        "representation_id".to_string(),
        Value::String(CAM_PROFILE_REPRESENTATION_ID.to_string()),
    );
    compare
        .diagnostics
        .insert("revolve".to_string(), Value::Object(revol.diagnostics));
    compare
        .diagnostics
        .insert("face".to_string(), Value::Object(face_res.diagnostics));
    compare.payload.insert(
        "representation_id".to_string(),
        Value::String(CAM_PROFILE_REPRESENTATION_ID.to_string()),
    );
    compare.payload.insert(
        "coverage_method".to_string(),
        Value::String("section_revolve_boolean".to_string()),
    );
    compare
}

// ----- helpers -----------------------------------------------------------------

// py: lathe_cam/geometry_service.py::_as_xyz @ 35abd08f5745
pub fn _as_xyz(value: (f64, f64, f64)) -> (f64, f64, f64) {
    (value.0, value.1, value.2)
}

// py: lathe_cam/geometry_service.py::_normalize @ 5c4e9cf3bdbd
pub fn _normalize(v: (f64, f64, f64)) -> Option<(f64, f64, f64)> {
    let n = (v.0 * v.0 + v.1 * v.1 + v.2 * v.2).sqrt();
    if n < 1e-15 {
        return None;
    }
    Some((v.0 / n, v.1 / n, v.2 / n))
}

// py: lathe_cam/geometry_service.py::_dot @ 5671ae02c5b7
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: lathe_cam/geometry_service.py::_sub @ a46f13ab7705
pub fn _sub(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}

// py: lathe_cam/geometry_service.py::_cross @ 4cfcaca2310d
pub fn _cross(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

// py: lathe_cam/geometry_service.py::_perpendicular @ 2712c03d2bbf
pub fn _perpendicular(direction: (f64, f64, f64)) -> Option<(f64, f64, f64)> {
    let raw = if direction.0.abs() < 0.9 {
        _cross(direction, (1.0, 0.0, 0.0))
    } else {
        _cross(direction, (0.0, 1.0, 0.0))
    };
    _normalize(raw)
}

// py: lathe_cam/geometry_service.py::_point_to_zr @ 0ce2e6e183d6
pub fn _point_to_zr(
    point: (f64, f64, f64),
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> (f64, f64) {
    let delta = _sub(point, origin);
    let z_mm = _dot(delta, direction);
    let radial = _sub(
        delta,
        (direction.0 * z_mm, direction.1 * z_mm, direction.2 * z_mm),
    );
    let mut r_mm = (radial.0 * radial.0 + radial.1 * radial.1 + radial.2 * radial.2).sqrt();
    let perp = _perpendicular(direction).unwrap_or((0.0, 0.0, 1.0));
    let sense = _dot(_cross(direction, radial), perp);
    if sense < 0.0 {
        r_mm = -r_mm;
    }
    (z_mm, r_mm)
}

// py: lathe_cam/geometry_service.py::_zr_to_point @ 6f597a244b41
pub fn _zr_to_point(
    z_mm: f64,
    r_mm: f64,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    normal: (f64, f64, f64),
) -> (f64, f64, f64) {
    let y_dir = _normalize(_cross(normal, direction)).unwrap_or(normal);
    (
        origin.0 + direction.0 * z_mm + y_dir.0 * r_mm,
        origin.1 + direction.1 * z_mm + y_dir.1 * r_mm,
        origin.2 + direction.2 * z_mm + y_dir.2 * r_mm,
    )
}

// py: lathe_cam/geometry_service.py::_shape_span_mm @ 3a1b8bfcb0f6
pub fn _shape_span_mm(part_ref: &StepGeometry) -> f64 {
    let (Some(bmin), Some(bmax)) = (part_ref.bounds_min, part_ref.bounds_max) else {
        return 100.0;
    };
    (bmax.0 - bmin.0)
        .abs()
        .max((bmax.1 - bmin.1).abs())
        .max((bmax.2 - bmin.2).abs())
}

// py: lathe_cam/geometry_service.py::_boundaries_from_section_samples @ 5f867d1a3425
pub fn _boundaries_from_section_samples(
    edge_polylines: &[Vec<JsonMap<String, Value>>],
) -> (
    Vec<JsonMap<String, Value>>,
    Vec<Vec<JsonMap<String, Value>>>,
    JsonMap<String, Value>,
) {
    let mut pts: Vec<(f64, f64)> = Vec::new();
    for poly in edge_polylines {
        for p in poly {
            let (z_mm, r_mm) = rz_pair(p);
            pts.push((z_mm, r_mm.abs()));
        }
    }
    if pts.len() < 4 {
        let mut diag = JsonMap::new();
        diag.insert("point_count".to_string(), serde_json::json!(pts.len()));
        return (Vec::new(), Vec::new(), diag);
    }

    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| (-a.1).total_cmp(&(-b.1))));
    let z_tol = 0.05;
    let mut od_map: BTreeMap<PyFloat, f64> = BTreeMap::new();
    for &(z_mm, r_mm) in &pts {
        let key = PyFloat((py_round0(z_mm / z_tol).unwrap_or(0) as f64) * z_tol);
        let entry = od_map.entry(key).or_insert(0.0);
        if r_mm > *entry {
            *entry = r_mm;
        }
    }
    let outer: Vec<JsonMap<String, Value>> = od_map.iter().map(|(&z, &r)| rz_map(z.0, r)).collect();

    let mut id_map: BTreeMap<PyFloat, f64> = BTreeMap::new();
    for &(z_mm, r_mm) in &pts {
        let key = PyFloat((py_round0(z_mm / z_tol).unwrap_or(0) as f64) * z_tol);
        let Some(&od_r) = od_map.get(&key) else {
            continue;
        };
        if r_mm < od_r - 0.2 && r_mm > 1e-6 {
            id_map
                .entry(key)
                .and_modify(|prev| {
                    if r_mm < *prev {
                        *prev = r_mm;
                    }
                })
                .or_insert(r_mm);
        }
    }
    let mut holes: Vec<Vec<JsonMap<String, Value>>> = Vec::new();
    if id_map.len() >= 2 {
        holes.push(id_map.iter().map(|(&z, &r)| rz_map(z.0, r)).collect());
    }
    let mut diag = JsonMap::new();
    diag.insert("od_samples".to_string(), serde_json::json!(outer.len()));
    diag.insert("id_samples".to_string(), serde_json::json!(id_map.len()));
    (outer, holes, diag)
}

// py: lathe_cam/geometry_service.py::_boundary_to_sorted_silhouette @ c6f9e51154c9
pub fn _boundary_to_sorted_silhouette(
    boundary: &[JsonMap<String, Value>],
    side: &str,
) -> Vec<JsonMap<String, Value>> {
    let raw: Vec<(f64, f64)> = boundary
        .iter()
        .map(|p| {
            let (z, r) = rz_pair(p);
            (z, r.abs())
        })
        .collect();
    let pts = py_sorted_by_key(raw, |&(z, _)| PyFloat(z), false);
    let mut merged: Vec<(f64, f64)> = Vec::new();
    for (z, r) in pts {
        if let Some(last) = merged.last_mut() {
            if (last.0 - z).abs() < 0.05 {
                if side == "od" {
                    last.1 = last.1.max(r);
                } else {
                    last.1 = last.1.min(r);
                }
                continue;
            }
        }
        merged.push((z, r));
    }
    merged.into_iter().map(|(z, r)| rz_map(z, r)).collect()
}

// py: lathe_cam/geometry_service.py::_conversion_error_mm @ cdf05dcd7c6d
pub fn _conversion_error_mm(
    source: &[JsonMap<String, Value>],
    simplified: &[JsonMap<String, Value>],
) -> f64 {
    if source.is_empty() || simplified.is_empty() {
        return 0.0;
    }
    let mut err = 0.0_f64;
    for p in source {
        let (z_mm, r_raw) = rz_pair(p);
        let r_mm = r_raw.abs();
        if let Some(r_s) = _radius_at_z(simplified, z_mm) {
            err = err.max((r_mm - r_s).abs());
        }
    }
    err
}

// py: lathe_cam/geometry_service.py::_radius_at_z @ 79b609396172
pub fn _radius_at_z(poly: &[JsonMap<String, Value>], z_mm: f64) -> Option<f64> {
    if poly.is_empty() {
        return None;
    }
    let (z_first, r_first) = rz_pair(&poly[0]);
    if z_mm <= z_first {
        return Some(r_first);
    }
    let (z_last, r_last) = rz_pair(poly.last().unwrap());
    if z_mm >= z_last {
        return Some(r_last);
    }
    for w in poly.windows(2) {
        let (za, ra) = rz_pair(&w[0]);
        let (zb, rb) = rz_pair(&w[1]);
        if (za <= z_mm && z_mm <= zb) || (zb <= z_mm && z_mm <= za) {
            let dz = zb - za;
            if dz.abs() < 1e-12 {
                return Some(ra.max(rb));
            }
            let t = (z_mm - za) / dz;
            return Some(ra + t * (rb - ra));
        }
    }
    None
}

// py: lathe_cam/geometry_service.py::_close_od_with_axis @ 8470858d0c9e
pub fn _close_od_with_axis(
    od: &[JsonMap<String, Value>],
    id_poly: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    if od.len() < 2 {
        return od.to_vec();
    }
    let mut pts: Vec<JsonMap<String, Value>> = od.to_vec();
    let z0 = rz_pair(&pts[0]).0;
    let z1 = rz_pair(pts.last().unwrap()).0;
    if id_poly.len() >= 2 {
        for p in id_poly.iter().rev() {
            let (z, r) = rz_pair(p);
            pts.push(rz_map(z, r));
        }
    } else {
        pts.push(rz_map(z1, 0.0));
        pts.push(rz_map(z0, 0.0));
    }
    pts
}

// py: lathe_cam/geometry_service.py::_make_filled_face_on_plane @ 9ad701d57df7
pub fn _make_filled_face_on_plane(
    outer_rz: &[JsonMap<String, Value>],
    holes_rz: &[Vec<JsonMap<String, Value>>],
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    normal: (f64, f64, f64),
) -> (JsonMap<String, Value>, Option<TopoDS_Shape>) {
    let closed = _close_od_with_axis(outer_rz, holes_rz.first().map(Vec::as_slice).unwrap_or(&[]));
    if closed.len() < 3 {
        let mut m = JsonMap::new();
        m.insert("status".to_string(), Value::String("fail".to_string()));
        m.insert(
            "reason".to_string(),
            Value::String("outer_too_short".to_string()),
        );
        return (m, None);
    }

    let wire_from_rz = |poly: &[JsonMap<String, Value>]| -> Option<TopoDS_Wire> {
        let mut pts = poly.to_vec();
        if let (Some(first), Some(last)) = (pts.first(), pts.last()) {
            let (z0, r0) = rz_pair(first);
            let (z1, r1) = rz_pair(last);
            if first != last && ((z0 - z1).abs() > 1e-9 || (r0 - r1).abs() > 1e-9) {
                pts.push(first.clone());
            }
        }
        let mut maker = BRepBuilderAPI_MakePolygon::new();
        for p in &pts {
            let (z, r) = rz_pair(p);
            let xyz = _zr_to_point(z, r, origin, direction, normal);
            if maker.Add(&gp_Pnt::new(xyz.0, xyz.1, xyz.2)).is_err() {
                return None;
            }
        }
        if !maker.IsDone() {
            return None;
        }
        maker.Wire().ok()
    };

    let min_outer_r = outer_rz
        .iter()
        .map(|p| rz_pair(p).1)
        .fold(f64::INFINITY, f64::min);
    let (outer_wire_poly, hole_wires) = if holes_rz.len() == 1 && min_outer_r > 0.05 {
        (_close_od_with_axis(outer_rz, &holes_rz[0]), Vec::new())
    } else {
        let mut hws = Vec::new();
        for hole in holes_rz {
            if let Some(hw) = wire_from_rz(hole) {
                hws.push(hw);
            }
        }
        (_close_od_with_axis(outer_rz, &[]), hws)
    };

    let Some(outer_wire) = wire_from_rz(&outer_wire_poly) else {
        let mut m = JsonMap::new();
        m.insert("status".to_string(), Value::String("fail".to_string()));
        m.insert(
            "reason".to_string(),
            Value::String("outer_wire_failed".to_string()),
        );
        return (m, None);
    };

    match (|| -> Result<(JsonMap<String, Value>, TopoDS_Shape), String> {
        let mut face_maker =
            BRepBuilderAPI_MakeFace::from_wire(&outer_wire, true).map_err(|e| e.to_string())?;
        if !face_maker.IsDone() {
            return Err("make_face_failed".to_string());
        }
        for hw in &hole_wires {
            let _ = face_maker.Add(hw);
        }
        let face = face_maker.Face().map_err(|e| e.to_string())?;
        let analyzer = BRepCheck_Analyzer::new(&face).map_err(|e| e.to_string())?;
        let mut m = JsonMap::new();
        m.insert("status".to_string(), Value::String("ok".to_string()));
        if !analyzer.IsValid() {
            m.insert(
                "warning".to_string(),
                Value::String("face_check_invalid".to_string()),
            );
        }
        Ok((m, face))
    })() {
        Ok((m, face)) => (m, Some(face)),
        Err(ref msg) if msg == "make_face_failed" => {
            let mut m = JsonMap::new();
            m.insert("status".to_string(), Value::String("fail".to_string()));
            m.insert(
                "reason".to_string(),
                Value::String("make_face_failed".to_string()),
            );
            (m, None)
        }
        Err(err) => {
            let mut m = JsonMap::new();
            m.insert("status".to_string(), Value::String("fail".to_string()));
            m.insert(
                "reason".to_string(),
                Value::String("make_face_exception".to_string()),
            );
            m.insert("error".to_string(), Value::String(err));
            (m, None)
        }
    }
}

// py: lathe_cam/geometry_service.py::_boolean_difference_volume @ 59aa684dfc5f
pub fn _boolean_difference_volume(
    subject: &TopoDS_Shape,
    tool: &TopoDS_Shape,
) -> JsonMap<String, Value> {
    match (|| -> Result<JsonMap<String, Value>, String> {
        let mut cut = BRepAlgoAPI_Cut::new(subject, tool).map_err(|e| e.to_string())?;
        cut.Build().map_err(|e| e.to_string())?;
        if !cut.IsDone() {
            let mut m = JsonMap::new();
            m.insert("op_status".to_string(), Value::String("failed".to_string()));
            m.insert("volume_mm3".to_string(), Value::Null);
            m.insert("max_extent_mm".to_string(), Value::Null);
            return Ok(m);
        }
        let result = cut.Shape().map_err(|e| e.to_string())?;
        if result.IsNull() {
            let mut m = JsonMap::new();
            m.insert("op_status".to_string(), Value::String("ok".to_string()));
            m.insert("volume_mm3".to_string(), serde_json::json!(0.0));
            m.insert("max_extent_mm".to_string(), serde_json::json!(0.0));
            m.insert("empty_result".to_string(), Value::Bool(true));
            return Ok(m);
        }
        let mut props = GProp_GProps::new();
        brepgprop::VolumeProperties(&result, &mut props).map_err(|e| e.to_string())?;
        let volume = props.Mass();
        let mut bbox = Bnd_Box::new();
        brepbndlib::Add(&result, &mut bbox).map_err(|e| e.to_string())?;
        let extent = if bbox.IsVoid() {
            0.0
        } else {
            let (xmin, ymin, zmin, xmax, ymax, zmax) = bbox.Get().map_err(|e| e.to_string())?;
            (xmax - xmin).max(ymax - ymin).max(zmax - zmin)
        };
        let mut solid_count: i64 = 0;
        let mut exp = TopExp_Explorer::new(&result, TopAbs_SOLID).map_err(|e| e.to_string())?;
        while exp.More() {
            solid_count += 1;
            exp.Next();
        }
        let mut m = JsonMap::new();
        m.insert("op_status".to_string(), Value::String("ok".to_string()));
        m.insert("volume_mm3".to_string(), serde_json::json!(volume));
        m.insert("max_extent_mm".to_string(), serde_json::json!(extent));
        m.insert("solid_count".to_string(), serde_json::json!(solid_count));
        m.insert(
            "empty_result".to_string(),
            Value::Bool(volume <= budget_value("boolean_empty_volume_mm3")),
        );
        Ok(m)
    })() {
        Ok(m) => m,
        Err(err) => {
            let mut m = JsonMap::new();
            m.insert(
                "op_status".to_string(),
                Value::String("exception".to_string()),
            );
            m.insert("volume_mm3".to_string(), Value::Null);
            m.insert("max_extent_mm".to_string(), Value::Null);
            m.insert("error".to_string(), Value::String(err));
            m
        }
    }
}
