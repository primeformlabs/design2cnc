//! Sheet-metal flat-pattern DXF export and validation.

use std::collections::BTreeSet;

use sc_py::{py_round, IndexMap, JsonMap, Value};
use sha2::{Digest, Sha256};

use crate::sheet_unfold::_polygons_overlap_interior;

pub const DXF_EXPORTER_VERSION: &str = "sheet-flat-pattern-dxf/v5";
pub const DXF_ACAD_VERSION: &str = "AC1024";
pub const DXF_LAYERS: [&str; 6] = [
    "CUT_OUTER",
    "CUT_INNER",
    "BEND_UP",
    "BEND_DOWN",
    "FORM",
    "MARK",
];
pub const DEFAULT_K_FACTOR: f64 = 0.33;

pub const DXF_SUBCLASS_MARKERS: &[(&str, &[&str])] = &[
    ("LWPOLYLINE", &["AcDbEntity", "AcDbPolyline"]),
    ("LINE", &["AcDbEntity", "AcDbLine"]),
    ("TEXT", &["AcDbEntity", "AcDbText"]),
    ("CIRCLE", &["AcDbEntity", "AcDbCircle"]),
];

pub const DXF_BLOCKER_MESSAGES: &[(&str, &str)] = &[
    (
        "approved_bend_rule_required",
        "Production DXF is deferred until an approved bend rule is configured for this part.",
    ),
    (
        "refold_validation_required",
        "Production DXF is deferred until refold validation confirms cut-then-bend geometry.",
    ),
    (
        "closed_cycle_missing_seam",
        "The sheet panels form a closed cycle with no provable opening seam, so unfolding is blocked.",
    ),
    (
        "zero_radius_bend",
        "A nominal zero-radius bend cannot produce an exact physical sheet-metal flat pattern.",
    ),
    (
        "inconsistent_sheet_thickness",
        "Detected wall spacing is inconsistent; one continuous blank cannot be proven.",
    ),
    (
        "unsupported_formed_feature",
        "Non-planar, non-cylindrical surface area exceeds the safe geometry-only unfolding limit.",
    ),
    (
        "branched_sheet_topology",
        "Branched sheet topology cannot be unfolded with the current panel-graph method.",
    ),
    (
        "flat_pattern_unavailable",
        "Flat pattern could not be generated from this STEP geometry.",
    ),
    (
        "no_valid_outer_contour",
        "Unfold did not produce a valid outer contour for DXF export.",
    ),
    (
        "flange_inside_out",
        "A flange unfolded on the wrong side of its parent wall; flat pattern may be unreliable.",
    ),
    (
        "flange_laid_backward",
        "A flange overlaps the parent panel or the bend strip. Production DXF is blocked.",
    ),
    (
        "self_overlapping_flanges",
        "The unfolded flanges overlap. Production DXF is blocked.",
    ),
    (
        "flat_length_mismatch",
        "The flat length does not agree with the validation length. Production DXF is blocked.",
    ),
    (
        "hem_rule_required",
        "A hem needs the approved hem bend rule before its flat length is verified. Production DXF is blocked.",
    ),
];

pub const UNSAFE_FLAT_PATTERN_CODES: &[&str] = &[
    "flange_inside_out",
    "flange_laid_backward",
    "flat_length_mismatch",
    "self_overlapping_flanges",
];

pub const UNFOLD_WARNING_MESSAGES: &[(&str, &str)] = &[
    (
        "flange_inside_out",
        "A flange unfolded on the wrong side of its parent wall (inside-out placement).",
    ),
    (
        "boolean_outline_dropped_flanges",
        "Outline union dropped one or more flanges; flat pattern may be incomplete.",
    ),
    (
        "self_overlapping_flanges",
        "Unfolded flanges overlap in the flat pattern.",
    ),
    (
        "flange_laid_backward",
        "A flange overlaps the parent panel or the bend strip.",
    ),
    (
        "flat_length_mismatch",
        "The flat length does not agree with the validation length.",
    ),
    (
        "missing_bend_edge",
        "A bend edge could not be located on the parent panel.",
    ),
    (
        "missing_child_contour",
        "A child panel contour is missing after unfold.",
    ),
];

#[derive(Debug, Clone, PartialEq)]
pub struct DxfDownloadUnavailable {
    pub code: String,
    pub detail: String,
    pub blockers: Vec<JsonMap<String, Value>>,
}

impl std::fmt::Display for DxfDownloadUnavailable {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.detail)
    }
}

impl std::error::Error for DxfDownloadUnavailable {}

impl DxfDownloadUnavailable {
    // py: classifier/sheet_dxf.py::DxfDownloadUnavailable.__init__ @ 738e00cd75f1
    pub fn __init__(code: String, detail: String, blockers: Vec<JsonMap<String, Value>>) -> Self {
        Self {
            code,
            detail,
            blockers,
        }
    }
}

fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((n >> 6) & 63) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(n & 63) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

fn sha256_hex(data: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(data);
    hex::encode(hasher.finalize())
}

fn capitalize_first(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        None => String::new(),
        Some(c) => c.to_uppercase().collect::<String>() + &chars.as_str().to_lowercase(),
    }
}

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

// py: classifier/sheet_dxf.py::_blocker_message @ 5fbe11afdd81
pub fn _blocker_message(code: &str, issues: Option<&[JsonMap<String, Value>]>) -> String {
    if let Some(items) = issues {
        for item in items {
            if item.get("code").and_then(Value::as_str) == Some(code) {
                if let Some(msg) = item.get("message") {
                    if value_is_truthy(msg) {
                        return match msg {
                            Value::String(s) => s.clone(),
                            other => other.to_string(),
                        };
                    }
                }
            }
        }
    }
    for &(k, v) in DXF_BLOCKER_MESSAGES {
        if k == code {
            return v.to_string();
        }
    }
    format!("{}.", capitalize_first(&code.replace('_', " ")))
}

// py: classifier/sheet_dxf.py::_format_blockers @ b4bcf4ec1c84
pub fn _format_blockers(
    codes: &[String],
    issues: Option<&[JsonMap<String, Value>]>,
) -> Vec<JsonMap<String, Value>> {
    codes
        .iter()
        .map(|code| {
            let mut m = JsonMap::new();
            m.insert("code".to_string(), Value::String(code.clone()));
            m.insert(
                "message".to_string(),
                Value::String(_blocker_message(code, issues)),
            );
            m
        })
        .collect()
}

// py: classifier/sheet_dxf.py::_production_dxf_blockers @ 18787e335dc4
pub fn _production_dxf_blockers(blank: &JsonMap<String, Value>) -> Vec<String> {
    let mut blockers: Vec<String> = blank
        .get("production_dxf_blockers")
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|v| v.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default();
    if let Some(failure_code) = blank
        .get("flat_pattern_failure")
        .and_then(Value::as_object)
        .and_then(|f| f.get("code"))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
    {
        blockers.push("flat_pattern_unavailable".to_string());
        if UNSAFE_FLAT_PATTERN_CODES.contains(&failure_code) {
            blockers.push(failure_code.to_string());
        }
    }
    if let Some(validation) = blank
        .get("flat_pattern")
        .and_then(Value::as_object)
        .and_then(|fp| fp.get("validation"))
        .and_then(Value::as_object)
    {
        if let Some(warns) = validation.get("warnings").and_then(Value::as_array) {
            for warning in warns {
                let text = match warning {
                    Value::String(s) => s.clone(),
                    other => other.to_string(),
                };
                let code = text.split(':').next().unwrap_or("");
                if UNSAFE_FLAT_PATTERN_CODES.contains(&code) {
                    blockers.push(code.to_string());
                }
            }
        }
        for &code in UNSAFE_FLAT_PATTERN_CODES {
            if validation.get(code).map(value_is_truthy).unwrap_or(false) {
                blockers.push(code.to_string());
            }
        }
        if validation
            .get("overlap_detected")
            .map(value_is_truthy)
            .unwrap_or(false)
        {
            blockers.push("self_overlapping_flanges".to_string());
        }
        if validation.get("flat_length_matches") == Some(&Value::Bool(false)) {
            blockers.push("flat_length_mismatch".to_string());
        }
    }
    if let Some(issues) = blank.get("issues").and_then(Value::as_array) {
        for issue_val in issues {
            if let Some(code) = issue_val
                .as_object()
                .and_then(|i| i.get("code"))
                .and_then(Value::as_str)
            {
                if UNSAFE_FLAT_PATTERN_CODES.contains(&code) {
                    blockers.push(code.to_string());
                }
            }
        }
    }
    if blockers.iter().any(|c| c == "self_overlapping_flanges") {
        let flanges: Vec<Vec<[f64; 2]>> = blank
            .get("flat_pattern")
            .and_then(Value::as_object)
            .and_then(|fp| fp.get("flange_contours"))
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .map(|val| {
                        _points(Some(val))
                            .into_iter()
                            .map(|(x, y)| [x, y])
                            .collect::<Vec<[f64; 2]>>()
                    })
                    .filter(|pts| pts.len() >= 3)
                    .collect()
            })
            .unwrap_or_default();
        let mut overlap_confirmed = false;
        'outer: for (index, first) in flanges.iter().enumerate() {
            for second in &flanges[index + 1..] {
                if _polygons_overlap_interior(first, second, 1e-6) {
                    overlap_confirmed = true;
                    break 'outer;
                }
            }
        }
        if flanges.len() >= 2 && !overlap_confirmed {
            blockers.retain(|code| code != "self_overlapping_flanges");
        }
    }
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut unique: Vec<String> = Vec::new();
    for code in blockers {
        if seen.insert(code.clone()) {
            unique.push(code);
        }
    }
    unique
}

// py: classifier/sheet_dxf.py::build_blank_dxf_response @ f401e9727427
pub fn build_blank_dxf_response(
    blank: &JsonMap<String, Value>,
    hole_plan: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let issues: Vec<JsonMap<String, Value>> = blank
        .get("issues")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let blockers = _production_dxf_blockers(blank);
    let flat_preview = build_flat_pattern_preview(blank);
    let has_contour = flat_preview.is_some();

    let unfold_failure = blank.get("flat_pattern_failure").and_then(Value::as_object);
    let mut dxf_ready = blank
        .get("production_dxf_ready")
        .map(value_is_truthy)
        .unwrap_or(false)
        && blockers.is_empty()
        && has_contour;
    let mut dxf: Option<JsonMap<String, Value>> = None;
    let mut preview_dxf: Option<JsonMap<String, Value>> = None;

    if dxf_ready && has_contour {
        match export_flat_pattern_dxf(blank, hole_plan) {
            Ok((contents, metadata)) => {
                let mut m = JsonMap::new();
                m.insert("encoding".to_string(), Value::String("base64".to_string()));
                m.insert(
                    "content".to_string(),
                    Value::String(base64_encode(&contents)),
                );
                m.insert("metadata".to_string(), Value::Object(metadata));
                m.insert(
                    "release".to_string(),
                    Value::String("production".to_string()),
                );
                dxf = Some(m);
            }
            Err(_) => {
                dxf_ready = false;
            }
        }
    }

    if !dxf_ready && has_contour {
        match export_preview_dxf(blank, hole_plan) {
            Ok((contents, metadata)) => {
                let mut m = JsonMap::new();
                m.insert("encoding".to_string(), Value::String("base64".to_string()));
                m.insert(
                    "content".to_string(),
                    Value::String(base64_encode(&contents)),
                );
                m.insert("metadata".to_string(), Value::Object(metadata));
                m.insert("release".to_string(), Value::String("preview".to_string()));
                preview_dxf = Some(m);
            }
            Err(_) => {
                preview_dxf = None;
            }
        }
    }

    let dxf_status = if dxf_ready && dxf.is_some() {
        "ready"
    } else if preview_dxf.is_some() {
        "preview_available"
    } else if !blockers.is_empty() || !has_contour {
        if !blockers.is_empty() {
            "blocked"
        } else {
            "unavailable"
        }
    } else {
        "unavailable"
    };

    let mut formatted_blockers = _format_blockers(&blockers, Some(&issues));
    if dxf_status == "unavailable" {
        if let Some(uf) = unfold_failure {
            if let Some(msg) = uf.get("message").filter(|v| value_is_truthy(v)) {
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String(
                        uf.get("code")
                            .and_then(Value::as_str)
                            .unwrap_or("flat_pattern_unavailable")
                            .to_string(),
                    ),
                );
                b.insert(
                    "message".to_string(),
                    Value::String(match msg {
                        Value::String(s) => s.clone(),
                        other => other.to_string(),
                    }),
                );
                formatted_blockers.push(b);
            }
        }
    }

    let mut out = JsonMap::new();
    out.insert(
        "dxf_status".to_string(),
        Value::String(dxf_status.to_string()),
    );
    out.insert("dxf_ready".to_string(), Value::Bool(dxf_ready));
    out.insert(
        "dxf_blockers".to_string(),
        Value::Array(formatted_blockers.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "dxf".to_string(),
        dxf.map(Value::Object).unwrap_or(Value::Null),
    );
    out.insert(
        "preview_dxf".to_string(),
        preview_dxf.map(Value::Object).unwrap_or(Value::Null),
    );
    out
}

#[derive(Debug)]
pub enum DxfDownloadError {
    ValueError(String),
    Unavailable(DxfDownloadUnavailable),
}

// py: classifier/sheet_dxf.py::resolve_dxf_download @ 65937aff742a
pub fn resolve_dxf_download(
    blank: &JsonMap<String, Value>,
    release: &str,
    hole_plan: Option<&JsonMap<String, Value>>,
) -> Result<(Vec<u8>, JsonMap<String, Value>, &'static str), DxfDownloadError> {
    if !matches!(release, "auto" | "production" | "preview") {
        return Err(DxfDownloadError::ValueError(format!(
            "Unsupported DXF release: {release}"
        )));
    }

    let get_blockers = || -> Vec<JsonMap<String, Value>> {
        build_blank_dxf_response(blank, None)
            .get("dxf_blockers")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default()
    };

    if matches!(release, "auto" | "production")
        && blank
            .get("production_dxf_ready")
            .map(value_is_truthy)
            .unwrap_or(false)
    {
        match export_flat_pattern_dxf(blank, hole_plan) {
            Ok((contents, metadata)) => return Ok((contents, metadata, "production")),
            Err(_) => {
                if release == "production" {
                    return Err(DxfDownloadError::Unavailable(
                        DxfDownloadUnavailable::__init__(
                            "production_dxf_unavailable".to_string(),
                            "Production DXF is not available for this blank.".to_string(),
                            get_blockers(),
                        ),
                    ));
                }
            }
        }
    }

    if matches!(release, "auto" | "preview") {
        match export_preview_dxf(blank, hole_plan) {
            Ok((contents, metadata)) => return Ok((contents, metadata, "preview")),
            Err(_) => {
                if release == "preview" {
                    return Err(DxfDownloadError::Unavailable(
                        DxfDownloadUnavailable::__init__(
                            "preview_dxf_unavailable".to_string(),
                            "Preview DXF is not available for this blank.".to_string(),
                            get_blockers(),
                        ),
                    ));
                }
            }
        }
    }

    Err(DxfDownloadError::Unavailable(
        DxfDownloadUnavailable::__init__(
            "dxf_unavailable".to_string(),
            "No DXF is available for this blank.".to_string(),
            get_blockers(),
        ),
    ))
}

// py: classifier/sheet_dxf.py::build_flat_pattern_preview @ 2a1a381ec0ae
pub fn build_flat_pattern_preview(
    blank: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let pattern = blank.get("flat_pattern")?.as_object()?;
    let outer = _points(pattern.get("outer_contour"));
    if outer.len() < 3 {
        return None;
    }
    let mut bend_lines: Vec<Value> = Vec::new();
    if let Some(raw_lines) = pattern.get("bend_lines").and_then(Value::as_array) {
        for bend_val in raw_lines {
            let Some(bend) = bend_val.as_object() else {
                continue;
            };
            let pair_val = Value::Array(vec![
                bend.get("start").cloned().unwrap_or(Value::Null),
                bend.get("end").cloned().unwrap_or(Value::Null),
            ]);
            let points = _points(Some(&pair_val));
            if points.len() != 2 {
                continue;
            }
            let dir_str = match bend.get("direction") {
                Some(Value::String(s)) if s.to_lowercase() == "down" => "down",
                _ => "up",
            };
            let mut entry = JsonMap::new();
            entry.insert(
                "id".to_string(),
                bend.get("id").cloned().unwrap_or(Value::Null),
            );
            entry.insert(
                "start".to_string(),
                serde_json::json!([points[0].0, points[0].1]),
            );
            entry.insert(
                "end".to_string(),
                serde_json::json!([points[1].0, points[1].1]),
            );
            entry.insert("direction".to_string(), Value::String(dir_str.to_string()));
            entry.insert(
                "bend_zone_width".to_string(),
                bend.get("bend_zone_width").cloned().unwrap_or(Value::Null),
            );
            for key in ["dfm_start", "dfm_end"] {
                let one_val = Value::Array(vec![bend.get(key).cloned().unwrap_or(Value::Null)]);
                let dfm_points = _points(Some(&one_val));
                if dfm_points.len() == 1 {
                    entry.insert(
                        key.to_string(),
                        serde_json::json!([dfm_points[0].0, dfm_points[0].1]),
                    );
                }
            }
            bend_lines.push(Value::Object(entry));
        }
    }

    let internal_contours: Vec<Value> = pattern
        .get("internal_contours")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .map(|v| _points(Some(v)))
                .filter(|loop_| loop_.len() >= 3)
                .map(|loop_| {
                    Value::Array(
                        loop_
                            .into_iter()
                            .map(|(x, y)| serde_json::json!([x, y]))
                            .collect(),
                    )
                })
                .collect()
        })
        .unwrap_or_default();

    let flange_contours: Vec<Value> = pattern
        .get("flange_contours")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .map(|v| _points(Some(v)))
                .filter(|loop_| loop_.len() >= 3)
                .map(|loop_| {
                    Value::Array(
                        loop_
                            .into_iter()
                            .map(|(x, y)| serde_json::json!([x, y]))
                            .collect(),
                    )
                })
                .collect()
        })
        .unwrap_or_default();

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        pattern
            .get("schema_version")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "outer_contour".to_string(),
        Value::Array(
            outer
                .into_iter()
                .map(|(x, y)| serde_json::json!([x, y]))
                .collect(),
        ),
    );
    out.insert(
        "internal_contours".to_string(),
        Value::Array(internal_contours),
    );
    out.insert("flange_contours".to_string(), Value::Array(flange_contours));
    out.insert(
        "flange_panel_ids".to_string(),
        pattern
            .get("flange_panel_ids")
            .filter(|v| value_is_truthy(v))
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert("bend_lines".to_string(), Value::Array(bend_lines));
    out.insert(
        "method".to_string(),
        pattern.get("method").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "k_factor".to_string(),
        pattern.get("k_factor").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "bbox_mm".to_string(),
        pattern.get("bbox_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "validation".to_string(),
        pattern.get("validation").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "units".to_string(),
        pattern
            .get("units")
            .filter(|v| value_is_truthy(v))
            .cloned()
            .unwrap_or_else(|| Value::String("mm".to_string())),
    );
    out.insert(
        "scale".to_string(),
        pattern
            .get("scale")
            .filter(|v| value_is_truthy(v))
            .cloned()
            .unwrap_or_else(|| Value::String("1:1".to_string())),
    );
    Some(out)
}

// py: classifier/sheet_dxf.py::export_preview_dxf @ 3d52f43971e7
pub fn export_preview_dxf(
    blank: &JsonMap<String, Value>,
    hole_plan: Option<&JsonMap<String, Value>>,
) -> Result<(Vec<u8>, JsonMap<String, Value>), String> {
    _export_flat_pattern_dxf(blank, "preview", hole_plan)
}

// py: classifier/sheet_dxf.py::export_flat_pattern_dxf @ 8e2d55c834fb
pub fn export_flat_pattern_dxf(
    blank: &JsonMap<String, Value>,
    hole_plan: Option<&JsonMap<String, Value>>,
) -> Result<(Vec<u8>, JsonMap<String, Value>), String> {
    let blockers = _production_dxf_blockers(blank);
    if !blank
        .get("production_dxf_ready")
        .map(value_is_truthy)
        .unwrap_or(false)
        || !blockers.is_empty()
    {
        let detail = if blockers.is_empty() {
            "production_release_not_proven".to_string()
        } else {
            blockers.join(", ")
        };
        return Err(format!("Production DXF is blocked: {detail}"));
    }
    _export_flat_pattern_dxf(blank, "production", hole_plan)
}

// py: classifier/sheet_dxf.py::_export_flat_pattern_dxf @ 693b91e2dbe4
pub fn _export_flat_pattern_dxf(
    blank: &JsonMap<String, Value>,
    release: &str,
    hole_plan: Option<&JsonMap<String, Value>>,
) -> Result<(Vec<u8>, JsonMap<String, Value>), String> {
    let empty_map = JsonMap::new();
    let pattern = blank
        .get("flat_pattern")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let outer = _points(pattern.get("outer_contour"));
    if outer.len() < 3 {
        let label = if release == "production" {
            "production"
        } else {
            "preview"
        };
        return Err(format!("A {label} DXF requires one valid outer contour"));
    }
    let contour_actions = hole_plan
        .and_then(|hp| hp.get("contour_actions"))
        .and_then(Value::as_object);
    let internal: Vec<(usize, Vec<(f64, f64)>)> = pattern
        .get("internal_contours")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .enumerate()
                .map(|(idx, val)| (idx, _points(Some(val))))
                .filter(|(_, loop_)| loop_.len() >= 3)
                .collect()
        })
        .unwrap_or_default();
    let k_factor = _number(pattern.get("k_factor")).unwrap_or(DEFAULT_K_FACTOR);
    let mut bends_by_id: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(raw_bends) = blank.get("bends").and_then(Value::as_array) {
        for b_val in raw_bends {
            if let Some(bend) = b_val.as_object() {
                if let Some(id_val) = bend.get("id").filter(|v| !v.is_null()) {
                    let id_str = match id_val {
                        Value::String(s) => s.clone(),
                        other => other.to_string(),
                    };
                    bends_by_id.insert(id_str, bend);
                }
            }
        }
    }

    let mut lines: Vec<String> = vec![
        "0".to_string(),
        "SECTION".to_string(),
        "2".to_string(),
        "HEADER".to_string(),
        "9".to_string(),
        "$ACADVER".to_string(),
        "1".to_string(),
        DXF_ACAD_VERSION.to_string(),
        "9".to_string(),
        "$INSUNITS".to_string(),
        "70".to_string(),
        "4".to_string(),
        "0".to_string(),
        "ENDSEC".to_string(),
    ];
    lines.extend([
        "0".to_string(),
        "SECTION".to_string(),
        "2".to_string(),
        "TABLES".to_string(),
        "0".to_string(),
        "TABLE".to_string(),
        "2".to_string(),
        "LAYER".to_string(),
        "70".to_string(),
        DXF_LAYERS.len().to_string(),
    ]);
    for (offset, layer) in DXF_LAYERS.iter().enumerate() {
        let color = offset + 1;
        lines.extend([
            "0".to_string(),
            "LAYER".to_string(),
            "2".to_string(),
            (*layer).to_string(),
            "70".to_string(),
            "0".to_string(),
            "62".to_string(),
            color.to_string(),
            "6".to_string(),
            "CONTINUOUS".to_string(),
        ]);
    }
    lines.extend([
        "0".to_string(),
        "ENDTAB".to_string(),
        "0".to_string(),
        "ENDSEC".to_string(),
        "0".to_string(),
        "SECTION".to_string(),
        "2".to_string(),
        "ENTITIES".to_string(),
    ]);
    let outer_curve = crate::contour_curves::contour_curve_from_value(pattern.get("outer_contour_curve"));
    let internal_curves: Vec<Option<crate::contour_curves::ContourCurve>> = pattern
        .get("internal_contour_curves")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .map(|v| crate::contour_curves::contour_curve_from_value(Some(v)))
                .collect()
        })
        .unwrap_or_default();
    match &outer_curve {
        Some(crate::contour_curves::ContourCurve::Circle { center, radius }) => {
            lines.extend(_circle((center[0], center[1]), *radius, "CUT_OUTER"));
        }
        Some(crate::contour_curves::ContourCurve::BulgedPolyline { vertices }) => {
            lines.extend(_bulged_polyline(vertices, "CUT_OUTER"));
        }
        None => {
            lines.extend(_polyline(&outer, "CUT_OUTER"));
        }
    }
    let mut internal_count: usize = 0;
    for (index, loop_) in internal {
        let key_str = index.to_string();
        let action = contour_actions
            .and_then(|ca| ca.get(&key_str))
            .and_then(Value::as_object);
        match action {
            None => match internal_curves.get(index).and_then(|c| c.as_ref()) {
                Some(crate::contour_curves::ContourCurve::Circle { center, radius }) => {
                    lines.extend(_circle((center[0], center[1]), *radius, "CUT_INNER"));
                }
                Some(crate::contour_curves::ContourCurve::BulgedPolyline { vertices }) => {
                    lines.extend(_bulged_polyline(vertices, "CUT_INNER"));
                }
                None => {
                    lines.extend(_polyline(&loop_, "CUT_INNER"));
                }
            },
            Some(act) if act.get("action").and_then(Value::as_str) == Some("pilot") => {
                let center = act
                    .get("center")
                    .and_then(Value::as_array)
                    .map(|c| {
                        (
                            _number(c.first()).unwrap_or(0.0),
                            _number(c.get(1)).unwrap_or(0.0),
                        )
                    })
                    .unwrap_or((0.0, 0.0));
                let diam = _number(act.get("diameter_mm")).unwrap_or(0.0);
                lines.extend(_circle(center, diam / 2.0, "CUT_INNER"));
            }
            Some(_) => continue,
        }
        internal_count += 1;
    }

    let mut bend_count: usize = 0;
    let mut bend_annotations: Vec<Value> = Vec::new();
    let mark_x = outer.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let mark_y = outer.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) + 4.0;
    let mark_x = if mark_x.is_finite() { mark_x } else { 0.0 };
    let mark_y = if mark_y.is_finite() { mark_y } else { 0.0 };
    lines.extend(_text(
        mark_x,
        mark_y,
        &format!("K={}", _format(k_factor)),
        2.5,
    ));

    let mut countersink_annotations: Vec<Value> = Vec::new();
    if let Some(csks) = pattern.get("countersinks").and_then(Value::as_array) {
        for item_val in csks {
            if let Some(item) = item_val.as_object() {
                let center = item
                    .get("center")
                    .and_then(Value::as_array)
                    .map(|c| {
                        (
                            _number(c.first()).unwrap_or(0.0),
                            _number(c.get(1)).unwrap_or(0.0),
                        )
                    })
                    .unwrap_or((0.0, 0.0));
                let major_d = _number(item.get("major_diameter_mm")).unwrap_or(0.0);
                let angle_deg = _number(item.get("angle_deg")).unwrap_or(0.0);
                let depth_mm = _number(item.get("depth_mm")).unwrap_or(0.0);
                let face_id = item
                    .get("panel_face_id")
                    .map(|v| match v {
                        Value::String(s) => s.clone(),
                        other => other.to_string(),
                    })
                    .unwrap_or_default();
                let label = format!(
                    "CSK D{} A{} DEPTH {} FACE {}",
                    _format(major_d),
                    _format(angle_deg),
                    _format(depth_mm),
                    face_id
                );
                lines.extend(_text(center.0, center.1 + 1.5, &label, 1.8));
                countersink_annotations.push(Value::Object(item.clone()));
            }
        }
    }

    if let Some(raw_lines) = pattern.get("bend_lines").and_then(Value::as_array) {
        for bl_val in raw_lines {
            let Some(bend_line) = bl_val.as_object() else {
                continue;
            };
            let pair_val = Value::Array(vec![
                bend_line.get("start").cloned().unwrap_or(Value::Null),
                bend_line.get("end").cloned().unwrap_or(Value::Null),
            ]);
            let points = _points(Some(&pair_val));
            if points.len() != 2 {
                continue;
            }
            let is_down = bend_line
                .get("direction")
                .and_then(Value::as_str)
                .map(|s| s.to_lowercase() == "down")
                .unwrap_or(false);
            let layer = if is_down { "BEND_DOWN" } else { "BEND_UP" };
            lines.extend(_line(points[0], points[1], layer));
            bend_count += 1;
            let bend_id = bend_line
                .get("id")
                .and_then(|v| match v {
                    Value::String(s) if !s.is_empty() => Some(s.clone()),
                    Value::Null => None,
                    other => Some(other.to_string()),
                })
                .unwrap_or_else(|| format!("bend-{bend_count}"));
            let source = bends_by_id.get(&bend_id).copied().unwrap_or(&empty_map);
            let inside_radius = _number(source.get("inside_radius")).unwrap_or(0.0);
            let bend_allowance = _number(bend_line.get("bend_zone_width"))
                .unwrap_or_else(|| _bend_allowance_mm(source, k_factor));
            let mid_x = (points[0].0 + points[1].0) * 0.5;
            let mid_y = (points[0].1 + points[1].1) * 0.5;
            let label = format!(
                "{bend_id} Ri={} BA={}",
                _format(inside_radius),
                _format(bend_allowance)
            );
            lines.extend(_text(mid_x, mid_y + 1.5, &label, 1.8));
            bend_annotations.push(serde_json::json!({
                "id": bend_id,
                "direction": if is_down { "down" } else { "up" },
                "inside_radius_mm": py_round(inside_radius, 6),
                "bend_allowance_mm": py_round(bend_allowance, 6),
            }));
        }
    }

    lines.extend([
        "0".to_string(),
        "ENDSEC".to_string(),
        "0".to_string(),
        "EOF".to_string(),
        String::new(),
    ]);
    let text = lines.join("\n");
    let contents = text.as_bytes().to_vec();
    let mut entity_summary = JsonMap::new();
    for &(entity, _) in DXF_SUBCLASS_MARKERS {
        let needle = format!("\n0\n{entity}\n");
        let cnt = text.matches(&needle).count();
        if entity == "CIRCLE" && cnt == 0 {
            continue;
        }
        entity_summary.insert(entity.to_string(), Value::from(cnt));
    }

    let mut metadata = JsonMap::new();
    metadata.insert(
        "exporter_version".to_string(),
        Value::String(DXF_EXPORTER_VERSION.to_string()),
    );
    metadata.insert(
        "dxf_version".to_string(),
        Value::String(DXF_ACAD_VERSION.to_string()),
    );
    metadata.insert("release".to_string(), Value::String(release.to_string()));
    metadata.insert("sha256".to_string(), Value::String(sha256_hex(&contents)));
    metadata.insert("size_bytes".to_string(), Value::from(contents.len()));
    metadata.insert("units".to_string(), Value::String("mm".to_string()));
    metadata.insert("scale".to_string(), Value::String("1:1".to_string()));
    metadata.insert("layers".to_string(), serde_json::json!(DXF_LAYERS));
    metadata.insert("outer_contour_count".to_string(), Value::from(1));
    metadata.insert(
        "internal_contour_count".to_string(),
        Value::from(internal_count),
    );
    metadata.insert("bend_line_count".to_string(), Value::from(bend_count));
    metadata.insert(
        "blank_id".to_string(),
        blank.get("id").cloned().unwrap_or(Value::Null),
    );
    metadata.insert(
        "thickness_mm".to_string(),
        blank.get("thickness").cloned().unwrap_or(Value::Null),
    );
    metadata.insert("k_factor".to_string(), Value::from(k_factor));
    metadata.insert("bends".to_string(), Value::Array(bend_annotations));
    metadata.insert("entity_summary".to_string(), Value::Object(entity_summary));
    metadata.insert(
        "validation".to_string(),
        Value::Object(_validate_dxf_structure(&text)),
    );
    if !countersink_annotations.is_empty() {
        metadata.insert(
            "countersinks".to_string(),
            Value::Array(countersink_annotations),
        );
    }
    if let Some(hp) = hole_plan {
        let mut ho = JsonMap::new();
        for (k, v) in hp {
            if k != "contour_actions" {
                ho.insert(k.clone(), v.clone());
            }
        }
        metadata.insert("hole_overrides".to_string(), Value::Object(ho));
    }
    Ok((contents, metadata))
}

// py: classifier/sheet_dxf.py::_bend_allowance_mm @ 1d354c955fda
pub fn _bend_allowance_mm(bend: &JsonMap<String, Value>, k_factor: f64) -> f64 {
    if let Some(existing) = bend.get("bend_zone_width").filter(|v| !v.is_null()) {
        if let Some(value) = _number(Some(existing)) {
            if value > 1e-9 {
                return value;
            }
        }
    }
    let angle = _number(bend.get("rotation_angle")).unwrap_or(0.0).abs();
    let radius = _number(bend.get("inside_radius")).unwrap_or(0.0);
    let thickness = _number(bend.get("thickness")).unwrap_or(0.0);
    angle.to_radians() * (radius + k_factor * thickness)
}

// py: classifier/sheet_dxf.py::_entity_header @ d7fe93a2802c
pub fn _entity_header(entity_type: &str, layer: &str) -> Vec<String> {
    let mut result = vec!["0".to_string(), entity_type.to_string()];
    let markers = DXF_SUBCLASS_MARKERS
        .iter()
        .find(|&&(k, _)| k == entity_type)
        .map(|&(_, v)| v)
        .unwrap_or(&[]);
    for &marker in markers {
        result.push("100".to_string());
        result.push(marker.to_string());
        if marker == "AcDbEntity" {
            result.push("8".to_string());
            result.push(layer.to_string());
        }
    }
    result
}

// py: classifier/sheet_dxf.py::_text @ 4ae4a7b3b597
pub fn _text(x: f64, y: f64, content: &str, height: f64) -> Vec<String> {
    let safe: String = content
        .chars()
        .map(|ch| {
            let code = ch as u32;
            if (32..127).contains(&code) && ch != '"' {
                ch
            } else {
                '_'
            }
        })
        .collect();
    let mut out = _entity_header("TEXT", "MARK");
    out.extend([
        "10".to_string(),
        _format(x),
        "20".to_string(),
        _format(y),
        "30".to_string(),
        "0".to_string(),
        "40".to_string(),
        _format(height),
        "1".to_string(),
        safe,
    ]);
    out
}

// py: classifier/sheet_dxf.py::_line @ f246e49c5af8
pub fn _line(start: (f64, f64), end: (f64, f64), layer: &str) -> Vec<String> {
    let mut out = _entity_header("LINE", layer);
    out.extend([
        "10".to_string(),
        _format(start.0),
        "20".to_string(),
        _format(start.1),
        "30".to_string(),
        "0".to_string(),
        "11".to_string(),
        _format(end.0),
        "21".to_string(),
        _format(end.1),
        "31".to_string(),
        "0".to_string(),
    ]);
    out
}

// py: classifier/sheet_dxf.py::_circle @ ed4a394a9f24
pub fn _circle(center: (f64, f64), radius: f64, layer: &str) -> Vec<String> {
    let mut out = _entity_header("CIRCLE", layer);
    out.extend([
        "10".to_string(),
        _format(center.0),
        "20".to_string(),
        _format(center.1),
        "30".to_string(),
        "0".to_string(),
        "40".to_string(),
        _format(radius),
    ]);
    out
}

// py: classifier/sheet_dxf.py::_polyline @ 3b81743fe597
pub fn _polyline(points: &[(f64, f64)], layer: &str) -> Vec<String> {
    let mut result = _entity_header("LWPOLYLINE", layer);
    result.extend([
        "90".to_string(),
        points.len().to_string(),
        "70".to_string(),
        "1".to_string(),
    ]);
    for &(x, y) in points {
        result.push("10".to_string());
        result.push(_format(x));
        result.push("20".to_string());
        result.push(_format(y));
    }
    result
}

/// Emit a closed DXF `LWPOLYLINE` preserving exact per-vertex arc bulges (group code `42`).
pub fn _bulged_polyline(vertices: &[[f64; 3]], layer: &str) -> Vec<String> {
    let mut result = _entity_header("LWPOLYLINE", layer);
    result.extend([
        "90".to_string(),
        vertices.len().to_string(),
        "70".to_string(),
        "1".to_string(),
    ]);
    for &[x, y, bulge] in vertices {
        result.push("10".to_string());
        result.push(_format(x));
        result.push("20".to_string());
        result.push(_format(y));
        if bulge.abs() > 1e-12 {
            result.push("42".to_string());
            result.push(_format_bulge(bulge));
        }
    }
    result
}

fn _format_bulge(value: f64) -> String {
    let rounded = py_round(value, 9);
    let rounded = if rounded == 0.0 { 0.0 } else { rounded };
    let text = format!("{rounded:.9}");
    let trimmed = text.trim_end_matches('0').trim_end_matches('.');
    if trimmed.is_empty() || trimmed == "-0" {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

// py: classifier/sheet_dxf.py::_validate_dxf_structure @ ac2799ab2b72
pub fn _validate_dxf_structure(text: &str) -> JsonMap<String, Value> {
    let mut missing_subclasses: Vec<String> = Vec::new();
    for &(entity, markers) in DXF_SUBCLASS_MARKERS {
        let needle = format!("\n0\n{entity}\n");
        if text.contains(&needle) && !markers.iter().all(|m| text.contains(m)) {
            missing_subclasses.push(entity.to_string());
        }
    }
    let acad_needle = format!("$ACADVER\n1\n{DXF_ACAD_VERSION}");
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String(
            if missing_subclasses.is_empty() {
                "passed"
            } else {
                "failed"
            }
            .to_string(),
        ),
    );
    out.insert(
        "acad_version".to_string(),
        if text.contains(&acad_needle) {
            Value::String(DXF_ACAD_VERSION.to_string())
        } else {
            Value::Null
        },
    );
    out.insert(
        "insunits_mm".to_string(),
        Value::Bool(text.contains("$INSUNITS\n70\n4")),
    );
    out.insert(
        "subclass_records_present".to_string(),
        Value::Bool(missing_subclasses.is_empty()),
    );
    out.insert(
        "missing_subclasses".to_string(),
        serde_json::json!(missing_subclasses),
    );
    out
}

// py: classifier/sheet_dxf.py::_points @ 7d36998bb7ee
pub fn _points(values: Option<&Value>) -> Vec<(f64, f64)> {
    let mut result: Vec<(f64, f64)> = Vec::new();
    let Some(arr) = values.and_then(Value::as_array) else {
        return result;
    };
    for value in arr {
        if let Some(obj) = value.as_object() {
            let x = _number(obj.get("x")).unwrap_or(0.0);
            let y = _number(obj.get("y")).unwrap_or(0.0);
            result.push((x, y));
        } else if let Some(pair) = value.as_array() {
            if pair.len() >= 2 {
                if let (Some(x), Some(y)) = (_number(pair.first()), _number(pair.get(1))) {
                    result.push((x, y));
                }
            }
        }
    }
    result
}

// py: classifier/sheet_dxf.py::_number @ d4d9fe37d859
pub fn _number(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    let number = if let Some(f) = v.as_f64() {
        f
    } else if let Some(i) = v.as_i64() {
        i as f64
    } else if let Some(u) = v.as_u64() {
        u as f64
    } else if let Some(s) = v.as_str() {
        s.trim().parse::<f64>().ok()?
    } else {
        return None;
    };
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: classifier/sheet_dxf.py::_format @ 961f92807bcc
pub fn _format(value: f64) -> String {
    let raw = format!("{value:.6}");
    let trimmed = raw.trim_end_matches('0').trim_end_matches('.');
    if trimmed.is_empty() {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}
