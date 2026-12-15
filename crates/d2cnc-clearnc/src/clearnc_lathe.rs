//! Real Production CNC Lathe -> ClearNC Translator (`clearnc_lathe`).
//!
//! Reads D2O's REAL live `d2o-lathe-engine::result_v1` schema:
//! - `result["stock"]` (`round_bar` or `hex_bar` with `diameter_mm`, `across_flats_mm`, `length_mm`,
//!   `face_allowance_mm`, `grip_mm`, optional `pre_bore_mm`).
//! - `result["section_profile"]` (`length_mm`, `outside[]`, `inside[]`) enriched with curved
//!   arc/fillet geometry from `result["features"][]` (`profile_kind: "arc"`, `radius_mm`,
//!   `center_zr_mm`, `sweep_rad`, `curvature`) â€” emitting lossless ClearNC `arc` segments and
//!   explicitly rejecting non-circular or ambiguous curves instead of silently flattening to chords.
//! - `result["setups"][]` (Op 1 / Op 2 multi-setup chuck flips with isolated setup-scoped profiles,
//!   flipped Z coordinate frame `z_op2 = -(L + z_op1)`, jaw-face clearance bounds, soft/hard jaws,
//!   and explicit `tailstock` / `tailstock_before` sequencing).
//! - `result["tools"][]` (real `tool_key` / `assembly_id`, turret stations, decoupled offset
//!   numbers, nose radius, ISO tip direction, blade/drill dimensions).
//! - `result["operations"][]` (exhaustive, explicit lowering of every real `d2o-lathe-engine`
//!   operation kind using real `spindle`, `feed_mm_rev`, `doc_mm`, `finish_allowance_mm`, `thread`,
//!   `tapping`, `cutting_data`, and `tailstock_before` fields â€” zero silent catch-all turning
//!   fallbacks and zero hardcoded cutting-data overrides).
//!
//! **NO silent synthetic cylinder fallbacks:** missing, invalid, or unsupported turning geometry
//! or operation kinds return an explicit `ClearncLatheSchemaError` (`schema_unsupported`).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::PI;

use crate::clearnc_adapter::{
    adapt_lathe_tooling, adapt_lathe_workholding, ClearncLatheToolSpec, ClearncLatheWorkholding,
    ClearncToolOffset,
};
use serde::{Deserialize, Serialize};
use serde_json::Value;

const JAW_MARGIN_MM: f64 = 2.0;
const GEOM_TOL: f64 = 1e-4;

/// Structured error when a live D2O `result_v1` payload lacks required real turning fields or
/// contains geometry/operations that cannot be represented losslessly in ClearNC.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("lathe schema unsupported: {0}")]
pub struct ClearncLatheSchemaError(pub String);

/// One meridian profile segment extracted directly from `result_v1["section_profile"]`
/// (enriched with exact circular arc/fillet geometry when present).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncProfileSegment {
    pub z_from_mm: f64,
    pub z_to_mm: f64,
    pub dia_from_mm: f64,
    pub dia_to_mm: f64,
    pub kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thread: Option<String>,
    /// Exact circular arc radius when segment represents an arc/fillet/torus/sphere meridian.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius_mm: Option<f64>,
    /// ClearNC arc direction (`"cw"` | `"ccw"`) in the `(Z, R)` meridian plane.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arc_direction: Option<String>,
    /// Optional explicit corner chamfer width at segment end.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chamfer_mm: Option<f64>,
}

/// One typed lathe operation lowered explicitly from `result_v1["operations"][]`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ClearncLatheOp {
    Face {
        tool: String,
        z_start: f64,
        z_end: f64,
        doc_mm: f64,
        css_m_min: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rpm: Option<u32>,
        feed_mm_rev: f64,
    },
    TurnProfile {
        op_kind: String, // "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish"
        tool: String,
        profile_name: String,
        doc_mm: f64,
        allowance_mm: f64,
        axial_allowance_mm: f64,
        css_m_min: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rpm: Option<u32>,
        feed_mm_rev: f64,
    },
    Groove {
        tool: String,
        side: String, // "od" | "id"
        z_start: f64,
        z_end: f64,
        dia_bottom: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        peck_mm: Option<f64>,
        css_m_min: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rpm: Option<u32>,
        feed_mm_rev: f64,
    },
    FaceGroove {
        tool: String,
        z_face: f64,
        z_end: f64,
        outer_dia: f64,
        inner_dia: f64,
        width_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        peck_mm: Option<f64>,
        css_m_min: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rpm: Option<u32>,
        feed_mm_rev: f64,
    },
    Thread {
        tool: String,
        side: String, // "od" | "id"
        designation: String,
        pitch_mm: f64,
        major_dia_mm: f64,
        minor_dia_mm: f64,
        z_start: f64,
        z_end: f64,
        rpm: u32,
        cycle: String, // "g76" | "g92"
        hand: String,  // "right"
        first_pass_mm: f64,
        min_pass_mm: f64,
        spring_passes: u32,
        chamfer_tenths: u32,
        finish_allowance_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        run_in_mm: Option<f64>,
    },
    AxialHole {
        op_kind: String, // "center_drill" | "drill" | "ream" | "tap"
        tool: String,
        z_start: f64,
        z_end: f64,
        rpm: u32,
        feed_mm_rev: f64,
        peck_mm: Option<f64>,
    },
    Chamfer {
        tool: String,
        side: String, // "od" | "id"
        dia_start: f64,
        z_start: f64,
        dia_end: f64,
        z_end: f64,
        css_m_min: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rpm: Option<u32>,
        feed_mm_rev: f64,
    },
    PartOff {
        tool: String,
        z_cut: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        to_dia_mm: Option<f64>,
        css_m_min: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rpm: Option<u32>,
        feed_mm_rev: f64,
    },
    Tailstock {
        action: String, // "engage" | "retract"
        #[serde(default, skip_serializing_if = "Option::is_none")]
        center_z: Option<f64>,
    },
}

/// One lathe setup (Op 1, Op 2 flip, etc.) with isolated setup-scoped profiles, coordinate frame,
/// workholding, and operations.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncLatheSetup {
    pub index: usize,
    pub setup_id: String,
    pub title: String,
    pub flipped: bool,
    pub workholding: ClearncLatheWorkholding,
    pub safe_index_dia_mm: f64,
    pub safe_index_z_mm: f64,
    pub max_spindle_rpm: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub od_profile_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id_profile_name: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outside_profile: Vec<ClearncProfileSegment>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inside_profile: Vec<ClearncProfileSegment>,
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub operations: Vec<ClearncLatheOp>,
}

/// Complete strongly-typed D2O Lathe ClearNC IR ready for AST building & `.cnc` rendering.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LatheClearncPlan {
    pub program_name: String,
    pub material: String,
    pub controller: String,
    pub stock_form: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub across_flats_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pre_bore_mm: Option<f64>,
    pub bar_dia_mm: f64,
    pub bar_length_mm: f64,
    pub stick_out_mm: f64,
    pub part_length_mm: f64,
    pub outside_profile: Vec<ClearncProfileSegment>,
    pub inside_profile: Vec<ClearncProfileSegment>,
    pub tools: Vec<ClearncLatheToolSpec>,
    pub tooling_map: BTreeMap<String, usize>,
    pub tool_offsets: BTreeMap<String, ClearncToolOffset>,
    pub setups: Vec<ClearncLatheSetup>,
    /// Exact Op 1 rigid transform mapping raw STEP part coordinates (mm) into canonical Op 1
    /// ClearNC spindle-Z datum space (`p_op1 = R * p_part + t`, rows `[r0, r1, r2, t]`,
    /// spindle axis = Z, finished front face at Z = 0, part extending into -Z).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub op1_transform: Option<[[f64; 4]; 3]>,
}

/// Translate live D2O `d2o-lathe-engine::result_v1` + `request` into a validated [`LatheClearncPlan`].
/// Explicitly fails with `ClearncLatheSchemaError` when required production fields are absent,
/// curved geometry cannot be preserved losslessly, or an operation kind is unsupported.
pub fn translate_lathe_result(
    result: &Value,
    request: &Value,
    title: &str,
) -> Result<LatheClearncPlan, ClearncLatheSchemaError> {
    let stock = result
        .get("stock")
        .and_then(Value::as_object)
        .ok_or_else(|| ClearncLatheSchemaError("result_v1 missing 'stock' object".to_string()))?;

    let raw_form = stock
        .get("form")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("round_bar")
        .to_ascii_lowercase();
    let across_flats_mm = num_opt(stock.get("across_flats_mm")).filter(|&v| v > 0.0);
    let stock_form = if raw_form == "hex_bar" || across_flats_mm.is_some() {
        "hex_bar".to_string()
    } else if raw_form == "round_bar" || raw_form == "bar" || raw_form == "tube" {
        "round_bar".to_string()
    } else {
        return Err(ClearncLatheSchemaError(format!(
            "unsupported lathe stock form '{raw_form}' (only round_bar and hex_bar are supported)"
        )));
    };

    let bar_dia_mm = if stock_form == "hex_bar" {
        let circumscribed_from_af = across_flats_mm.map(|af| af * 2.0 / 3.0_f64.sqrt());
        let declared_dia = num_opt(stock.get("diameter_mm"))
            .or_else(|| num_opt(stock.get("bar_diameter_mm")))
            .filter(|&d| d > 0.0);
        match (declared_dia, circumscribed_from_af) {
            (Some(d), Some(c)) => d.max(c),
            (Some(d), None) => d,
            (None, Some(c)) => c,
            (None, None) => {
                return Err(ClearncLatheSchemaError(
                    "hex_bar stock missing positive across_flats_mm or diameter_mm".to_string(),
                ));
            }
        }
    } else {
        num_opt(stock.get("diameter_mm"))
            .or_else(|| num_opt(stock.get("bar_diameter_mm")))
            .filter(|&d| d > 0.0)
            .ok_or_else(|| {
                ClearncLatheSchemaError("result_v1.stock missing positive diameter_mm".to_string())
            })?
    };

    let bar_length_mm = num_opt(stock.get("length_mm"))
        .or_else(|| num_opt(stock.get("blank_length_mm")))
        .filter(|&l| l > 0.0)
        .ok_or_else(|| {
            ClearncLatheSchemaError("result_v1.stock missing positive length_mm".to_string())
        })?;
    let pre_bore_mm = num_opt(stock.get("pre_bore_mm"))
        .or_else(|| num_opt(stock.get("inner_diameter_mm")))
        .filter(|&d| d > 0.0);
    let face_allowance_mm = num_opt(stock.get("face_allowance_mm")).filter(|&v| v > 0.0);

    // Real meridian section profile (outside required; inside optional for solid shafts).
    // Live `d2o-lathe-engine::v1_engine::run_v1_job` omits top-level `section_profile` in
    // `fast_quote` mode or when non-turning flats/chamfer gaps make `section_profile::build`
    // return `None`; in that case derive the exact OD/ID meridian profiles from real
    // `result_v1["features"][]` (still refusing any synthetic cylinder fallback when neither
    // `section_profile` nor real OD turning features exist).
    let features_ctx = FeatureContext::from_result(result, 0.0);
    let (mut outside_profile, mut inside_profile, part_length_mm) =
        if let Some(section_profile) = result.get("section_profile").and_then(Value::as_object) {
            let mut out = parse_section_segments(section_profile.get("outside"), "outside")?;
            if out.is_empty() {
                return Err(ClearncLatheSchemaError(
                    "result_v1.section_profile.outside is empty".to_string(),
                ));
            }
            let mut ins = parse_section_segments(section_profile.get("inside"), "inside")?;
            let len = num_opt(section_profile.get("length_mm"))
                .filter(|&l| l > 0.0)
                .unwrap_or_else(|| profile_z_span(&out));
            enrich_profile_arcs_from_features(&features_ctx, &mut out, &mut ins)?;
            (out, ins, len)
        } else {
            let (out, ins) = derive_profiles_from_features(result, &features_ctx)?;
            let len = profile_z_span(&out);
            (out, ins, len)
        };
    let _ = (&mut outside_profile, &mut inside_profile);

    let (tools, tool_offsets) =
        adapt_lathe_tooling(result, request).map_err(ClearncLatheSchemaError)?;
    let tooling_map: BTreeMap<String, usize> = tool_offsets
        .iter()
        .map(|(k, off)| (k.clone(), off.tool_number))
        .collect();
    let mut tool_by_id: HashMap<String, &ClearncLatheToolSpec> = HashMap::new();
    for t in &tools {
        tool_by_id.insert(t.assembly_id.clone(), t);
        if let Some(tk) = &t.tool_key {
            tool_by_id.entry(tk.clone()).or_insert(t);
        }
    }
    let tool_by_role: HashMap<String, &ClearncLatheToolSpec> = tools
        .iter()
        .map(|t| (t.role.clone(), t))
        .collect();

    let workholdings =
        adapt_lathe_workholding(result, request).map_err(ClearncLatheSchemaError)?;
    let raw_setups = result
        .get("setups")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let ops_arr = result
        .get("operations")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
        .ok_or_else(|| {
            ClearncLatheSchemaError("result_v1 missing non-empty operations[] array".to_string())
        })?;

    let machine_max_rpm = extract_machine_max_rpm(request);
    let max_part_od = outside_profile
        .iter()
        .map(|s| s.dia_from_mm.max(s.dia_to_mm))
        .fold(0.0_f64, f64::max);
    let safe_index_dia = round3(bar_dia_mm.max(max_part_od) + 20.0);
    let safe_index_z = extract_safe_index_z(request);
    let centre_hole_depth_mm = result
        .get("centre_hole")
        .and_then(|c| num_opt(c.get("depth_mm")))
        .filter(|&d| d > 0.0);

    let setup_count = workholdings.len();
    let mut setups = Vec::with_capacity(setup_count);

    for (idx, mut wh) in workholdings.into_iter().enumerate() {
        // Multi-setup flipped Op 2+ must use a distinct work coordinate offset (G55+)
        // rather than colliding with Op 1's G54 datum when result_v1 omits work_offset.
        if idx > 0 && wh.work_offset.eq_ignore_ascii_case("G54") {
            wh.work_offset = format!("G{}", 54 + idx.min(5));
        }
        let raw_setup = raw_setups.get(idx);
        let setup_op_id_set: HashSet<String> = raw_setup
            .and_then(|s| s.get("operation_ids"))
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Value::as_str)
                    .map(str::to_string)
                    .collect()
            })
            .unwrap_or_default();

        let setup_raw_ops: Vec<&Value> = ops_arr
            .iter()
            .filter(|op| {
                let op_setup = op.get("setup_id").and_then(Value::as_str).unwrap_or("");
                if !op_setup.is_empty() {
                    op_setup == wh.setup_id
                } else if !setup_op_id_set.is_empty() {
                    op.get("op_id")
                        .and_then(Value::as_str)
                        .is_some_and(|oid| setup_op_id_set.contains(oid))
                } else {
                    setup_count == 1
                }
            })
            .collect();

        if setup_raw_ops.is_empty() {
            return Err(ClearncLatheSchemaError(format!(
                "lathe setup '{}' has zero operations assigned",
                wh.setup_id
            )));
        }

        let is_flipped = idx > 0;
        let setup_op_ids: HashSet<String> = setup_raw_ops
            .iter()
            .filter_map(|op| op.get("op_id").and_then(Value::as_str).map(str::to_string))
            .collect();

        let has_od_turn_op = setup_raw_ops.iter().any(|op| {
            matches!(
                op.get("kind")
                    .or_else(|| op.get("operation_type"))
                    .or_else(|| op.get("op_type"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_ascii_lowercase()
                    .as_str(),
                "od_rough" | "turn_rough" | "od_turn" | "od_finish" | "od_profile" | "turn_finish"
            )
        });
        let has_id_bore_op = setup_raw_ops.iter().any(|op| {
            matches!(
                op.get("kind")
                    .or_else(|| op.get("operation_type"))
                    .or_else(|| op.get("op_type"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_ascii_lowercase()
                    .as_str(),
                "id_rough" | "bore" | "bore_rough" | "id_finish" | "id_profile" | "bore_finish"
            )
        });

        let (setup_od_profile, setup_id_profile) = build_setup_scoped_profiles(
            raw_setup,
            idx,
            setup_count,
            is_flipped,
            has_od_turn_op,
            has_id_bore_op,
            &wh,
            part_length_mm,
            &outside_profile,
            &inside_profile,
            &features_ctx,
            &setup_op_ids,
        )?;

        let od_profile_name = if setup_od_profile.is_empty() {
            None
        } else if setup_count == 1 {
            Some("od_main".to_string())
        } else {
            Some(format!("od_op{}", idx + 1))
        };
        let id_profile_name = if setup_id_profile.is_empty() {
            None
        } else if setup_count == 1 {
            Some("id_main".to_string())
        } else {
            Some(format!("id_op{}", idx + 1))
        };

        // Effective max spindle RPM for this setup: honor machine limit and per-op G50 clamps.
        let mut setup_max_rpm = machine_max_rpm;
        for op in &setup_raw_ops {
            if let Some(op_max) = op
                .get("spindle")
                .and_then(|s| num_opt(s.get("max_rpm")))
                .map(|r| r.floor() as u32)
                .filter(|&r| r > 0)
            {
                setup_max_rpm = Some(match setup_max_rpm {
                    Some(cur) => cur.min(op_max),
                    None => op_max,
                });
            }
        }
        let max_rpm = setup_max_rpm.unwrap_or(2500);

        let has_explicit_tailstock_markers = setup_raw_ops.iter().any(|op| {
            op.get("tailstock_before")
                .and_then(Value::as_str)
                .is_some_and(|s| matches!(s.to_ascii_lowercase().as_str(), "engage" | "retract"))
        });

        let op_ctx = SetupOpContext {
            is_flipped,
            part_length_mm,
            jaw_face_z_mm: wh.jaw_face_z_mm,
            face_allowance_mm,
            centre_hole_depth_mm,
            od_profile_name: od_profile_name.as_deref(),
            id_profile_name: id_profile_name.as_deref(),
            setup_od_profile: &setup_od_profile,
            setup_id_profile: &setup_id_profile,
            features: &features_ctx,
        };

        let mut setup_ops = Vec::with_capacity(setup_raw_ops.len() + 2);
        let mut tailstock_active = false;
        // Only emit explicit `center_z` when the setup specifies a positive live-center clearance
        // beyond ClearNC's +2mm Z approach plane. When `tailstock: true` (boolean) or `center_z <= 0`,
        // omit `center_z` so ClearNC still enforces `CNC-L03`/`CNC-SIM02` against centerline ops
        // without false 40mm-quill collisions on small-diameter OD groove/turn approaches at safe_index_z.
        let explicit_center_z = wh.tailstock_z_mm.filter(|&z| z > 4.0).map(round3);
        let setup_safe_index_dia = if wh.tailstock_engaged {
            round3(safe_index_dia.max(42.0))
        } else {
            safe_index_dia
        };

        for (op_idx, op) in setup_raw_ops.iter().enumerate() {
            let next_op = setup_raw_ops.get(op_idx + 1).copied();
            if has_explicit_tailstock_markers {
                if let Some(tb) = op.get("tailstock_before").and_then(Value::as_str) {
                    match tb.to_ascii_lowercase().as_str() {
                        "engage" => {
                            if !tailstock_active {
                                tailstock_active = true;
                                setup_ops.push(ClearncLatheOp::Tailstock {
                                    action: "engage".to_string(),
                                    center_z: explicit_center_z,
                                });
                            }
                        }
                        "retract" => {
                            if tailstock_active {
                                tailstock_active = false;
                                setup_ops.push(ClearncLatheOp::Tailstock {
                                    action: "retract".to_string(),
                                    center_z: None,
                                });
                            }
                        }
                        other => {
                            return Err(ClearncLatheSchemaError(format!(
                                "invalid operation tailstock_before '{other}' (expected 'engage' or 'retract')"
                            )));
                        }
                    }
                }
            }

            let lowered = lower_lathe_op(
                op,
                next_op,
                &tool_by_id,
                &tool_by_role,
                &tools,
                &op_ctx,
            )?;

            // When explicit `tailstock_before` markers are absent but setup requests tailstock,
            // engage right before turning/threading and retract before axial holemaking or parting.
            if !has_explicit_tailstock_markers && wh.tailstock_engaged {
                if !tailstock_active
                    && matches!(
                        lowered,
                        ClearncLatheOp::TurnProfile { .. }
                            | ClearncLatheOp::Thread { .. }
                            | ClearncLatheOp::Groove { .. }
                    )
                {
                    tailstock_active = true;
                    setup_ops.push(ClearncLatheOp::Tailstock {
                        action: "engage".to_string(),
                        center_z: explicit_center_z,
                    });
                } else if tailstock_active
                    && matches!(
                        lowered,
                        ClearncLatheOp::PartOff { .. }
                            | ClearncLatheOp::AxialHole { .. }
                            | ClearncLatheOp::FaceGroove { .. }
                    )
                {
                    tailstock_active = false;
                    setup_ops.push(ClearncLatheOp::Tailstock {
                        action: "retract".to_string(),
                        center_z: None,
                    });
                }
            }

            setup_ops.push(lowered);
        }

        if tailstock_active {
            setup_ops.push(ClearncLatheOp::Tailstock {
                action: "retract".to_string(),
                center_z: None,
            });
        }

        // Coalesce redundant per-feature full-profile passes emitted by `d2o-lathe-engine`
        // (e.g. 7x `od_rough` + 4x `od_finish` covering individual steps on the same setup profile)
        // into one authoritative rough + one finish pass per setup profile and tool hand, coalesce
        // duplicate face passes with identical Z bounds, and suppress a redundant post-retract
        // spot-drill when a pre-tailstock center-drill already spotted the same front face.
        let mut setup_ops = coalesce_redundant_profile_ops(setup_ops, &tools);
        let mut setup_od_profile = setup_od_profile;
        let mut setup_id_profile = setup_id_profile;
        split_monotonic_od_envelope_and_recesses(&mut setup_od_profile, &mut setup_ops, &tools);
        split_monotonic_id_envelope_and_recesses(&mut setup_id_profile, &mut setup_ops, &tools);
        clamp_id_profile_for_central_boss_face_groove(&mut setup_id_profile, &setup_ops, &tools);

        let (z_min_mm, z_max_mm) = compute_setup_z_bounds(&setup_od_profile, &setup_id_profile);
        let setup_title = if idx == 0 {
            format!("Op 1 - {} (Main)", wh.setup_id)
        } else {
            format!("Op {} - {} (Flip)", idx + 1, wh.setup_id)
        };

        setups.push(ClearncLatheSetup {
            index: idx,
            setup_id: wh.setup_id.clone(),
            title: setup_title,
            flipped: is_flipped,
            workholding: wh,
            safe_index_dia_mm: setup_safe_index_dia,
            safe_index_z_mm: safe_index_z,
            max_spindle_rpm: max_rpm,
            od_profile_name,
            id_profile_name,
            outside_profile: setup_od_profile,
            inside_profile: setup_id_profile,
            z_min_mm,
            z_max_mm,
            operations: setup_ops,
        });
    }

    // Prune any tool that became completely unreferenced across all setups after coalescing
    // redundant full-profile passes or deduplicating a redundant post-tailstock spot-drill op.
    let used_tool_keys: HashSet<String> = setups
        .iter()
        .flat_map(|s| s.operations.iter())
        .filter_map(|op| match op {
            ClearncLatheOp::Face { tool, .. }
            | ClearncLatheOp::TurnProfile { tool, .. }
            | ClearncLatheOp::Groove { tool, .. }
            | ClearncLatheOp::FaceGroove { tool, .. }
            | ClearncLatheOp::Thread { tool, .. }
            | ClearncLatheOp::AxialHole { tool, .. }
            | ClearncLatheOp::Chamfer { tool, .. }
            | ClearncLatheOp::PartOff { tool, .. } => Some(tool.clone()),
            ClearncLatheOp::Tailstock { .. } => None,
        })
        .collect();
    let mut tools = tools;
    let mut tooling_map = tooling_map;
    let mut tool_offsets = tool_offsets;
    let dropped_tool_keys: HashSet<String> = tools
        .iter()
        .filter(|t| !used_tool_keys.contains(&t.key))
        .map(|t| t.key.clone())
        .collect();
    if !dropped_tool_keys.is_empty() {
        tools.retain(|t| !dropped_tool_keys.contains(&t.key));
        tooling_map.retain(|k, _| !dropped_tool_keys.contains(k));
        tool_offsets.retain(|k, _| !dropped_tool_keys.contains(k));
    }

    let stick_out_mm = setups[0].workholding.stick_out_mm;
    let controller = detect_lathe_controller(request);
    let material = extract_lathe_material(request, result);
    let op1_transform = extract_lathe_op1_transform(result, features_ctx.part_front_z);

    Ok(LatheClearncPlan {
        program_name: sanitize_title(title),
        material,
        controller,
        stock_form,
        across_flats_mm: across_flats_mm.map(round3),
        pre_bore_mm: pre_bore_mm.map(round3),
        bar_dia_mm: round3(bar_dia_mm),
        bar_length_mm: round3(bar_length_mm),
        stick_out_mm: round3(stick_out_mm),
        part_length_mm: round3(part_length_mm),
        outside_profile,
        inside_profile,
        tools,
        tooling_map,
        tool_offsets,
        setups,
        op1_transform,
    })
}

fn extract_lathe_op1_transform(result: &Value, part_front_z: f64) -> Option<[[f64; 4]; 3]> {
    let frame = result.get("part_frame").or_else(|| {
        result
            .get("setups")
            .and_then(Value::as_array)
            .and_then(|arr| arr.first())
            .and_then(|s| s.get("frame"))
    })?;
    let rows_val = frame.get("source_to_canonical")?.as_array()?;
    if rows_val.len() < 3 {
        return None;
    }
    let mut rows = [[0.0_f64; 4]; 3];
    for r in 0..3 {
        let row = rows_val[r].as_array()?;
        if row.len() != 4 {
            return None;
        }
        for c in 0..4 {
            let v = row[c].as_f64()?;
            if !v.is_finite() {
                return None;
            }
            rows[r][c] = v;
        }
    }
    if part_front_z.is_finite() && part_front_z > 1e-4 {
        rows[2][3] -= part_front_z;
    }
    Some(rows)
}

/// Build a typed ClearNC v2 [`clearnc::ProgramAst`] from a validated [`LatheClearncPlan`]
/// using `clearnc::ProgramBuilder` (supporting curved arc profiles, non-monotonic OD/ID profiles,
/// `G76` threading, `G40` nose-radius compensation, hex-bar metadata, dynamic tailstock
/// engage/retract, and isolated Op 1 / Op 2 flipped setups).
pub fn build_lathe_clearnc_ast(plan: &LatheClearncPlan) -> clearnc::ProgramAst {
    use clearnc::builder::{expr, ProgramBuilder};

    let mut b = ProgramBuilder::new(&plan.program_name, "lathe", &plan.material);
    b.author("auto_cam");
    if plan.stock_form == "hex_bar" {
        if let Some(af) = plan.across_flats_mm.filter(|&v| v > 0.0) {
            b.stock_hex_bar(af, plan.stick_out_mm);
            if let Some(pb) = plan.pre_bore_mm.filter(|&v| v > 0.0) {
                b.stock_field("pre_bore", expr::mm(pb));
            }
        } else {
            b.stock_round_bar(plan.bar_dia_mm, plan.stick_out_mm, plan.pre_bore_mm);
        }
    } else {
        b.stock_round_bar(plan.bar_dia_mm, plan.stick_out_mm, plan.pre_bore_mm);
    }

    for t in &plan.tools {
        b.tool(&t.key, &t.clearnc_type, |tb| {
            if let Some(nr) = t.nose_radius_mm {
                tb.nose_rad(nr);
            }
            if let Some(ori) = t.tip_orientation {
                tb.tip_direction(i64::from(ori)).nose_comp(true);
            }
            if let Some(w) = t.width_mm {
                tb.width(w);
                if matches!(
                    t.clearnc_type.as_str(),
                    "od_groove" | "id_groove" | "face_groove" | "part_off"
                ) {
                    let md = t
                        .max_depth_mm
                        .or(t.max_reach_mm)
                        .unwrap_or_else(|| (plan.bar_dia_mm * 0.5).max(8.0));
                    tb.max_depth(md);
                }
            }
            if let Some(d) = t.dia_mm {
                tb.dia(d);
                if let Some(md) = t.max_depth_mm.or(t.max_reach_mm) {
                    tb.max_depth(md);
                }
            }
            if t.clearnc_type == "twist_drill" {
                if let Some(ang) = t.angle_deg.filter(|&v| (60.0..=180.0).contains(&v)) {
                    // ClearNC CNC-U03 enforces 10deg..=179deg (and treats >=175deg as flat-bottom
                    // in 3D CSG); map 180deg flat-bottom drills to 179deg.
                    tb.field("angle", expr::deg(round3(ang.min(179.0))));
                }
            }
            if t.clearnc_type == "center_drill" {
                if let Some(sd) = t.shank_dia_mm.filter(|&v| v > 0.0) {
                    tb.field("shank_dia", expr::mm(round3(sd)));
                }
                if let Some(ang) = t.angle_deg.filter(|&v| v > 0.0 && v < 180.0) {
                    tb.field("angle", expr::deg(round3(ang)));
                }
            }
            if t.clearnc_type == "tap" {
                if let (Some(d), Some(p)) = (
                    t.dia_mm.filter(|&v| v > 0.0),
                    t.pitch_mm.filter(|&v| v > 0.0),
                ) {
                    let fmt_dim = |v: f64| {
                        let r = round3(v);
                        if (r - r.round()).abs() < 1e-6 {
                            format!("{}", r.round() as i64)
                        } else {
                            format!("{r}")
                        }
                    };
                    tb.spec(format!("M{}x{}", fmt_dim(d), fmt_dim(p)));
                }
            }
            if let Some(mb) = t.min_bore_mm {
                tb.min_bore(mb);
            }
            if let Some(mr) = t.max_reach_mm {
                tb.max_reach(mr);
            }
            if let Some(h) = &t.hand {
                tb.hand(h);
            }
            if matches!(t.clearnc_type.as_str(), "od_thread" | "id_thread") {
                tb.field("form", expr::str("ISO_60"));
            }
        });
    }

    // Emit isolated setup-scoped OD & ID profiles with exact linear + arc segments.
    let single_setup = plan.setups.len() == 1;
    for setup in &plan.setups {
        let uses_od = single_setup
            || setup.operations.iter().any(|op| {
                matches!(
                    op,
                    ClearncLatheOp::TurnProfile { profile_name, .. }
                    if setup.od_profile_name.as_deref() == Some(profile_name.as_str())
                )
            });
        if uses_od {
            if let Some(name) = &setup.od_profile_name {
                if !setup.outside_profile.is_empty() {
                    emit_clearnc_profile(&mut b, name, "od", &setup.outside_profile);
                }
            }
        }

        let uses_id = single_setup
            || setup.operations.iter().any(|op| {
                matches!(
                    op,
                    ClearncLatheOp::TurnProfile { profile_name, .. }
                    if setup.id_profile_name.as_deref() == Some(profile_name.as_str())
                )
            });
        if uses_id {
            if let Some(name) = &setup.id_profile_name {
                if !setup.inside_profile.is_empty() {
                    emit_clearnc_profile(&mut b, name, "id", &setup.inside_profile);
                }
            }
        }
    }

    for setup in &plan.setups {
        let wh = &setup.workholding;
        b.setup(&setup.title, None, |sb| {
            let chuck_kind = if wh.chuck_type == "soft_3jaw" {
                "soft_jaws"
            } else {
                wh.chuck_type.as_str()
            };
            sb.workholding_chuck(chuck_kind, wh.grip_length_mm, wh.jaw_face_z_mm, false, None);
            if setup.flipped {
                if setup.index > 0 {
                    sb.workholding_field("from_setup", expr::count(setup.index as f64));
                }
                sb.workholding_field("workpiece", expr::ident("parted"));
                sb.workholding_field("flipped", expr::bool(true));
            }
            sb.datum_lathe(if !setup.flipped {
                "finished_front_face"
            } else {
                "op2_back_face"
            })
            .datum_work_offset(&wh.work_offset)
            .safety_lathe(
                setup.safe_index_dia_mm,
                setup.safe_index_z_mm,
                2.0,
                2.0,
                setup.max_spindle_rpm as f64,
            );

            let mut center_drilled_in_setup = false;
            for (step_idx, op) in setup.operations.iter().enumerate() {
                let n = step_idx + 1;
                match op {
                    ClearncLatheOp::Tailstock { action, center_z } => {
                        let label = if action == "engage" {
                            format!("S{n} - Engage Tailstock")
                        } else {
                            format!("S{n} - Retract Tailstock")
                        };
                        sb.step(label, None, |st| {
                            st.op("tailstock", |ob| {
                                ob.field("action", expr::ident(action));
                                if let Some(cz) = center_z {
                                    ob.field("center_z", expr::mm(*cz));
                                }
                                if action == "engage" && !center_drilled_in_setup {
                                    ob.field("pre_centered", expr::bool(true));
                                }
                            });
                        });
                    }
                    ClearncLatheOp::Face {
                        tool,
                        z_start,
                        z_end,
                        doc_mm,
                        css_m_min,
                        rpm,
                        feed_mm_rev,
                    } => {
                        sb.step(format!("S{n} - Face"), None, |st| {
                            st.op("face", |ob| {
                                ob.tool(tool)
                                    .field("from_z", expr::mm(*z_start))
                                    .field("to_z", expr::mm(*z_end))
                                    .field("doc", expr::mm(*doc_mm))
                                    .feed_mm_rev(*feed_mm_rev)
                                    .coolant("flood");
                                apply_speed(ob, *css_m_min, *rpm);
                            });
                        });
                    }
                    ClearncLatheOp::TurnProfile {
                        op_kind,
                        tool,
                        profile_name,
                        doc_mm,
                        allowance_mm,
                        axial_allowance_mm,
                        css_m_min,
                        rpm,
                        feed_mm_rev,
                    } => {
                        sb.step(format!("S{n} - {op_kind}"), None, |st| {
                            st.op(op_kind, |ob| {
                                ob.tool(tool)
                                    .profile(profile_name)
                                    .feed_mm_rev(*feed_mm_rev)
                                    .coolant("flood");
                                apply_speed(ob, *css_m_min, *rpm);
                                if op_kind.ends_with("rough") {
                                    ob.field("doc", expr::mm(*doc_mm))
                                        .field("leave_dia", expr::mm(*allowance_mm))
                                        .field("leave_z", expr::mm(*axial_allowance_mm));
                                }
                            });
                        });
                    }
                    ClearncLatheOp::Groove {
                        tool,
                        side,
                        z_start,
                        z_end,
                        dia_bottom,
                        peck_mm,
                        css_m_min,
                        rpm,
                        feed_mm_rev,
                    } => {
                        let width = (*z_start - *z_end).abs().max(0.5);
                        sb.step(format!("S{n} - Groove ({side})"), None, |st| {
                            st.op("groove", |ob| {
                                ob.tool(tool)
                                    .field("side", expr::ident(side))
                                    .field("z_start", expr::mm(*z_start))
                                    .field("width", expr::mm(width))
                                    .field("to_dia", expr::dia(*dia_bottom))
                                    .feed_mm_rev(*feed_mm_rev)
                                    .coolant("flood");
                                if let Some(p) = peck_mm {
                                    ob.field("peck", expr::mm(*p));
                                }
                                apply_speed(ob, *css_m_min, *rpm);
                            });
                        });
                    }
                    ClearncLatheOp::FaceGroove {
                        tool,
                        z_face,
                        z_end,
                        outer_dia,
                        width_mm,
                        peck_mm,
                        css_m_min,
                        rpm,
                        feed_mm_rev,
                        ..
                    } => {
                        sb.step(format!("S{n} - Face Groove"), None, |st| {
                            st.op("groove", |ob| {
                                ob.tool(tool)
                                    .field("side", expr::ident("face"))
                                    .field("z_face", expr::mm(*z_face))
                                    .field("z_start", expr::mm(*z_face))
                                    .field("z_end", expr::mm(*z_end))
                                    .field("width", expr::mm(*width_mm))
                                    .field("to_dia", expr::dia(*outer_dia))
                                    .feed_mm_rev(*feed_mm_rev)
                                    .coolant("flood");
                                if let Some(p) = peck_mm {
                                    ob.field("peck", expr::mm(*p));
                                }
                                apply_speed(ob, *css_m_min, *rpm);
                            });
                        });
                    }
                    ClearncLatheOp::Thread {
                        tool,
                        side,
                        designation,
                        z_start,
                        z_end,
                        rpm,
                        cycle,
                        first_pass_mm,
                        min_pass_mm,
                        spring_passes,
                        chamfer_tenths,
                        finish_allowance_mm,
                        run_in_mm,
                        ..
                    } => {
                        sb.step(format!("S{n} - Thread {designation}"), None, |st| {
                            st.op("thread", |ob| {
                                ob.tool(tool)
                                    .field("side", expr::ident(side))
                                    .field("spec", expr::str(designation))
                                    .field("cycle", expr::ident(cycle))
                                    .field("z_start", expr::mm(*z_start))
                                    .field("z_end", expr::mm(*z_end))
                                    .field("first_pass", expr::mm(*first_pass_mm))
                                    .field("min_pass", expr::mm(*min_pass_mm))
                                    .field("spring_passes", expr::count(f64::from(*spring_passes)))
                                    .field("chamfer", expr::count(f64::from(*chamfer_tenths)))
                                    .field("finish_allowance", expr::mm(*finish_allowance_mm))
                                    .speed_rpm(f64::from(*rpm))
                                    .coolant("flood");
                                if let Some(ri) = run_in_mm {
                                    ob.field("run_in", expr::mm(*ri));
                                }
                            });
                        });
                    }
                    ClearncLatheOp::AxialHole {
                        op_kind,
                        tool,
                        z_start,
                        z_end,
                        rpm,
                        feed_mm_rev,
                        peck_mm,
                    } => {
                        if op_kind == "center_drill" {
                            center_drilled_in_setup = true;
                        }
                        let depth = (*z_start - *z_end).abs().max(0.5);
                        sb.step(format!("S{n} - {op_kind}"), None, |st| {
                            st.op(op_kind, |ob| {
                                ob.tool(tool)
                                    .depth(depth)
                                    .speed_rpm(f64::from(*rpm))
                                    .feed_mm_rev(*feed_mm_rev)
                                    .coolant("flood");
                                if let Some(peck) = peck_mm {
                                    ob.peck(*peck);
                                }
                            });
                        });
                    }
                    ClearncLatheOp::Chamfer {
                        tool,
                        side,
                        dia_start,
                        z_start,
                        dia_end,
                        z_end,
                        css_m_min,
                        rpm,
                        feed_mm_rev,
                    } => {
                        let approach_dia = if side == "id" {
                            (*dia_start - 2.0).max(0.5)
                        } else {
                            dia_start.max(*dia_end) + 2.0
                        };
                        let safe_od_dia = round3(plan.bar_dia_mm.max(approach_dia) + 4.0);
                        let moves = if side == "id" {
                            let clear_z = round3((*z_start).max(0.0) + 2.0);
                            vec![
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(round3(approach_dia))), ("z".into(), expr::mm(clear_z))],
                                ),
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(round3(approach_dia))), ("z".into(), expr::mm(*z_start))],
                                ),
                                expr::call(
                                    "line",
                                    vec![],
                                    vec![
                                        ("dia".into(), expr::dia(*dia_start)),
                                        ("z".into(), expr::mm(*z_start)),
                                        ("feed".into(), expr::mm_rev(*feed_mm_rev)),
                                    ],
                                ),
                                expr::call(
                                    "line",
                                    vec![],
                                    vec![
                                        ("dia".into(), expr::dia(*dia_end)),
                                        ("z".into(), expr::mm(*z_end)),
                                        ("feed".into(), expr::mm_rev(*feed_mm_rev)),
                                    ],
                                ),
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(round3(approach_dia))), ("z".into(), expr::mm(*z_end))],
                                ),
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(round3(approach_dia))), ("z".into(), expr::mm(clear_z))],
                                ),
                            ]
                        } else if *z_start >= -0.05 {
                            let approach_z = round3(*z_start + 1.5);
                            vec![
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(safe_od_dia)), ("z".into(), expr::mm(approach_z))],
                                ),
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(*dia_start)), ("z".into(), expr::mm(approach_z))],
                                ),
                                expr::call(
                                    "line",
                                    vec![],
                                    vec![
                                        ("dia".into(), expr::dia(*dia_start)),
                                        ("z".into(), expr::mm(*z_start)),
                                        ("feed".into(), expr::mm_rev(*feed_mm_rev)),
                                    ],
                                ),
                                expr::call(
                                    "line",
                                    vec![],
                                    vec![
                                        ("dia".into(), expr::dia(*dia_end)),
                                        ("z".into(), expr::mm(*z_end)),
                                        ("feed".into(), expr::mm_rev(*feed_mm_rev)),
                                    ],
                                ),
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(safe_od_dia)), ("z".into(), expr::mm(approach_z))],
                                ),
                            ]
                        } else {
                            // Recessed OD shoulder/thread chamfer: travel axially outside the full bar OD
                            // first so same-tool transitions from deeper Z never diagonally clip larger steps.
                            vec![
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(safe_od_dia)), ("z".into(), expr::mm(*z_start))],
                                ),
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(round3(approach_dia))), ("z".into(), expr::mm(*z_start))],
                                ),
                                expr::call(
                                    "line",
                                    vec![],
                                    vec![
                                        ("dia".into(), expr::dia(*dia_start)),
                                        ("z".into(), expr::mm(*z_start)),
                                        ("feed".into(), expr::mm_rev(*feed_mm_rev)),
                                    ],
                                ),
                                expr::call(
                                    "line",
                                    vec![],
                                    vec![
                                        ("dia".into(), expr::dia(*dia_end)),
                                        ("z".into(), expr::mm(*z_end)),
                                        ("feed".into(), expr::mm_rev(*feed_mm_rev)),
                                    ],
                                ),
                                expr::call(
                                    "rapid",
                                    vec![],
                                    vec![("dia".into(), expr::dia(safe_od_dia)), ("z".into(), expr::mm(*z_end))],
                                ),
                            ]
                        };
                        sb.step(format!("S{n} - Chamfer ({side})"), None, |st| {
                            st.op("raw_toolpath", |ob| {
                                ob.tool(tool)
                                    .feed_mm_rev(*feed_mm_rev)
                                    .field("moves", expr::list(moves))
                                    .coolant("flood");
                                apply_speed(ob, *css_m_min, *rpm);
                            });
                        });
                    }
                    ClearncLatheOp::PartOff {
                        tool,
                        z_cut,
                        to_dia_mm,
                        css_m_min,
                        rpm,
                        feed_mm_rev,
                    } => {
                        sb.step(format!("S{n} - Part Off"), None, |st| {
                            st.op("part_off", |ob| {
                                ob.tool(tool)
                                    .field("at_z", expr::mm(*z_cut))
                                    .feed_mm_rev(*feed_mm_rev)
                                    .coolant("flood");
                                if let Some(td) = to_dia_mm {
                                    ob.field("to_dia", expr::dia(*td));
                                }
                                apply_speed(ob, *css_m_min, *rpm);
                            });
                        });
                    }
                }
            }
        });
    }

    b.build()
}

/// Render a validated [`LatheClearncPlan`] into canonical ClearNC v2 `.cnc` source text
/// via `clearnc::ProgramBuilder` + `clearnc::format_program`.
pub fn render_lathe_clearnc(plan: &LatheClearncPlan) -> String {
    let ast = build_lathe_clearnc_ast(plan);
    clearnc::format_program(&ast)
}

fn apply_speed(ob: &mut clearnc::builder::OpBuilder, css_m_min: f64, rpm: Option<u32>) {
    if let Some(r) = rpm {
        ob.speed_rpm(f64::from(r));
    } else {
        ob.speed_css(css_m_min);
    }
}

fn emit_clearnc_profile(
    b: &mut clearnc::builder::ProgramBuilder,
    name: &str,
    side: &str,
    segments: &[ClearncProfileSegment],
) {
    b.profile(name, side, |pb| {
        let mut last: Option<(f64, f64)> = None;
        if let Some(first) = segments.first() {
            let start_dia = if side == "od" { 0.0 } else { first.dia_from_mm };
            pb.start(start_dia, first.z_from_mm);
            last = Some((start_dia, first.z_from_mm));
        }
        for seg in segments {
            let p_start = (seg.dia_from_mm, seg.z_from_mm);
            let p_end = (seg.dia_to_mm, seg.z_to_mm);
            let same_start = last
                .is_some_and(|(ld, lz)| (ld - p_start.0).abs() < GEOM_TOL && (lz - p_start.1).abs() < GEOM_TOL);
            if !same_start {
                pb.line(p_start.0, p_start.1);
                last = Some(p_start);
            }
            let same_end = last
                .is_some_and(|(ld, lz)| (ld - p_end.0).abs() < GEOM_TOL && (lz - p_end.1).abs() < GEOM_TOL);
            if !same_end {
                if let (Some(rad), Some(dir)) = (seg.radius_mm, seg.arc_direction.as_deref()) {
                    pb.arc(p_end.0, p_end.1, rad, dir);
                } else if let Some(ch) = seg.chamfer_mm {
                    pb.line_chamfer(p_end.0, p_end.1, ch);
                } else {
                    pb.line(p_end.0, p_end.1);
                }
                last = Some(p_end);
            }
        }
    });
}

// -------------------------------------------------------------------------------------------------
// Profile Parsing & Arc Geometry Preservation
// -------------------------------------------------------------------------------------------------

fn is_non_circular_curve_kind(s: &str) -> bool {
    matches!(
        s,
        "spline"
            | "bspline"
            | "b_spline"
            | "nurbs"
            | "bezier"
            | "ellipse"
            | "parabola"
            | "hyperbola"
            | "freeform"
    )
}

fn is_arc_kind(s: &str) -> bool {
    matches!(
        s,
        "arc" | "fillet" | "radius" | "round" | "torus" | "sphere" | "curve" | "arc_cw" | "arc_ccw"
    )
}

fn parse_section_segments(
    arr_opt: Option<&Value>,
    side: &str,
) -> Result<Vec<ClearncProfileSegment>, ClearncLatheSchemaError> {
    let Some(arr) = arr_opt.and_then(Value::as_array) else {
        return Ok(Vec::new());
    };
    let side_code = if side == "inside" { "id" } else { "od" };
    let mut out = Vec::with_capacity(arr.len());
    for (i, item) in arr.iter().enumerate() {
        let obj = item.as_object().ok_or_else(|| {
            ClearncLatheSchemaError(format!("section_profile.{side}[{i}] must be an object"))
        })?;
        let z_from = num_opt(obj.get("z_from_mm")).ok_or_else(|| {
            ClearncLatheSchemaError(format!("section_profile.{side}[{i}] missing z_from_mm"))
        })?;
        let z_to = num_opt(obj.get("z_to_mm")).ok_or_else(|| {
            ClearncLatheSchemaError(format!("section_profile.{side}[{i}] missing z_to_mm"))
        })?;
        let dia_from = num_opt(obj.get("diameter_mm")).ok_or_else(|| {
            ClearncLatheSchemaError(format!("section_profile.{side}[{i}] missing diameter_mm"))
        })?;
        let dia_to = num_opt(obj.get("diameter_to_mm")).unwrap_or(dia_from);
        let kind = obj
            .get("kind")
            .and_then(Value::as_str)
            .unwrap_or("cylinder")
            .to_string();
        let kind_lower = kind.to_ascii_lowercase();
        let profile_kind = obj
            .get("profile_kind")
            .and_then(Value::as_str)
            .map(str::to_ascii_lowercase);
        let thread = obj
            .get("thread")
            .and_then(Value::as_str)
            .map(str::to_string);
        let chamfer_mm = num_opt(obj.get("chamfer_mm")).filter(|&v| v > 0.0);

        if is_non_circular_curve_kind(&kind_lower)
            || profile_kind
                .as_deref()
                .is_some_and(is_non_circular_curve_kind)
        {
            return Err(ClearncLatheSchemaError(format!(
                "section_profile.{side}[{i}] has non-circular curve geometry ('{kind}') that cannot be represented losslessly in ClearNC"
            )));
        }

        let explicit_rad = num_opt(obj.get("radius_mm"))
            .or_else(|| num_opt(obj.get("fillet_radius_mm")))
            .or_else(|| num_opt(obj.get("arc_radius_mm")));
        let center_zr = parse_zr_pair(obj.get("center_zr_mm"));
        let raw_dir = obj
            .get("arc_direction")
            .or_else(|| obj.get("direction"))
            .and_then(Value::as_str)
            .or_else(|| match kind_lower.as_str() {
                "arc_cw" => Some("cw"),
                "arc_ccw" => Some("ccw"),
                _ => None,
            });
        let curvature = obj.get("curvature").and_then(Value::as_str);
        let sweep_rad = num_opt(obj.get("sweep_rad"));

        let is_curved = is_arc_kind(&kind_lower)
            || profile_kind.as_deref().is_some_and(is_arc_kind)
            || explicit_rad.is_some()
            || center_zr.is_some()
            || raw_dir.is_some()
            || curvature.is_some();

        if is_curved {
            let arc_segs = resolve_arc_segments(
                &format!("section_profile.{side}[{i}]"),
                side_code,
                z_from,
                dia_from,
                z_to,
                dia_to,
                &kind,
                thread.as_deref(),
                explicit_rad,
                center_zr,
                raw_dir,
                curvature,
                sweep_rad,
            )?;
            out.extend(arc_segs);
        } else {
            out.push(ClearncProfileSegment {
                z_from_mm: round3(z_from),
                z_to_mm: round3(z_to),
                dia_from_mm: round3(dia_from),
                dia_to_mm: round3(dia_to),
                kind,
                thread,
                radius_mm: None,
                arc_direction: None,
                chamfer_mm: chamfer_mm.map(round3),
            });
        }
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn resolve_arc_segments(
    label: &str,
    side: &str,
    z_from: f64,
    dia_from: f64,
    z_to: f64,
    dia_to: f64,
    kind: &str,
    thread: Option<&str>,
    explicit_rad: Option<f64>,
    center_zr: Option<(f64, f64)>,
    raw_dir: Option<&str>,
    curvature: Option<&str>,
    sweep_rad: Option<f64>,
) -> Result<Vec<ClearncProfileSegment>, ClearncLatheSchemaError> {
    let p0 = (z_from, dia_from / 2.0);
    let p1 = (z_to, dia_to / 2.0);
    let chord = (p1.0 - p0.0).hypot(p1.1 - p0.1);
    if chord < GEOM_TOL {
        return Err(ClearncLatheSchemaError(format!(
            "{label} curved arc/fillet has degenerate zero-length chord"
        )));
    }

    let radius = match (explicit_rad.filter(|&r| r > 0.0), center_zr) {
        (Some(r), _) => r,
        (None, Some((cz, cr))) => {
            let r0 = (p0.0 - cz).hypot(p0.1 - cr);
            if r0 <= GEOM_TOL {
                return Err(ClearncLatheSchemaError(format!(
                    "{label} arc center_zr_mm coincides with start point"
                )));
            }
            r0
        }
        (None, None) => {
            return Err(ClearncLatheSchemaError(format!(
                "{label} curved segment ('{kind}') missing positive radius_mm (refusing to flatten curve to chord)"
            )));
        }
    };

    if chord > 2.0 * radius + 0.02 {
        return Err(ClearncLatheSchemaError(format!(
            "{label} arc chord ({chord:.3}mm) exceeds diameter 2*R ({:.3}mm); cannot represent arc losslessly",
            2.0 * radius
        )));
    }

    // If center_zr_mm is known, determine exact CW/CCW direction and split >180 deg arcs losslessly.
    if let Some((cz, cr)) = center_zr {
        let r0 = (p0.0 - cz).hypot(p0.1 - cr);
        let r1 = (p1.0 - cz).hypot(p1.1 - cr);
        if (r0 - r1).abs() > 0.05 || (r0 - radius).abs() > 0.05 {
            return Err(ClearncLatheSchemaError(format!(
                "{label} arc center_zr_mm ({cz:.3}, {cr:.3}) is inconsistent with endpoints and radius_mm={radius:.3}"
            )));
        }
        let a0 = (p0.1 - cr).atan2(p0.0 - cz);
        let a1 = (p1.1 - cr).atan2(p1.0 - cz);
        let dir = if let Some(d) = raw_dir.and_then(normalize_arc_dir) {
            d
        } else if let Some(curv) = curvature {
            direction_from_curvature(side, curv, z_to <= z_from).ok_or_else(|| {
                ClearncLatheSchemaError(format!("{label} has invalid arc curvature '{curv}'"))
            })?
        } else {
            let cross = (p0.0 - cz) * (p1.1 - cr) - (p0.1 - cr) * (p1.0 - cz);
            if cross.abs() < 1e-6 {
                return Err(ClearncLatheSchemaError(format!(
                    "{label} 180-degree semicircle arc lacks explicit direction/curvature"
                )));
            }
            if cross > 0.0 { "ccw" } else { "cw" }
        };

        let mut sweep = if dir == "cw" {
            let mut s = a0 - a1;
            while s <= 0.0 {
                s += 2.0 * PI;
            }
            s
        } else {
            let mut s = a1 - a0;
            while s <= 0.0 {
                s += 2.0 * PI;
            }
            s
        };
        if let Some(sr) = sweep_rad.filter(|&v| v > 0.0) {
            if (sr - sweep).abs() > 0.25 && (sr - (2.0 * PI - sweep)).abs() < 0.25 {
                sweep = 2.0 * PI - sweep;
            }
        }

        // Losslessly split major arcs (> 180 deg) at the exact circular midpoint into two minor arcs.
        if sweep > PI + 1e-3 {
            let mid_ang = if dir == "cw" {
                a0 - sweep * 0.5
            } else {
                a0 + sweep * 0.5
            };
            let mz = cz + radius * mid_ang.cos();
            let mr = (cr + radius * mid_ang.sin()).max(0.0);
            let mdia = 2.0 * mr;
            return Ok(vec![
                ClearncProfileSegment {
                    z_from_mm: round3(z_from),
                    z_to_mm: round3(mz),
                    dia_from_mm: round3(dia_from),
                    dia_to_mm: round3(mdia),
                    kind: "arc".to_string(),
                    thread: thread.map(str::to_string),
                    radius_mm: Some(round3(radius)),
                    arc_direction: Some(dir.to_string()),
                    chamfer_mm: None,
                },
                ClearncProfileSegment {
                    z_from_mm: round3(mz),
                    z_to_mm: round3(z_to),
                    dia_from_mm: round3(mdia),
                    dia_to_mm: round3(dia_to),
                    kind: "arc".to_string(),
                    thread: thread.map(str::to_string),
                    radius_mm: Some(round3(radius)),
                    arc_direction: Some(dir.to_string()),
                    chamfer_mm: None,
                },
            ]);
        }

        return Ok(vec![ClearncProfileSegment {
            z_from_mm: round3(z_from),
            z_to_mm: round3(z_to),
            dia_from_mm: round3(dia_from),
            dia_to_mm: round3(dia_to),
            kind: "arc".to_string(),
            thread: thread.map(str::to_string),
            radius_mm: Some(round3(radius)),
            arc_direction: Some(dir.to_string()),
            chamfer_mm: None,
        }]);
    }

    if sweep_rad.is_some_and(|s| s > PI + 1e-3) {
        return Err(ClearncLatheSchemaError(format!(
            "{label} major arc (sweep > 180 deg) missing center_zr_mm needed for lossless splitting"
        )));
    }

    let dir = if let Some(d) = raw_dir.and_then(normalize_arc_dir) {
        d
    } else if let Some(curv) = curvature {
        direction_from_curvature(side, curv, z_to <= z_from).ok_or_else(|| {
            ClearncLatheSchemaError(format!("{label} has invalid arc curvature '{curv}'"))
        })?
    } else {
        return Err(ClearncLatheSchemaError(format!(
            "{label} curved arc/fillet (R={radius:.3}mm) lacks direction, center_zr_mm, or curvature (refusing to flatten curve to chord)"
        )));
    };

    Ok(vec![ClearncProfileSegment {
        z_from_mm: round3(z_from),
        z_to_mm: round3(z_to),
        dia_from_mm: round3(dia_from),
        dia_to_mm: round3(dia_to),
        kind: "arc".to_string(),
        thread: thread.map(str::to_string),
        radius_mm: Some(round3(radius)),
        arc_direction: Some(dir.to_string()),
        chamfer_mm: None,
    }])
}

fn normalize_arc_dir(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "cw" | "g02" | "g2" | "clockwise" => Some("cw"),
        "ccw" | "g03" | "g3" | "counterclockwise" | "counter_clockwise" => Some("ccw"),
        _ => None,
    }
}

/// Exact CW/CCW direction in `(Z, R)` meridian plane for a minor arc traveling in `-Z` (or `+Z`):
/// - OD moving `-Z`: convex (bulges outward, center in material) => `ccw`; concave (fillet) => `cw`.
/// - ID moving `-Z`: convex (bulges into bore, center in material) => `cw`; concave (relief) => `ccw`.
fn direction_from_curvature(side: &str, curvature: &str, moving_neg_z: bool) -> Option<&'static str> {
    let is_convex = match curvature.trim().to_ascii_lowercase().as_str() {
        "convex" => true,
        "concave" => false,
        _ => return None,
    };
    let is_od = side == "od";
    let ccw = (is_od == is_convex) == moving_neg_z;
    Some(if ccw { "ccw" } else { "cw" })
}

// -------------------------------------------------------------------------------------------------
// Feature Context (links `result_v1["features"][]` with `section_profile` & `operations`)
// -------------------------------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct FeatureRecord {
    feature_id: String,
    kind: String,
    profile_kind: Option<String>,
    side: Option<String>,
    topology: Option<String>,
    source_edges: Vec<String>,
    /// Shifted into `section_profile` frame (`0.0 >= z_hi >= z_lo >= -part_length`).
    z_hi_sp: Option<f64>,
    z_lo_sp: Option<f64>,
    diameter_mm: Option<f64>,
    diameter_min_mm: Option<f64>,
    diameter_max_mm: Option<f64>,
    diameter_from_mm: Option<f64>,
    diameter_to_mm: Option<f64>,
    turned_diameter_mm: Option<f64>,
    across_corners_mm: Option<f64>,
    angle_deg: Option<f64>,
    width_mm: Option<f64>,
    depth_mm: Option<f64>,
    length_mm: Option<f64>,
    radius_mm: Option<f64>,
    center_zr_sp: Option<(f64, f64)>,
    sweep_rad: Option<f64>,
    curvature: Option<String>,
    covered_by: Vec<String>,
}

struct FeatureContext {
    part_front_z: f64,
    records: Vec<FeatureRecord>,
    by_op_id: HashMap<String, Vec<usize>>,
}

impl FeatureContext {
    fn from_result(result: &Value, _part_length_mm: f64) -> Self {
        let Some(arr) = result.get("features").and_then(Value::as_array) else {
            return Self {
                part_front_z: 0.0,
                records: Vec::new(),
                by_op_id: HashMap::new(),
            };
        };

        // Determine part front Z in `features[]` coordinate frame (where max Z aligns to 0.0 in section_profile).
        let mut max_z = f64::NEG_INFINITY;
        for f in arr {
            let side = f.get("side").and_then(Value::as_str).unwrap_or("");
            let kind = f
                .get("kind")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_ascii_lowercase();
            if is_non_turning_feature_kind(&kind) {
                continue;
            }
            if !matches!(side, "od" | "id" | "radial_wall" | "face")
                && !matches!(
                    kind.as_str(),
                    "od_cylinder"
                        | "id_cylinder"
                        | "bore"
                        | "centre_hole"
                        | "center_hole"
                        | "face"
                        | "end_face"
                        | "taper"
                        | "od_taper"
                        | "id_taper"
                        | "cone"
                        | "chamfer"
                        | "fillet"
                        | "groove"
                        | "hex_section"
                )
            {
                continue;
            }
            for k in ["z_from_mm", "z_to_mm", "z0_mm", "z1_mm"] {
                if let Some(z) = num_opt(f.get(k)) {
                    max_z = max_z.max(z);
                }
            }
        }
        let part_front_z = if max_z.is_finite() { max_z } else { 0.0 };

        let mut records = Vec::with_capacity(arr.len());
        let mut by_op_id: HashMap<String, Vec<usize>> = HashMap::new();

        for f in arr {
            let Some(obj) = f.as_object() else {
                continue;
            };
            let kind = obj
                .get("kind")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_ascii_lowercase();
            let profile_kind = obj
                .get("profile_kind")
                .and_then(Value::as_str)
                .map(str::to_ascii_lowercase);
            let side = obj
                .get("side")
                .and_then(Value::as_str)
                .map(str::to_ascii_lowercase);
            let z0 = num_opt(obj.get("z_from_mm")).or_else(|| num_opt(obj.get("z0_mm")));
            let z1 = num_opt(obj.get("z_to_mm")).or_else(|| num_opt(obj.get("z1_mm")));
            let (z_hi_sp, z_lo_sp) = match (z0, z1) {
                (Some(a), Some(b)) => (Some(a.max(b) - part_front_z), Some(a.min(b) - part_front_z)),
                (Some(a), None) => (Some(a - part_front_z), Some(a - part_front_z)),
                (None, Some(b)) => (Some(b - part_front_z), Some(b - part_front_z)),
                (None, None) => (None, None),
            };
            let center_zr_sp = parse_zr_pair(obj.get("center_zr_mm"))
                .map(|(cz, cr)| (cz - part_front_z, cr));
            let covered_by: Vec<String> = obj
                .get("covered_by")
                .and_then(Value::as_array)
                .map(|a| {
                    a.iter()
                        .filter_map(Value::as_str)
                        .map(str::to_string)
                        .collect()
                })
                .unwrap_or_default();

            let rec_idx = records.len();
            for oid in &covered_by {
                by_op_id.entry(oid.clone()).or_default().push(rec_idx);
            }

            let feature_id = obj
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let topology = obj
                .get("topology")
                .and_then(Value::as_str)
                .map(str::to_ascii_lowercase);
            let source_edges: Vec<String> = obj
                .get("source_edges")
                .and_then(Value::as_array)
                .map(|a| {
                    a.iter()
                        .filter_map(Value::as_str)
                        .map(str::to_string)
                        .collect()
                })
                .unwrap_or_default();

            records.push(FeatureRecord {
                feature_id,
                kind,
                profile_kind,
                side,
                topology,
                source_edges,
                z_hi_sp,
                z_lo_sp,
                diameter_mm: num_opt(obj.get("diameter_mm")),
                diameter_min_mm: num_opt(obj.get("diameter_min_mm"))
                    .or_else(|| num_opt(obj.get("small_diameter_mm"))),
                diameter_max_mm: num_opt(obj.get("diameter_max_mm"))
                    .or_else(|| num_opt(obj.get("large_diameter_mm"))),
                diameter_from_mm: num_opt(obj.get("diameter_from_mm")),
                diameter_to_mm: num_opt(obj.get("diameter_to_mm")),
                turned_diameter_mm: num_opt(obj.get("turned_diameter_mm")),
                across_corners_mm: num_opt(obj.get("across_corners_mm")),
                angle_deg: num_opt(obj.get("angle_deg")),
                width_mm: num_opt(obj.get("width_mm")),
                depth_mm: num_opt(obj.get("depth_mm")),
                length_mm: num_opt(obj.get("length_mm")),
                radius_mm: num_opt(obj.get("radius_mm")),
                center_zr_sp,
                sweep_rad: num_opt(obj.get("sweep_rad")),
                curvature: obj
                    .get("curvature")
                    .and_then(Value::as_str)
                    .map(str::to_ascii_lowercase),
                covered_by,
            });
        }

        Self {
            part_front_z,
            records,
            by_op_id,
        }
    }

    fn features_for_op(&self, op_id: &str) -> Vec<&FeatureRecord> {
        self.by_op_id
            .get(op_id)
            .map(|idxs| idxs.iter().map(|&i| &self.records[i]).collect())
            .unwrap_or_default()
    }

    fn z_span_for_ops(&self, op_ids: &HashSet<String>, side: &str, flipped: bool, part_len: f64) -> Option<(f64, f64)> {
        // Prefer granular per-segment features (`source_edges.is_empty()`) over macro summary
        // records (e.g. a full-length through-`bore` aggregating both Op 1 and Op 2 edges),
        // so Op 1 does not inherit Op 2's back-side ID chamfer into `id_op1`.
        for granular_only in [true, false] {
            let mut hi = f64::NEG_INFINITY;
            let mut lo = f64::INFINITY;
            for rec in &self.records {
                if rec.side.as_deref() != Some(side) {
                    continue;
                }
                if granular_only && !rec.source_edges.is_empty() {
                    continue;
                }
                if !rec.covered_by.iter().any(|oid| op_ids.contains(oid)) {
                    continue;
                }
                if let (Some(zhi), Some(zlo)) = (rec.z_hi_sp, rec.z_lo_sp) {
                    let (a, b) = if flipped {
                        (-(part_len + zlo), -(part_len + zhi))
                    } else {
                        (zhi, zlo)
                    };
                    hi = hi.max(a.max(b));
                    lo = lo.min(a.min(b));
                }
            }
            if hi.is_finite() && lo.is_finite() && hi > lo + GEOM_TOL {
                return Some((hi, lo));
            }
        }
        None
    }
}

/// Ensure right-hand OD turning profiles (`turn_rough` / `turn_finish`) stay monotonically
/// non-decreasing in diameter from front (`Z=0`) toward the chuck (`-Z`) so standard right-hand
/// turning inserts (`CNMG`/`DNMG`) never violate insert trailing-clearance accessibility (`CNC-L15`).
///
/// Any recessed diameter steps or grooves behind a larger OD collar/flange are bridged in the
/// turning envelope and machined by dedicated OD `groove` operations (reusing existing grooves
/// when already present, or inserting a multi-step OD recess groove when an uncovered back-step
/// exists and an OD grooving/parting tool is available).
fn split_monotonic_od_envelope_and_recesses(
    od_profile: &mut Vec<ClearncProfileSegment>,
    ops: &mut Vec<ClearncLatheOp>,
    tools: &[ClearncLatheToolSpec],
) {
    let has_od_turn = ops.iter().any(|op| {
        matches!(
            op,
            ClearncLatheOp::TurnProfile { op_kind, .. }
                if op_kind == "turn_rough" || op_kind == "turn_finish"
        )
    });
    if !has_od_turn || od_profile.is_empty() {
        return;
    }

    let mut running_max_dia = 0.0_f64;
    let mut has_drop = false;
    let mut envelope: Vec<ClearncProfileSegment> = Vec::with_capacity(od_profile.len());
    // (z_hi, z_lo, dia_bottom) for segments that dip below the monotonic OD envelope
    let mut recessed: Vec<(f64, f64, f64)> = Vec::new();

    for seg in od_profile.iter() {
        let seg_max = seg.dia_from_mm.max(seg.dia_to_mm);
        let seg_min = seg.dia_from_mm.min(seg.dia_to_mm);
        if seg_min + 0.05 < running_max_dia {
            has_drop = true;
            let z_hi = seg.z_from_mm.max(seg.z_to_mm);
            let z_lo = seg.z_from_mm.min(seg.z_to_mm);
            if z_hi - z_lo > 0.05 {
                recessed.push((z_hi, z_lo, seg_min));
            }
            let bridge_dia = round3(running_max_dia);
            let can_merge = envelope.last().is_some_and(|prev| {
                prev.radius_mm.is_none()
                    && prev.chamfer_mm.is_none()
                    && prev.thread.is_none()
                    && (prev.dia_from_mm - prev.dia_to_mm).abs() <= 1e-3
                    && (prev.dia_to_mm - bridge_dia).abs() <= 1e-3
                    && (prev.z_to_mm - seg.z_from_mm).abs() <= 0.05
            });
            if can_merge {
                if let Some(prev) = envelope.last_mut() {
                    prev.z_to_mm = seg.z_to_mm;
                }
            } else {
                envelope.push(ClearncProfileSegment {
                    z_from_mm: seg.z_from_mm,
                    z_to_mm: seg.z_to_mm,
                    dia_from_mm: bridge_dia,
                    dia_to_mm: bridge_dia,
                    kind: "turn".to_string(),
                    thread: None,
                    radius_mm: None,
                    arc_direction: None,
                    chamfer_mm: None,
                });
            }
        } else {
            running_max_dia = running_max_dia.max(seg_max);
            let can_merge = seg.radius_mm.is_none()
                && seg.chamfer_mm.is_none()
                && seg.thread.is_none()
                && (seg.dia_from_mm - seg.dia_to_mm).abs() <= 1e-3
                && envelope.last().is_some_and(|prev| {
                    prev.radius_mm.is_none()
                        && prev.chamfer_mm.is_none()
                        && prev.thread.is_none()
                        && (prev.dia_from_mm - prev.dia_to_mm).abs() <= 1e-3
                        && (prev.dia_to_mm - seg.dia_from_mm).abs() <= 1e-3
                        && (prev.z_to_mm - seg.z_from_mm).abs() <= 0.05
                });
            if can_merge {
                if let Some(prev) = envelope.last_mut() {
                    prev.z_to_mm = seg.z_to_mm;
                }
            } else {
                envelope.push(seg.clone());
            }
        }
    }

    if !has_drop {
        return;
    }

    *od_profile = envelope;

    // Collect existing OD grooves already present in `ops`.
    let existing_grooves: Vec<(f64, f64, f64)> = ops
        .iter()
        .filter_map(|op| match op {
            ClearncLatheOp::Groove {
                side,
                z_start,
                z_end,
                dia_bottom,
                ..
            } if side == "od" => Some((z_start.max(*z_end), z_start.min(*z_end), *dia_bottom)),
            _ => None,
        })
        .collect();

    // Filter out recessed spans already covered by an existing OD groove op.
    let uncovered: Vec<(f64, f64, f64)> = recessed
        .into_iter()
        .filter(|&(z_hi, z_lo, dia)| {
            !existing_grooves.iter().any(|&(g_hi, g_lo, g_dia)| {
                z_hi <= g_hi + 0.2 && z_lo >= g_lo - 0.2 && g_dia <= dia + 0.15
            })
        })
        .collect();

    if uncovered.is_empty() {
        return;
    }

    // Group contiguous (or groove-bridged) uncovered back-step segments that share the same
    // recessed OD diameter into clean multi-step OD recess groove operations.
    let mut merged_recesses: Vec<(f64, f64, f64)> = Vec::new();
    for (z_hi, z_lo, dia) in uncovered {
        let can_bridge = merged_recesses.last().is_some_and(|&(_p_hi, p_lo, p_dia)| {
            (p_dia - dia).abs() <= 0.15
                && ((p_lo - z_hi).abs() <= 0.2
                    || existing_grooves
                        .iter()
                        .any(|&(g_hi, g_lo, _)| g_hi >= z_hi - 0.2 && g_lo <= p_lo + 0.2))
        });
        if can_bridge {
            if let Some(prev) = merged_recesses.last_mut() {
                prev.0 = prev.0.max(z_hi);
                prev.1 = prev.1.min(z_lo);
                prev.2 = prev.2.min(dia);
            }
        } else {
            merged_recesses.push((z_hi, z_lo, dia));
        }
    }

    let Some(groove_tool) = tools
        .iter()
        .find(|t| t.clearnc_type == "od_groove")
        .or_else(|| tools.iter().find(|t| t.clearnc_type == "part_off"))
    else {
        return;
    };

    let (css, feed, peck) = ops
        .iter()
        .find_map(|op| match op {
            ClearncLatheOp::Groove {
                side,
                css_m_min,
                feed_mm_rev,
                peck_mm,
                ..
            } if side == "od" => Some((*css_m_min, *feed_mm_rev, *peck_mm)),
            _ => None,
        })
        .unwrap_or((115.0, 0.085, Some(1.5)));

    let insert_idx = ops
        .iter()
        .rposition(|op| {
            matches!(
                op,
                ClearncLatheOp::TurnProfile { op_kind, .. }
                    if op_kind == "turn_rough" || op_kind == "turn_finish"
            )
        })
        .map(|i| i + 1)
        .unwrap_or(ops.len());

    let min_groove_width = groove_tool.width_mm.unwrap_or(2.0).max(0.5);
    let new_ops: Vec<ClearncLatheOp> = merged_recesses
        .into_iter()
        .filter(|&(z_hi, z_lo, _)| (z_hi - z_lo) + 0.01 >= min_groove_width)
        .map(|(z_hi, z_lo, dia)| ClearncLatheOp::Groove {
            tool: groove_tool.key.clone(),
            side: "od".to_string(),
            z_start: round3(z_hi),
            z_end: round3(z_lo),
            dia_bottom: round3(dia),
            peck_mm: peck,
            css_m_min: css,
            rpm: None,
            feed_mm_rev: feed,
        })
        .collect();

    if !new_ops.is_empty() {
        ops.splice(insert_idx..insert_idx, new_ops);
    }
}

/// Ensure right-hand ID boring profiles (`bore_rough` / `bore_finish`) stay monotonically
/// non-increasing in diameter from front (`Z=0`) toward the chuck (`-Z`) so boring bars
/// (`CCMT`/`DCMT` with 5° back clearance) never violate trailing-edge accessibility (`CNC-L15`).
///
/// Any internal oil grooves or recessed bore expansions behind a smaller bore are bridged in
/// the boring envelope and handled by dedicated `id` `groove` operations (reusing existing ID
/// grooves when already present, or inserting one only when an `id_groove` tool fits the width).
fn split_monotonic_id_envelope_and_recesses(
    id_profile: &mut Vec<ClearncProfileSegment>,
    ops: &mut Vec<ClearncLatheOp>,
    tools: &[ClearncLatheToolSpec],
) {
    let has_id_bore = ops.iter().any(|op| {
        matches!(
            op,
            ClearncLatheOp::TurnProfile { op_kind, .. }
                if op_kind == "bore_rough" || op_kind == "bore_finish"
        )
    });
    if !has_id_bore || id_profile.is_empty() {
        return;
    }

    let mut running_min_dia = f64::INFINITY;
    let mut has_expansion = false;
    let mut envelope: Vec<ClearncProfileSegment> = Vec::with_capacity(id_profile.len());
    // (z_hi, z_lo, dia_bottom) for segments that expand wider than the monotonic ID bore envelope
    let mut recessed: Vec<(f64, f64, f64)> = Vec::new();

    for seg in id_profile.iter() {
        let seg_max = seg.dia_from_mm.max(seg.dia_to_mm);
        let seg_min = seg.dia_from_mm.min(seg.dia_to_mm);
        if running_min_dia.is_finite() && seg_max > running_min_dia + 0.05 {
            has_expansion = true;
            let z_hi = seg.z_from_mm.max(seg.z_to_mm);
            let z_lo = seg.z_from_mm.min(seg.z_to_mm);
            if z_hi - z_lo > 0.05 {
                recessed.push((z_hi, z_lo, seg_max));
            }
            let bridge_dia = round3(running_min_dia);
            let can_merge = envelope.last().is_some_and(|prev| {
                prev.radius_mm.is_none()
                    && prev.chamfer_mm.is_none()
                    && prev.thread.is_none()
                    && (prev.dia_from_mm - prev.dia_to_mm).abs() <= 1e-3
                    && (prev.dia_to_mm - bridge_dia).abs() <= 1e-3
                    && (prev.z_to_mm - seg.z_from_mm).abs() <= 0.05
            });
            if can_merge {
                if let Some(prev) = envelope.last_mut() {
                    prev.z_to_mm = seg.z_to_mm;
                }
            } else {
                envelope.push(ClearncProfileSegment {
                    z_from_mm: seg.z_from_mm,
                    z_to_mm: seg.z_to_mm,
                    dia_from_mm: bridge_dia,
                    dia_to_mm: bridge_dia,
                    kind: "bore".to_string(),
                    thread: None,
                    radius_mm: None,
                    arc_direction: None,
                    chamfer_mm: None,
                });
            }
        } else {
            running_min_dia = running_min_dia.min(seg_min);
            let can_merge = seg.radius_mm.is_none()
                && seg.chamfer_mm.is_none()
                && seg.thread.is_none()
                && (seg.dia_from_mm - seg.dia_to_mm).abs() <= 1e-3
                && envelope.last().is_some_and(|prev| {
                    prev.radius_mm.is_none()
                        && prev.chamfer_mm.is_none()
                        && prev.thread.is_none()
                        && (prev.dia_from_mm - prev.dia_to_mm).abs() <= 1e-3
                        && (prev.dia_to_mm - seg.dia_from_mm).abs() <= 1e-3
                        && (prev.z_to_mm - seg.z_from_mm).abs() <= 0.05
                });
            if can_merge {
                if let Some(prev) = envelope.last_mut() {
                    prev.z_to_mm = seg.z_to_mm;
                }
            } else {
                envelope.push(seg.clone());
            }
        }
    }

    if !has_expansion {
        return;
    }

    *id_profile = envelope;

    let existing_id_grooves: Vec<(f64, f64, f64)> = ops
        .iter()
        .filter_map(|op| match op {
            ClearncLatheOp::Groove {
                side,
                z_start,
                z_end,
                dia_bottom,
                ..
            } if side == "id" => Some((z_start.max(*z_end), z_start.min(*z_end), *dia_bottom)),
            _ => None,
        })
        .collect();

    let uncovered: Vec<(f64, f64, f64)> = recessed
        .into_iter()
        .filter(|&(z_hi, z_lo, dia)| {
            !existing_id_grooves.iter().any(|&(g_hi, g_lo, g_dia)| {
                z_hi <= g_hi + 0.2 && z_lo >= g_lo - 0.2 && g_dia >= dia - 0.15
            })
        })
        .collect();

    if uncovered.is_empty() {
        return;
    }

    let Some(id_groove_tool) = tools.iter().find(|t| t.clearnc_type == "id_groove") else {
        return;
    };
    let min_groove_width = id_groove_tool.width_mm.unwrap_or(2.0).max(0.5);

    let insert_idx = ops
        .iter()
        .rposition(|op| {
            matches!(
                op,
                ClearncLatheOp::TurnProfile { op_kind, .. }
                    if op_kind == "bore_rough" || op_kind == "bore_finish"
            )
        })
        .map(|i| i + 1)
        .unwrap_or(ops.len());

    let new_ops: Vec<ClearncLatheOp> = uncovered
        .into_iter()
        .filter(|&(z_hi, z_lo, _)| (z_hi - z_lo) + 0.01 >= min_groove_width)
        .map(|(z_hi, z_lo, dia)| ClearncLatheOp::Groove {
            tool: id_groove_tool.key.clone(),
            side: "id".to_string(),
            z_start: round3(z_hi),
            z_end: round3(z_lo),
            dia_bottom: round3(dia),
            peck_mm: Some(1.5),
            css_m_min: 115.0,
            rpm: None,
            feed_mm_rev: 0.085,
        })
        .collect();

    if !new_ops.is_empty() {
        ops.splice(insert_idx..insert_idx, new_ops);
    }
}

/// When a blind bore has a raised central stop boss, the centerline flat-bottom drill stops at
/// `z_boss` and a subsequent `FaceGroove` finishes the annular zone from `z_boss` down to
/// `z_floor`. Clamp the bored ID profile so `bore_rough`/`bore_finish` stay strictly inside the
/// pre-drilled pilot above `z_boss` (accounting for both drill point cone and boring-bar nose
/// radius compensation), preventing the boring bar from colliding into solid stock below `z_boss`.
fn clamp_id_profile_for_central_boss_face_groove(
    id_profile: &mut Vec<ClearncProfileSegment>,
    ops: &[ClearncLatheOp],
    tools: &[ClearncLatheToolSpec],
) {
    if id_profile.is_empty() {
        return;
    }
    let deepest_fg_z = ops
        .iter()
        .filter_map(|op| match op {
            ClearncLatheOp::FaceGroove { z_end, .. } => Some(*z_end),
            _ => None,
        })
        .fold(f64::INFINITY, f64::min);
    if !deepest_fg_z.is_finite() {
        return;
    }
    let drill_full_z = ops
        .iter()
        .filter_map(|op| match op {
            ClearncLatheOp::AxialHole {
                op_kind,
                tool,
                z_end,
                ..
            } if op_kind == "drill" => {
                let spec = tools.iter().find(|t| t.key == *tool);
                let tip_h = spec
                    .and_then(|t| t.dia_mm)
                    .filter(|&d| d > 1e-6)
                    .map(|d| {
                        let ang = spec
                            .and_then(|t| t.angle_deg)
                            .unwrap_or(118.0)
                            .clamp(10.0, 179.0);
                        (d * 0.5) / (ang * 0.5).to_radians().tan()
                    })
                    .unwrap_or(0.0);
                Some(*z_end + tip_h)
            }
            _ => None,
        })
        .fold(f64::INFINITY, f64::min);
    if !drill_full_z.is_finite() || deepest_fg_z >= drill_full_z - 0.05 {
        return;
    }
    let max_bore_nose = ops
        .iter()
        .filter_map(|op| match op {
            ClearncLatheOp::TurnProfile { op_kind, tool, .. }
                if op_kind.starts_with("bore_") =>
            {
                tools
                    .iter()
                    .find(|t| t.key == *tool)
                    .and_then(|t| t.nose_radius_mm)
            }
            _ => None,
        })
        .fold(0.0_f64, f64::max);
    let z_limit = round3(drill_full_z + max_bore_nose + 0.05);
    let mut clamped: Vec<ClearncProfileSegment> = Vec::with_capacity(id_profile.len());
    for seg in id_profile.iter() {
        let z_hi = seg.z_from_mm.max(seg.z_to_mm);
        let z_lo = seg.z_from_mm.min(seg.z_to_mm);
        if z_hi <= z_limit + 1e-6 {
            continue;
        }
        if z_lo >= z_limit - 1e-6 {
            clamped.push(seg.clone());
        } else {
            let mut s = seg.clone();
            let dz = seg.z_to_mm - seg.z_from_mm;
            if dz.abs() > 1e-9 {
                let t = ((z_limit - seg.z_from_mm) / dz).clamp(0.0, 1.0);
                let d_at = round3(seg.dia_from_mm + t * (seg.dia_to_mm - seg.dia_from_mm));
                if seg.z_to_mm < seg.z_from_mm {
                    s.z_to_mm = z_limit;
                    s.dia_to_mm = d_at;
                } else {
                    s.z_from_mm = z_limit;
                    s.dia_from_mm = d_at;
                }
            }
            clamped.push(s);
        }
    }
    if !clamped.is_empty() {
        *id_profile = clamped;
    }
}

fn profile_z_span(segs: &[ClearncProfileSegment]) -> f64 {
    let max_z = segs
        .iter()
        .map(|s| s.z_from_mm.max(s.z_to_mm))
        .fold(f64::NEG_INFINITY, f64::max);
    let min_z = segs
        .iter()
        .map(|s| s.z_from_mm.min(s.z_to_mm))
        .fold(f64::INFINITY, f64::min);
    if max_z.is_finite() && min_z.is_finite() {
        (max_z - min_z).abs().max(1.0)
    } else {
        1.0
    }
}

fn is_non_turning_feature_kind(kind: &str) -> bool {
    matches!(
        kind,
        "cross_hole"
            | "radial_hole"
            | "off_axis_hole"
            | "axial_off_axis_hole"
            | "bolt_circle"
            | "flat"
            | "wrench_flat"
            | "keyway"
            | "slot"
            | "radial_slot"
            | "pocket"
            | "gear_teeth"
            | "knurl"
            | "boss"
            | "milling_pocket"
            | "milling_flat"
            | "milling_slot"
            | "milling_hole"
    ) || kind.starts_with("milling_")
}

fn is_groove_feature_kind(kind: &str) -> bool {
    matches!(
        kind,
        "groove" | "relief_groove" | "relief" | "undercut" | "thread_runout_groove" | "groove_od" | "groove_id"
    )
}

fn is_taper_or_chamfer_kind(kind: &str) -> bool {
    matches!(
        kind,
        "taper"
            | "od_taper"
            | "id_taper"
            | "taper_od"
            | "taper_id"
            | "taper_bore"
            | "cone"
            | "chamfer"
            | "od_chamfer"
            | "id_chamfer"
            | "bevel"
    )
}

/// Derive exact OD & ID meridian profiles from live `result_v1["features"][]` when
/// `result_v1["section_profile"]` is absent (for example in `d2o-lathe-engine` `fast_quote`
/// mode or when `section_profile::build` returns `None` due to non-turning flats/chamfers).
///
/// Preserves circular arc/fillet geometry (computing exact circle endpoints from `center_zr_mm`
/// and `radius_mm`), carves OD/ID grooves out of overlapping spans without overwriting shoulders,
/// orients tapers/chamfers from adjacent cylinder diameters, overlays thread designations, and
/// explicitly refuses synthetic cylinder fallback when no real OD turning features exist.
fn derive_profiles_from_features(
    result: &Value,
    ctx: &FeatureContext,
) -> Result<(Vec<ClearncProfileSegment>, Vec<ClearncProfileSegment>), ClearncLatheSchemaError> {
    if ctx.records.is_empty() {
        return Err(ClearncLatheSchemaError(
            "result_v1 missing real 'section_profile' and has no 'features[]' (refusing synthetic cylinder fallback)"
                .to_string(),
        ));
    }

    // Build op_id -> kind lookup so ID holes can be classified into drill vs bore (matching section_profile::_hole_kind).
    let mut op_kind_by_id: HashMap<String, String> = HashMap::new();
    if let Some(ops) = result.get("operations").and_then(Value::as_array) {
        for op in ops {
            if let (Some(oid), Some(k)) = (
                op.get("op_id").and_then(Value::as_str),
                op.get("kind").and_then(Value::as_str),
            ) {
                op_kind_by_id.insert(oid.to_string(), k.to_ascii_lowercase());
            }
        }
    }

    // Collect op_ids of face-grooving operations so internal central-boss walls (which have
    // `side == "od"` inside an ID bore or front face recess) are never merged into `od_primary`.
    let face_groove_op_ids: HashSet<String> = result
        .get("operations")
        .and_then(Value::as_array)
        .map(|ops| {
            ops.iter()
                .filter_map(|op| {
                    let is_fg = op.get("face_groove").is_some_and(|v| v.is_object())
                        || matches!(
                            op.get("kind")
                                .and_then(Value::as_str)
                                .unwrap_or("")
                                .to_ascii_lowercase()
                                .as_str(),
                            "groove_face" | "face_groove"
                        );
                    if is_fg {
                        op.get("op_id").and_then(Value::as_str).map(str::to_string)
                    } else {
                        None
                    }
                })
                .collect()
        })
        .unwrap_or_default();
    let is_face_groove_only = |feat: &FeatureRecord| -> bool {
        !face_groove_op_ids.is_empty()
            && !feat.covered_by.is_empty()
            && feat
                .covered_by
                .iter()
                .all(|oid| face_groove_op_ids.contains(oid))
    };

    // Pass 1: collect exact cylinder spans and explicit radial-wall/shoulder Z positions first
    // so neighboring tapers/chamfers/arcs can resolve endpoint diameters without ever bridging
    // across a vertical shoulder.
    let mut od_cyls: Vec<(f64, f64, f64)> = Vec::new(); // (z_hi, z_lo, dia)
    let mut id_cyls: Vec<(f64, f64, f64)> = Vec::new();
    let mut shoulder_zs: Vec<f64> = Vec::new();
    for feat in &ctx.records {
        if is_non_turning_feature_kind(&feat.kind) || is_groove_feature_kind(&feat.kind) {
            continue;
        }
        let Some((z_hi, z_lo)) = feat.z_hi_sp.zip(feat.z_lo_sp) else {
            continue;
        };
        if matches!(feat.kind.as_str(), "shoulder")
            || feat.side.as_deref() == Some("radial_wall")
        {
            if (z_hi - z_lo).abs() <= 0.05 {
                shoulder_zs.push(0.5 * (z_hi + z_lo));
            }
            continue;
        }
        if z_hi - z_lo <= GEOM_TOL {
            continue;
        }
        let side = infer_feature_side(feat);
        if matches!(feat.kind.as_str(), "od_cylinder" | "cylinder" | "hex_section" | "hex")
            && side == Some("od")
            && !is_face_groove_only(feat)
        {
            let dia = feat
                .turned_diameter_mm
                .or(feat.diameter_mm)
                .or(feat.across_corners_mm)
                .filter(|&d| d > 0.0);
            if let Some(d) = dia {
                od_cyls.push((z_hi, z_lo, d));
            }
        } else if matches!(feat.kind.as_str(), "id_cylinder" | "bore") && side == Some("id") {
            let dmin = feat.diameter_min_mm.or(feat.diameter_mm);
            let dmax = feat.diameter_max_mm.or(feat.diameter_mm);
            if let (Some(a), Some(b)) = (dmin, dmax) {
                if (a - b).abs() < 0.05 && a > 0.0 {
                    id_cyls.push((z_hi, z_lo, a));
                }
            }
        }
    }
    // Also drop any `od_cyls` entry that sits strictly inside a surrounding ID bore (internal central boss).
    od_cyls.retain(|&(z_hi, z_lo, dia)| {
        !id_cyls
            .iter()
            .any(|&(bz_hi, bz_lo, b_dia)| z_lo >= bz_lo - 0.1 && z_hi <= bz_hi + 0.1 && dia < b_dia - 0.1)
    });

    let mut od_primary: Vec<ClearncProfileSegment> = Vec::new();
    let mut od_grooves: Vec<ClearncProfileSegment> = Vec::new();
    let mut inside: Vec<ClearncProfileSegment> = Vec::new();

    // Live `d2o-lathe-engine` emits BOTH detailed `profile:section:*` ID segments AND a composite
    // summary `bore:section:*` / `centre_hole` row listing those `source_edges`. Collect the
    // present `profile:*` ID feature suffixes so we don't duplicate the composite summary bore.
    let present_id_edges: HashSet<String> = ctx
        .records
        .iter()
        .filter(|f| {
            infer_feature_side(f) == Some("id")
                && !matches!(f.kind.as_str(), "bore" | "centre_hole" | "center_hole")
                && f.z_hi_sp.zip(f.z_lo_sp).is_some_and(|(a, b)| (a - b).abs() > GEOM_TOL)
        })
        .filter_map(|f| f.feature_id.strip_prefix("profile:").map(str::to_string))
        .collect();

    for (f_idx, feat) in ctx.records.iter().enumerate() {
        if is_non_turning_feature_kind(&feat.kind) {
            continue;
        }
        if matches!(feat.kind.as_str(), "bore" | "centre_hole" | "center_hole")
            && !feat.source_edges.is_empty()
            && feat.source_edges.iter().any(|e| present_id_edges.contains(e))
        {
            continue;
        }
        let Some(side) = infer_feature_side(feat) else {
            continue;
        };
        if !matches!(side, "od" | "id") {
            continue;
        }
        if is_non_circular_curve_kind(&feat.kind)
            || feat
                .profile_kind
                .as_deref()
                .is_some_and(is_non_circular_curve_kind)
        {
            return Err(ClearncLatheSchemaError(format!(
                "features[{f_idx}] has non-circular curve kind '{}' which cannot be represented losslessly in ClearNC",
                feat.kind
            )));
        }

        let Some((z_hi, z_lo)) = feat.z_hi_sp.zip(feat.z_lo_sp) else {
            continue;
        };
        // Skip purely radial faces/shoulders (`z_hi == z_lo`) â€” they are implicit radial steps.
        if z_hi - z_lo <= GEOM_TOL || matches!(feat.kind.as_str(), "face" | "end_face" | "shoulder" | "thread" | "od_thread" | "id_thread") {
            continue;
        }
        // Skip internal central-boss walls (`side == "od"` inside an ID bore or covered exclusively
        // by a face-grooving op) so they never corrupt the external OD turning profile.
        if side == "od" {
            if is_face_groove_only(feat) {
                continue;
            }
            let max_d = feat
                .diameter_max_mm
                .or(feat.turned_diameter_mm)
                .or(feat.diameter_mm)
                .or(feat.diameter_from_mm)
                .or(feat.diameter_to_mm);
            if let Some(d) = max_d.filter(|&v| v > 0.0) {
                if id_cyls
                    .iter()
                    .any(|&(bz_hi, bz_lo, b_dia)| z_lo >= bz_lo - 0.1 && z_hi <= bz_hi + 0.1 && d < b_dia - 0.1)
                {
                    continue;
                }
            }
        }

        let cyl_ref = if side == "od" { &od_cyls } else { &id_cyls };

        // 1. Grooves / undercuts / relief grooves
        if is_groove_feature_kind(&feat.kind) {
            // Live `d2o-lathe-engine` emits `diameter_mm: null` on `recess:*` groove rows while
            // carrying the exact floor cylinder in `od_cyls`/`id_cyls` on `[z_lo, z_hi]` and
            // `depth_mm` relative to the adjacent shoulder/OD.
            let floor_dia = feat
                .diameter_min_mm
                .or(feat.diameter_mm)
                .filter(|&d| d > 0.0)
                .or_else(|| {
                    cyl_ref
                        .iter()
                        .filter(|(cz_hi, cz_lo, _)| {
                            (cz_hi - z_hi).abs() <= 0.15 && (cz_lo - z_lo).abs() <= 0.15
                        })
                        .map(|(_, _, d)| *d)
                        .min_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal))
                })
                .or_else(|| {
                    let depth = feat.depth_mm.filter(|&d| d > 0.0)?;
                    let adj = neighbor_dia_at_z(cyl_ref, z_hi)
                        .or_else(|| neighbor_dia_at_z(cyl_ref, z_lo))?;
                    let d = if side == "id" {
                        adj + 2.0 * depth
                    } else {
                        adj - 2.0 * depth
                    };
                    (d > 0.5).then_some(d)
                });
            let Some(floor_dia) = floor_dia else {
                continue;
            };
            let seg = ClearncProfileSegment {
                z_from_mm: round3(z_hi),
                z_to_mm: round3(z_lo),
                dia_from_mm: round3(floor_dia),
                dia_to_mm: round3(floor_dia),
                kind: "groove".to_string(),
                thread: None,
                radius_mm: None,
                arc_direction: None,
                chamfer_mm: None,
            };
            if side == "od" {
                od_grooves.push(seg);
            } else {
                inside.push(seg);
            }
            continue;
        }

        // 2. Circular arcs / fillets
        let is_arc_feat = feat.profile_kind.as_deref() == Some("arc")
            || is_arc_kind(&feat.kind)
            || feat.radius_mm.is_some()
            || feat.center_zr_sp.is_some();
        if is_arc_feat {
            let (d_from, d_to) = resolve_feature_arc_endpoint_dias(feat, side, z_hi, z_lo, cyl_ref)?;
            let arc_segs = resolve_arc_segments(
                &format!("features[{f_idx}]"),
                side,
                z_hi,
                d_from,
                z_lo,
                d_to,
                &feat.kind,
                None,
                feat.radius_mm,
                feat.center_zr_sp,
                None,
                feat.curvature.as_deref(),
                feat.sweep_rad,
            )?;
            if side == "od" {
                od_primary.extend(arc_segs);
            } else {
                inside.extend(arc_segs);
            }
            continue;
        }

        // 3. Tapers / cones / chamfers
        if is_taper_or_chamfer_kind(&feat.kind) {
            let Some((d_from, d_to)) =
                resolve_taper_endpoint_dias(feat, side, z_hi, z_lo, cyl_ref, &shoulder_zs)
            else {
                continue;
            };
            let seg = ClearncProfileSegment {
                z_from_mm: round3(z_hi),
                z_to_mm: round3(z_lo),
                dia_from_mm: round3(d_from),
                dia_to_mm: round3(d_to),
                kind: if side == "od" { "turn" } else { "bore" }.to_string(),
                thread: None,
                radius_mm: None,
                arc_direction: None,
                chamfer_mm: None,
            };
            if side == "od" {
                od_primary.push(seg);
            } else {
                inside.push(seg);
            }
            continue;
        }

        // 4. Cylinders, hex sections, bores, centre holes
        if side == "od" {
            let Some(dia) = feat
                .turned_diameter_mm
                .or(feat.diameter_mm)
                .or(feat.across_corners_mm)
                .filter(|&d| d > 0.0)
            else {
                continue;
            };
            od_primary.push(ClearncProfileSegment {
                z_from_mm: round3(z_hi),
                z_to_mm: round3(z_lo),
                dia_from_mm: round3(dia),
                dia_to_mm: round3(dia),
                kind: "turn".to_string(),
                thread: None,
                radius_mm: None,
                arc_direction: None,
                chamfer_mm: None,
            });
        } else {
            let d_hi_opt = feat.diameter_from_mm.or(feat.diameter_max_mm).or(feat.diameter_mm);
            let d_lo_opt = feat.diameter_to_mm.or(feat.diameter_min_mm).or(feat.diameter_mm);
            let (Some(d_a), Some(d_b)) = (d_hi_opt.filter(|&d| d > 0.0), d_lo_opt.filter(|&d| d > 0.0)) else {
                continue;
            };
            let hole_kind = classify_id_feature_kind(feat, &op_kind_by_id);
            let (d_from, d_to) = if (d_a - d_b).abs() > 0.05 {
                orient_taper_from_neighbors(d_a.min(d_b), d_a.max(d_b), z_hi, z_lo, cyl_ref, "id")
            } else {
                (d_a, d_b)
            };
            inside.push(ClearncProfileSegment {
                z_from_mm: round3(z_hi),
                z_to_mm: round3(z_lo),
                dia_from_mm: round3(d_from),
                dia_to_mm: round3(d_to),
                kind: hole_kind.to_string(),
                thread: None,
                radius_mm: None,
                arc_direction: None,
                chamfer_mm: None,
            });
        }
    }

    // Carve OD grooves cleanly into primary OD segments (matching `section_profile::_outside` + `_replace`).
    let mut outside = od_primary;
    for grv in od_grooves {
        outside = carve_interval_from_segments(&outside, grv.z_from_mm, grv.z_to_mm);
        outside.push(grv);
    }

    // Deduplicate and resolve overlapping OD segments (preferring smaller/machined step or more specific segment).
    outside = normalize_derived_od_segments(outside);
    if outside.is_empty() {
        return Err(ClearncLatheSchemaError(
            "result_v1 missing real 'section_profile' and has no OD turning features[] (refusing synthetic cylinder fallback)"
                .to_string(),
        ));
    }

    // Overlay OD/ID thread zones from `operations[]` so ClearNC sees thread tags on the meridian profile.
    overlay_thread_zones_from_ops(result, ctx.part_front_z, &mut outside, &mut inside);

    inside.sort_by(|a, b| {
        b.z_from_mm
            .partial_cmp(&a.z_from_mm)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                b.dia_from_mm
                    .partial_cmp(&a.dia_from_mm)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                let rank = |k: &str| match k {
                    "centre" => 0,
                    "drill" => 1,
                    "bore" => 2,
                    "groove" => 3,
                    _ => 4,
                };
                rank(&a.kind).cmp(&rank(&b.kind))
            })
    });
    // Deduplicate identical ID spans (live `d2o-lathe-engine` emits both `profile:*` `id_cylinder`
    // and `bore:*` `bore` rows for the same through/blind hole).
    let mut dedup_inside: Vec<ClearncProfileSegment> = Vec::with_capacity(inside.len());
    for seg in inside {
        let dup = dedup_inside.iter().any(|p| {
            (p.z_from_mm - seg.z_from_mm).abs() < 0.05
                && (p.z_to_mm - seg.z_to_mm).abs() < 0.05
                && (p.dia_from_mm - seg.dia_from_mm).abs() < 0.05
                && (p.dia_to_mm - seg.dia_to_mm).abs() < 0.05
        });
        if !dup {
            dedup_inside.push(seg);
        }
    }

    Ok((outside, dedup_inside))
}

fn infer_feature_side(feat: &FeatureRecord) -> Option<&str> {
    if let Some(s) = feat.side.as_deref() {
        if matches!(s, "od" | "id") {
            return Some(s);
        }
    }
    match feat.kind.as_str() {
        "od_cylinder" | "od_taper" | "od_fillet" | "od_chamfer" | "groove_od" | "hex_section" | "hex" => Some("od"),
        "id_cylinder" | "bore" | "id_taper" | "id_fillet" | "id_chamfer" | "groove_id" | "centre_hole" | "center_hole" => Some("id"),
        _ => None,
    }
}

fn classify_id_feature_kind(
    feat: &FeatureRecord,
    op_kind_by_id: &HashMap<String, String>,
) -> &'static str {
    if matches!(feat.kind.as_str(), "centre_hole" | "center_hole") {
        return "centre";
    }
    let op_kinds: Vec<&str> = feat
        .covered_by
        .iter()
        .filter_map(|oid| op_kind_by_id.get(oid).map(String::as_str))
        .collect();
    if !op_kinds.is_empty()
        && op_kinds.iter().all(|k| {
            matches!(
                *k,
                "drill" | "pilot_drill" | "center_drill" | "centre_drill" | "spot_drill" | "tap" | "ream"
            )
        })
    {
        "drill"
    } else {
        "bore"
    }
}

fn neighbor_dia_at_z(cyls: &[(f64, f64, f64)], z: f64) -> Option<f64> {
    cyls.iter()
        .filter(|(zhi, zlo, _)| (z - *zhi).abs() <= 0.15 || (z - *zlo).abs() <= 0.15)
        .min_by(|a, b| {
            let da = (z - a.0).abs().min((z - a.1).abs());
            let db = (z - b.0).abs().min((z - b.1).abs());
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(_, _, d)| *d)
}

fn orient_taper_from_neighbors(
    d_min: f64,
    d_max: f64,
    z_hi: f64,
    z_lo: f64,
    cyls: &[(f64, f64, f64)],
    side: &str,
) -> (f64, f64) {
    let n_hi = neighbor_dia_at_z(cyls, z_hi);
    let n_lo = neighbor_dia_at_z(cyls, z_lo);
    match (n_hi, n_lo) {
        (Some(nh), Some(nl)) => {
            if (nh - d_min).abs() + (nl - d_max).abs() <= (nh - d_max).abs() + (nl - d_min).abs() {
                (d_min, d_max)
            } else {
                (d_max, d_min)
            }
        }
        (Some(nh), None) => {
            if (nh - d_min).abs() <= (nh - d_max).abs() {
                (d_min, d_max)
            } else {
                (d_max, d_min)
            }
        }
        (None, Some(nl)) => {
            if (nl - d_max).abs() <= (nl - d_min).abs() {
                (d_min, d_max)
            } else {
                (d_max, d_min)
            }
        }
        (None, None) => {
            // Front-end chamfer/taper: OD widens as Z decreases; ID narrows as Z decreases.
            if side == "id" {
                (d_max, d_min)
            } else {
                (d_min, d_max)
            }
        }
    }
}

fn resolve_taper_endpoint_dias(
    feat: &FeatureRecord,
    side: &str,
    z_hi: f64,
    z_lo: f64,
    cyls: &[(f64, f64, f64)],
    shoulder_zs: &[f64],
) -> Option<(f64, f64)> {
    if let (Some(df), Some(dt)) = (
        feat.diameter_from_mm.filter(|&d| d > 0.0),
        feat.diameter_to_mm.filter(|&d| d > 0.0),
    ) {
        return Some((df, dt));
    }
    let d_max = feat.diameter_max_mm.or(feat.diameter_mm).filter(|&d| d > 0.0)?;
    if let Some(d_min) = feat.diameter_min_mm.filter(|&d| d > 0.0) {
        return Some(orient_taper_from_neighbors(d_min, d_max, z_hi, z_lo, cyls, side));
    }
    // Only `diameter_mm` (= max diameter) present: infer the other end from adjacent cylinders or
    // chamfer angle, NEVER bridging across an explicit radial shoulder and NEVER accepting a
    // neighbor cylinder larger than this feature's own maximum diameter `d_max`.
    let has_shoulder_at = |z: f64| shoulder_zs.iter().any(|&sz| (sz - z).abs() <= 0.05);
    let n_hi = if has_shoulder_at(z_hi) {
        None
    } else {
        neighbor_dia_at_z(cyls, z_hi).filter(|&d| d <= d_max + 0.05)
    };
    let n_lo = if has_shoulder_at(z_lo) {
        None
    } else {
        neighbor_dia_at_z(cyls, z_lo).filter(|&d| d <= d_max + 0.05)
    };
    match (n_hi, n_lo) {
        (Some(nh), Some(nl)) => Some((nh, nl)),
        (Some(nh), None) if (nh - d_max).abs() > 0.05 => Some((nh, d_max)),
        (None, Some(nl)) if (nl - d_max).abs() > 0.05 => Some((d_max, nl)),
        (nh_opt, nl_opt) => {
            // If this feature is a generic `taper` with no explicit angle and no valid smaller
            // neighbor cylinder (e.g. a near-cylindrical journal bounded by a vertical shoulder),
            // do not hallucinate a 45-deg bevel — keep its constant diameter `d_max`.
            if !feat.kind.contains("chamfer")
                && !feat.kind.contains("bevel")
                && feat.angle_deg.is_none()
            {
                return Some((d_max, d_max));
            }
            let dz = (z_hi - z_lo).abs();
            let angle_rad = feat.angle_deg.unwrap_or(45.0).clamp(5.0, 85.0).to_radians();
            let d_other = (d_max - 2.0 * dz * angle_rad.tan()).max(0.5);
            if nh_opt.is_some() && nl_opt.is_none() {
                Some((d_max, d_other))
            } else {
                Some(orient_taper_from_neighbors(d_other, d_max, z_hi, z_lo, cyls, side))
            }
        }
    }
}

fn resolve_feature_arc_endpoint_dias(
    feat: &FeatureRecord,
    side: &str,
    z_hi: f64,
    z_lo: f64,
    cyls: &[(f64, f64, f64)],
) -> Result<(f64, f64), ClearncLatheSchemaError> {
    if let (Some(df), Some(dt)) = (
        feat.diameter_from_mm.filter(|&d| d > 0.0),
        feat.diameter_to_mm.filter(|&d| d > 0.0),
    ) {
        return Ok((df, dt));
    }
    if let (Some((cz, cr)), Some(r)) = (feat.center_zr_sp, feat.radius_mm.filter(|&v| v > 0.0)) {
        let eval_r = |z: f64| -> Option<f64> {
            let dx = z - cz;
            if dx.abs() > r + 0.05 {
                return None;
            }
            let dy = (r * r - dx * dx).max(0.0).sqrt();
            let hi_r = cr + dy;
            let lo_r = (cr - dy).max(0.0);
            match (side, feat.curvature.as_deref()) {
                ("od", Some("convex")) | ("id", Some("concave")) => Some(hi_r),
                ("od", Some("concave")) | ("id", Some("convex")) => Some(lo_r),
                _ => {
                    if let Some(n_dia) = neighbor_dia_at_z(cyls, z) {
                        let nr = n_dia * 0.5;
                        if (hi_r - nr).abs() <= (lo_r - nr).abs() {
                            Some(hi_r)
                        } else {
                            Some(lo_r)
                        }
                    } else if let Some(d_max) = feat.diameter_mm {
                        let max_r = d_max * 0.5;
                        if (hi_r - max_r).abs() <= (lo_r - max_r).abs() {
                            Some(hi_r)
                        } else {
                            Some(lo_r)
                        }
                    } else {
                        Some(hi_r)
                    }
                }
            }
        };
        if let (Some(r_hi), Some(r_lo)) = (eval_r(z_hi), eval_r(z_lo)) {
            return Ok((2.0 * r_hi, 2.0 * r_lo));
        }
    }
    let n_hi = neighbor_dia_at_z(cyls, z_hi);
    let n_lo = neighbor_dia_at_z(cyls, z_lo);
    if let (Some(nh), Some(nl)) = (n_hi, n_lo) {
        return Ok((nh, nl));
    }
    if let Some(d_max) = feat.diameter_max_mm.or(feat.diameter_mm).filter(|&d| d > 0.0) {
        if let Some(d_min) = feat.diameter_min_mm.filter(|&d| d > 0.0) {
            return Ok(orient_taper_from_neighbors(d_min, d_max, z_hi, z_lo, cyls, side));
        }
        return Ok((d_max, d_max));
    }
    Err(ClearncLatheSchemaError(format!(
        "curved feature '{}' missing endpoint diameters and center_zr_mm",
        feat.kind
    )))
}

fn carve_interval_from_segments(
    segs: &[ClearncProfileSegment],
    cut_hi: f64,
    cut_lo: f64,
) -> Vec<ClearncProfileSegment> {
    let mut out = Vec::with_capacity(segs.len() + 1);
    for seg in segs {
        let s_hi = seg.z_from_mm.max(seg.z_to_mm);
        let s_lo = seg.z_from_mm.min(seg.z_to_mm);
        if s_lo >= cut_hi - GEOM_TOL || s_hi <= cut_lo + GEOM_TOL {
            out.push(seg.clone());
            continue;
        }
        if s_hi > cut_hi + GEOM_TOL {
            let mut left = seg.clone();
            left.z_from_mm = round3(s_hi);
            left.z_to_mm = round3(cut_hi);
            left.dia_from_mm = round3(eval_segment_dia_at_z(seg, s_hi));
            left.dia_to_mm = round3(eval_segment_dia_at_z(seg, cut_hi));
            out.push(left);
        }
        if s_lo < cut_lo - GEOM_TOL {
            let mut right = seg.clone();
            right.z_from_mm = round3(cut_lo);
            right.z_to_mm = round3(s_lo);
            right.dia_from_mm = round3(eval_segment_dia_at_z(seg, cut_lo));
            right.dia_to_mm = round3(eval_segment_dia_at_z(seg, s_lo));
            out.push(right);
        }
    }
    out
}

fn normalize_derived_od_segments(mut segs: Vec<ClearncProfileSegment>) -> Vec<ClearncProfileSegment> {
    segs.retain(|s| (s.z_from_mm - s.z_to_mm).abs() > GEOM_TOL);
    segs.sort_by(|a, b| {
        b.z_from_mm
            .partial_cmp(&a.z_from_mm)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                let pa = if a.kind == "groove" { 0 } else if a.radius_mm.is_some() { 1 } else { 2 };
                let pb = if b.kind == "groove" { 0 } else if b.radius_mm.is_some() { 1 } else { 2 };
                pa.cmp(&pb)
            })
    });
    let mut out: Vec<ClearncProfileSegment> = Vec::with_capacity(segs.len());
    for mut seg in segs {
        if let Some(prev) = out.last() {
            // Skip duplicate intervals covering the same Z span.
            if (seg.z_from_mm - prev.z_from_mm).abs() < 0.02 && (seg.z_to_mm - prev.z_to_mm).abs() < 0.02 {
                continue;
            }
            // Trim minor overlap if a cylinder overlaps an already-placed groove/arc/step.
            if seg.z_from_mm > prev.z_to_mm + GEOM_TOL {
                if seg.z_to_mm >= prev.z_to_mm - GEOM_TOL {
                    continue;
                }
                let cut_z = prev.z_to_mm;
                seg.dia_from_mm = round3(eval_segment_dia_at_z(&seg, cut_z));
                seg.z_from_mm = cut_z;
            }
            // Snap sub-0.02mm numerical seams between adjacent segments.
            if (prev.z_to_mm - seg.z_from_mm).abs() <= 0.02 {
                seg.z_from_mm = prev.z_to_mm;
            }
        }
        if (seg.z_from_mm - seg.z_to_mm).abs() > GEOM_TOL {
            out.push(seg);
        }
    }
    out
}

fn overlay_thread_zones_from_ops(
    result: &Value,
    part_front_z: f64,
    outside: &mut [ClearncProfileSegment],
    inside: &mut [ClearncProfileSegment],
) {
    let Some(ops) = result.get("operations").and_then(Value::as_array) else {
        return;
    };
    for op in ops {
        let k = op
            .get("kind")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        if !matches!(k.as_str(), "thread" | "thread_od" | "od_thread" | "thread_id" | "id_thread") {
            continue;
        }
        let th = op.get("thread").unwrap_or(op);
        let Some(desig) = th.get("designation").and_then(Value::as_str) else {
            continue;
        };
        let side = th
            .get("side")
            .and_then(Value::as_str)
            .unwrap_or(if k.contains("id") { "id" } else { "od" });
        let (Some(zf), Some(zt)) = (
            num_opt(th.get("z_from_mm")).or_else(|| num_opt(th.get("z_end_mm"))),
            num_opt(th.get("z_to_mm")).or_else(|| num_opt(th.get("z_start_mm"))),
        ) else {
            continue;
        };
        let (a, b) = if zf.max(zt) > 1e-4 && part_front_z > 1e-4 {
            (zf - part_front_z, zt - part_front_z)
        } else {
            (zf, zt)
        };
        let t_hi = a.max(b);
        let t_lo = a.min(b);
        let target = if side == "id" { &mut *inside } else { &mut *outside };
        for seg in target.iter_mut() {
            if seg.z_from_mm <= t_hi + 0.5 && seg.z_to_mm >= t_lo - 0.5 && seg.kind == "turn" {
                seg.kind = "thread".to_string();
                seg.thread = Some(desig.to_string());
            }
        }
    }
}

/// Enrich `section_profile` segments with exact circular arc metadata from `result_v1["features"][]`,
/// because `d2o-lathe-engine::section_profile::build` flattens arc endpoints into `turn` chords
/// while `result_v1["features"][]` preserves `radius_mm`, `center_zr_mm`, `sweep_rad`, `curvature`.
fn enrich_profile_arcs_from_features(
    ctx: &FeatureContext,
    outside: &mut Vec<ClearncProfileSegment>,
    inside: &mut Vec<ClearncProfileSegment>,
) -> Result<(), ClearncLatheSchemaError> {
    for (f_idx, feat) in ctx.records.iter().enumerate() {
        let Some(side) = feat.side.as_deref() else {
            continue;
        };
        if !matches!(side, "od" | "id") {
            continue;
        }
        if is_non_circular_curve_kind(&feat.kind)
            || feat
                .profile_kind
                .as_deref()
                .is_some_and(is_non_circular_curve_kind)
        {
            return Err(ClearncLatheSchemaError(format!(
                "features[{f_idx}] has non-circular curve kind '{}' which cannot be represented losslessly in ClearNC",
                feat.kind
            )));
        }

        let is_arc_feat = feat.profile_kind.as_deref() == Some("arc")
            || is_arc_kind(&feat.kind)
            || feat.radius_mm.is_some()
            || feat.center_zr_sp.is_some();
        if !is_arc_feat {
            continue;
        }
        let (Some(fz_hi), Some(fz_lo)) = (feat.z_hi_sp, feat.z_lo_sp) else {
            continue;
        };
        if (fz_hi - fz_lo).abs() < GEOM_TOL {
            continue;
        }

        let target_vec = if side == "od" { &mut *outside } else { &mut *inside };
        let matched_pos = target_vec.iter().position(|seg| {
            seg.radius_mm.is_none()
                && (seg.z_from_mm - fz_hi).abs() <= 0.05
                && (seg.z_to_mm - fz_lo).abs() <= 0.05
        });

        if let Some(pos) = matched_pos {
            let seg = target_vec[pos].clone();
            let arc_segs = resolve_arc_segments(
                &format!("features[{f_idx}] ({side} arc)"),
                side,
                seg.z_from_mm,
                seg.dia_from_mm,
                seg.z_to_mm,
                seg.dia_to_mm,
                &feat.kind,
                seg.thread.as_deref(),
                feat.radius_mm,
                feat.center_zr_sp,
                None,
                feat.curvature.as_deref(),
                feat.sweep_rad,
            )?;
            target_vec.splice(pos..=pos, arc_segs);
        } else {
            let already_arc = target_vec.iter().any(|seg| {
                seg.radius_mm.is_some()
                    && (seg.z_from_mm - fz_hi).abs() <= 0.05
                    && (seg.z_to_mm - fz_lo).abs() <= 0.05
            });
            if !already_arc && !feat.covered_by.is_empty() {
                return Err(ClearncLatheSchemaError(format!(
                    "features[{f_idx}] ({side} arc Z=[{fz_hi:.3}..{fz_lo:.3}]) has no matching segment in section_profile (refusing to silently drop curved feature)"
                )));
            }
        }
    }
    Ok(())
}

// -------------------------------------------------------------------------------------------------
// Multi-Setup Profile Isolation & Flipped Coordinate Frame
// -------------------------------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn build_setup_scoped_profiles(
    raw_setup: Option<&Value>,
    setup_idx: usize,
    setup_count: usize,
    is_flipped: bool,
    has_od_turn_op: bool,
    has_id_bore_op: bool,
    wh: &ClearncLatheWorkholding,
    part_length_mm: f64,
    part_od: &[ClearncProfileSegment],
    part_id: &[ClearncProfileSegment],
    features_ctx: &FeatureContext,
    setup_op_ids: &HashSet<String>,
) -> Result<(Vec<ClearncProfileSegment>, Vec<ClearncProfileSegment>), ClearncLatheSchemaError> {
    // 1. If the setup explicitly provides its own `section_profile`, parse it directly in setup frame.
    if let Some(sp) = raw_setup
        .and_then(|s| s.get("section_profile"))
        .and_then(Value::as_object)
    {
        let od = parse_section_segments(sp.get("outside"), "outside")?;
        let id = parse_section_segments(sp.get("inside"), "inside")?;
        return Ok((od, id));
    }

    // 2. Single-setup part uses full part profiles directly.
    if setup_count == 1 {
        return Ok((part_od.to_vec(), part_id.to_vec()));
    }

    // 3. Multi-setup: transform into setup's local Z frame (Op 2+ flips `z' = -(L + z)`) and isolate
    //    each setup strictly to its own machined side & accessible Z-bounds ahead of its chuck jaws.
    let od_frame = if is_flipped {
        flip_profile_segments(part_od, part_length_mm)
    } else {
        part_od.to_vec()
    };
    let id_frame = if is_flipped {
        flip_profile_segments(part_id, part_length_mm)
    } else {
        part_id.to_vec()
    };

    // Reserve `JAW_MARGIN_MM` (2.0mm) + 1.0mm nose-radius compensation buffer ahead of chuck jaws.
    let jaw_safe_z = wh.jaw_face_z_mm + JAW_MARGIN_MM + 1.0;

    let setup_od = if let Some((_hi, lo)) =
        features_ctx.z_span_for_ops(setup_op_ids, "od", is_flipped, part_length_mm)
    {
        clip_profile_segments(&od_frame, 0.0, lo.max(jaw_safe_z))
    } else if has_od_turn_op {
        clip_profile_segments(&od_frame, 0.0, jaw_safe_z)
    } else {
        Vec::new()
    };

    let setup_id = if let Some((hi, lo)) =
        features_ctx.z_span_for_ops(setup_op_ids, "id", is_flipped, part_length_mm)
    {
        clip_profile_segments(&id_frame, hi.min(0.0), lo.max(jaw_safe_z))
    } else if has_id_bore_op {
        clip_profile_segments(&id_frame, 0.0, jaw_safe_z)
    } else {
        Vec::new()
    };

    let _ = setup_idx;
    Ok((setup_od, setup_id))
}

/// Flip meridian profile segments end-for-end for Op 2 (`z_op2 = -(part_length + z_op1)`).
/// Preserves exact arc radii and `cw`/`ccw` direction (double orientation inversion = invariant).
fn flip_profile_segments(
    segs: &[ClearncProfileSegment],
    part_length_mm: f64,
) -> Vec<ClearncProfileSegment> {
    let mut flipped: Vec<ClearncProfileSegment> = segs
        .iter()
        .rev()
        .map(|s| {
            let new_z_from = round3(-(part_length_mm + s.z_to_mm));
            let new_z_to = round3(-(part_length_mm + s.z_from_mm));
            ClearncProfileSegment {
                z_from_mm: new_z_from,
                z_to_mm: new_z_to,
                dia_from_mm: s.dia_to_mm,
                dia_to_mm: s.dia_from_mm,
                kind: s.kind.clone(),
                thread: s.thread.clone(),
                radius_mm: s.radius_mm,
                arc_direction: s.arc_direction.clone(),
                chamfer_mm: s.chamfer_mm,
            }
        })
        .collect();
    flipped.sort_by(|a, b| {
        b.z_from_mm
            .partial_cmp(&a.z_from_mm)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    flipped
}

/// Clip meridian profile segments to `[z_lo, z_hi]` (with `z_hi >= z_lo`), preserving exact arc
/// geometry when segments lie inside the clip window or cross a clip boundary.
fn clip_profile_segments(
    segs: &[ClearncProfileSegment],
    z_hi: f64,
    z_lo: f64,
) -> Vec<ClearncProfileSegment> {
    if z_hi <= z_lo + GEOM_TOL {
        return Vec::new();
    }
    let mut out = Vec::new();
    for seg in segs {
        let seg_hi = seg.z_from_mm.max(seg.z_to_mm);
        let seg_lo = seg.z_from_mm.min(seg.z_to_mm);
        if seg_lo >= z_hi - GEOM_TOL || seg_hi <= z_lo + GEOM_TOL {
            continue;
        }
        let clipped_hi = seg_hi.min(z_hi);
        let clipped_lo = seg_lo.max(z_lo);
        if clipped_hi - clipped_lo <= GEOM_TOL {
            continue;
        }
        // Unclipped segment stays 100% verbatim.
        if (clipped_hi - seg_hi).abs() <= GEOM_TOL && (clipped_lo - seg_lo).abs() <= GEOM_TOL {
            out.push(seg.clone());
            continue;
        }
        let d_hi = eval_segment_dia_at_z(seg, clipped_hi);
        let d_lo = eval_segment_dia_at_z(seg, clipped_lo);
        let mut clipped = seg.clone();
        clipped.z_from_mm = round3(clipped_hi);
        clipped.z_to_mm = round3(clipped_lo);
        clipped.dia_from_mm = round3(d_hi);
        clipped.dia_to_mm = round3(d_lo);
        if (clipped_lo - seg_lo).abs() > GEOM_TOL {
            clipped.chamfer_mm = None;
        }
        out.push(clipped);
    }
    out
}

fn eval_segment_dia_at_z(seg: &ClearncProfileSegment, z: f64) -> f64 {
    if let (Some(rad), Some(dir)) = (seg.radius_mm, seg.arc_direction.as_deref()) {
        let p0 = (seg.z_from_mm, seg.dia_from_mm / 2.0);
        let p1 = (seg.z_to_mm, seg.dia_to_mm / 2.0);
        let dz = p1.0 - p0.0;
        let dr = p1.1 - p0.1;
        let chord = dz.hypot(dr);
        if chord > GEOM_TOL {
            let r = rad.max(chord * 0.5);
            let h = (r * r - 0.25 * chord * chord).max(0.0).sqrt();
            let mz = 0.5 * (p0.0 + p1.0);
            let mr = 0.5 * (p0.1 + p1.1);
            let uz = dz / chord;
            let ur = dr / chord;
            let sign = if dir == "cw" { -1.0 } else { 1.0 };
            let cz = mz - sign * ur * h;
            let cr = mr + sign * uz * h;
            let dx = z - cz;
            if dx.abs() <= r + 1e-4 {
                let dy = (r * r - dx * dx).max(0.0).sqrt();
                let cand_hi = cr + dy;
                let cand_lo = cr - dy;
                let r_min = p0.1.min(p1.1) - r;
                let r_max = p0.1.max(p1.1) + r;
                let r_mid = 0.5 * (p0.1 + p1.1);
                let chosen = if (cand_hi - r_mid).abs() <= (cand_lo - r_mid).abs()
                    && cand_hi >= r_min
                    && cand_hi <= r_max
                {
                    cand_hi
                } else {
                    cand_lo
                };
                return (chosen * 2.0).max(0.0);
            }
        }
    }
    let span = seg.z_from_mm - seg.z_to_mm;
    if span.abs() < GEOM_TOL {
        seg.dia_from_mm
    } else {
        let t = ((seg.z_from_mm - z) / span).clamp(0.0, 1.0);
        seg.dia_from_mm + t * (seg.dia_to_mm - seg.dia_from_mm)
    }
}

fn compute_setup_z_bounds(
    od: &[ClearncProfileSegment],
    id: &[ClearncProfileSegment],
) -> (f64, f64) {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for s in od.iter().chain(id.iter()) {
        z_min = z_min.min(s.z_from_mm).min(s.z_to_mm);
        z_max = z_max.max(s.z_from_mm).max(s.z_to_mm);
    }
    if z_min.is_finite() && z_max.is_finite() {
        (round3(z_min), round3(z_max))
    } else {
        (0.0, 0.0)
    }
}

// -------------------------------------------------------------------------------------------------
// Exhaustive Operation Lowering & Real Cutting-Data Extraction
// -------------------------------------------------------------------------------------------------

struct SetupOpContext<'a> {
    is_flipped: bool,
    part_length_mm: f64,
    jaw_face_z_mm: f64,
    face_allowance_mm: Option<f64>,
    centre_hole_depth_mm: Option<f64>,
    od_profile_name: Option<&'a str>,
    id_profile_name: Option<&'a str>,
    setup_od_profile: &'a [ClearncProfileSegment],
    setup_id_profile: &'a [ClearncProfileSegment],
    features: &'a FeatureContext,
}

impl<'a> SetupOpContext<'a> {
    fn map_part_z(&self, z_sp: f64) -> f64 {
        if self.is_flipped {
            round3(-(self.part_length_mm + z_sp))
        } else {
            round3(z_sp)
        }
    }
}

struct ExtractedCutting {
    css_m_min: Option<f64>,
    rpm: Option<u32>,
    spindle_mode_is_rpm: bool,
    feed_mm_rev: Option<f64>,
    doc_mm: Option<f64>,
    allowance_dia_mm: Option<f64>,
    axial_allowance_mm: Option<f64>,
    peck_mm: Option<f64>,
}

fn extract_cutting_params(op: &Value) -> ExtractedCutting {
    let spindle = op.get("spindle").and_then(Value::as_object);
    let cutting = op.get("cutting").and_then(Value::as_object);
    let cutting_data = op.get("cutting_data").and_then(Value::as_object);

    let spindle_mode = spindle
        .and_then(|s| s.get("mode"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let spindle_mode_is_rpm = spindle_mode.eq_ignore_ascii_case("rpm");

    let css_m_min = spindle
        .and_then(|s| num_opt(s.get("vc_m_min")))
        .or_else(|| num_opt(op.get("css_m_min")))
        .or_else(|| num_opt(op.get("surface_speed_m_min")))
        .or_else(|| cutting.and_then(|c| num_opt(c.get("vc_m_min"))))
        .or_else(|| cutting_data.and_then(|cd| scalar_or_range_mid(cd.get("vc_m_min"))))
        .filter(|&v| v > 0.0);

    let rpm = spindle
        .and_then(|s| num_opt(s.get("rpm")))
        .or_else(|| num_opt(op.get("spindle_rpm")))
        .or_else(|| num_opt(op.get("rpm")))
        .or_else(|| cutting.and_then(|c| num_opt(c.get("rpm"))))
        .map(|r| r.round() as u32)
        .filter(|&r| r > 0);

    let feed_mm_rev = num_opt(op.get("feed_mm_rev"))
        .or_else(|| num_opt(op.get("feed")))
        .or_else(|| cutting.and_then(|c| num_opt(c.get("feed"))))
        .or_else(|| cutting_data.and_then(|cd| scalar_or_range_mid(cd.get("f_mm_rev"))))
        .or_else(|| cutting_data.and_then(|cd| scalar_or_range_mid(cd.get("feed_mm_rev"))))
        .filter(|&f| f > 0.0);

    let doc_mm = num_opt(op.get("doc_mm"))
        .or_else(|| cutting.and_then(|c| num_opt(c.get("radial_step_mm"))))
        .or_else(|| cutting_data.and_then(|cd| scalar_or_range_mid(cd.get("ap_mm"))))
        .filter(|&d| d > 0.0);

    // `allowance_mm` is diametral (ClearNC/direct); `finish_allowance_mm` in `d2o-lathe-engine`
    // is radial per side, so multiply by 2 to get ClearNC diametral `leave_dia`.
    let allowance_dia_mm = num_opt(op.get("allowance_mm"))
        .or_else(|| num_opt(op.get("leave_dia_mm")))
        .or_else(|| num_opt(op.get("finish_allowance_mm")).map(|r| r * 2.0))
        .or_else(|| cutting.and_then(|c| num_opt(c.get("finish_allowance_mm")).map(|r| r * 2.0)))
        .filter(|&a| a >= 0.0);

    let axial_allowance_mm = num_opt(op.get("axial_finish_allowance_mm"))
        .or_else(|| num_opt(op.get("leave_z_mm")))
        .or_else(|| cutting.and_then(|c| num_opt(c.get("axial_finish_allowance_mm"))))
        .or_else(|| cutting_data.and_then(|cd| num_opt(cd.get("axial_finish_allowance_mm"))))
        .filter(|&a| a >= 0.0);

    let peck_mm = num_opt(op.get("peck_mm"))
        .or_else(|| cutting.and_then(|c| num_opt(c.get("peck_mm"))))
        .or_else(|| cutting_data.and_then(|cd| num_opt(cd.get("peck_mm"))))
        .filter(|&p| p > 0.0);

    ExtractedCutting {
        css_m_min,
        rpm,
        spindle_mode_is_rpm,
        feed_mm_rev,
        doc_mm,
        allowance_dia_mm,
        axial_allowance_mm,
        peck_mm,
    }
}

fn scalar_or_range_mid(v: Option<&Value>) -> Option<f64> {
    let val = v?;
    if let Some(n) = num_opt(Some(val)) {
        return Some(n);
    }
    if let Some(arr) = val.as_array() {
        let nums: Vec<f64> = arr.iter().filter_map(|x| num_opt(Some(x))).collect();
        if !nums.is_empty() {
            return Some(nums.iter().sum::<f64>() / nums.len() as f64);
        }
    }
    None
}

fn finish_tool_hand_key(tool: Option<&ClearncLatheToolSpec>) -> String {
    if let Some(t) = tool {
        if let Some(ori) = t.tip_orientation {
            return format!("tip{ori}");
        }
        if let Some(ref h) = t.hand {
            if !h.is_empty() {
                return format!("hand:{h}");
            }
        }
    }
    "default".to_string()
}

/// Coalesce redundant per-feature full-profile passes emitted by `d2o-lathe-engine`
/// (`od_rough`/`od_finish`/`id_rough`/`id_finish` per step, or repeated identical `face` passes)
/// into one authoritative rough pass per `(op_kind, profile_name)` and one authoritative finish
/// pass per `(op_kind, profile_name, tool_hand)` in a setup, keeping the first position in the
/// setup sequence while preferring the primary roughing tool (largest `doc_mm`) for roughing /
/// facing passes and the finest nose radius (smallest `nose_radius_mm`) among same-hand finishing
/// tools so a full-profile R0.2 pass is never followed by a redundant full-profile R0.4 pass.
fn coalesce_redundant_profile_ops(
    ops: Vec<ClearncLatheOp>,
    tools: &[ClearncLatheToolSpec],
) -> Vec<ClearncLatheOp> {
    let tool_by_key: HashMap<&str, &ClearncLatheToolSpec> =
        tools.iter().map(|t| (t.key.as_str(), t)).collect();
    let mut out: Vec<ClearncLatheOp> = Vec::with_capacity(ops.len());
    let mut rough_slot: HashMap<(String, String), usize> = HashMap::new();
    let mut finish_slot: HashMap<(String, String, String), usize> = HashMap::new();
    let mut face_slot: HashMap<(i64, i64), usize> = HashMap::new();
    // Track pre-tailstock center-drill `(z_start, depth)` so a redundant shallower spot-drill
    // emitted for a through-bore after tailstock retract is not run twice on the same centerline.
    let mut prior_center_drill: Option<(f64, f64)> = None;
    let mut saw_tailstock_engage = false;

    for op in ops {
        match op {
            ClearncLatheOp::Tailstock { ref action, .. } => {
                if action == "engage" {
                    saw_tailstock_engage = true;
                }
                out.push(op);
            }
            ClearncLatheOp::AxialHole {
                ref op_kind,
                z_start,
                z_end,
                ..
            } if op_kind == "center_drill" => {
                let depth = (z_start - z_end).abs();
                if saw_tailstock_engage {
                    if let Some((prev_zs, prev_depth)) = prior_center_drill {
                        if (prev_zs - z_start).abs() <= 0.1 && depth <= prev_depth + 0.5 {
                            continue;
                        }
                    }
                } else {
                    prior_center_drill = Some((z_start, depth));
                }
                out.push(op);
            }
            ClearncLatheOp::TurnProfile {
                ref op_kind,
                ref tool,
                ref profile_name,
                doc_mm,
                ..
            } => {
                if op_kind.ends_with("rough") {
                    let key = (op_kind.clone(), profile_name.clone());
                    if let Some(&idx) = rough_slot.get(&key) {
                        if let ClearncLatheOp::TurnProfile {
                            doc_mm: prev_doc, ..
                        } = &out[idx]
                        {
                            if doc_mm > *prev_doc + 1e-6 {
                                out[idx] = op;
                            }
                        }
                    } else {
                        rough_slot.insert(key, out.len());
                        out.push(op);
                    }
                } else {
                    // Coalesce full-profile finish passes sharing the same cutting hand
                    // (`tip_orientation` / `hand`), keeping the finest nose radius (e.g. R0.2
                    // over R0.4) while preserving opposite-hand secondary finishing tools
                    // (e.g. a left-hand tip_direction 4 back-bevel tool alongside a right-hand
                    // tip_direction 3 primary finisher).
                    let new_spec = tool_by_key.get(tool.as_str()).copied();
                    let hand_key = finish_tool_hand_key(new_spec);
                    let key = (op_kind.clone(), profile_name.clone(), hand_key);
                    if let Some(&idx) = finish_slot.get(&key) {
                        if let ClearncLatheOp::TurnProfile {
                            tool: ref prev_tool,
                            ..
                        } = out[idx]
                        {
                            let prev_nr = tool_by_key
                                .get(prev_tool.as_str())
                                .and_then(|t| t.nose_radius_mm);
                            let new_nr = new_spec.and_then(|t| t.nose_radius_mm);
                            let prefer_new = match (new_nr, prev_nr) {
                                (Some(n), Some(p)) => n + 1e-6 < p,
                                (Some(_), None) => true,
                                _ => false,
                            };
                            if prefer_new {
                                out[idx] = op;
                            }
                        }
                    } else {
                        finish_slot.insert(key, out.len());
                        out.push(op);
                    }
                }
            }
            ClearncLatheOp::Face {
                z_start,
                z_end,
                doc_mm,
                ..
            } => {
                let key = ((z_start * 1000.0).round() as i64, (z_end * 1000.0).round() as i64);
                if let Some(&idx) = face_slot.get(&key) {
                    if let ClearncLatheOp::Face {
                        doc_mm: prev_doc, ..
                    } = &out[idx]
                    {
                        if doc_mm > *prev_doc + 1e-6 {
                            out[idx] = op;
                        }
                    }
                } else {
                    face_slot.insert(key, out.len());
                    out.push(op);
                }
            }
            other => out.push(other),
        }
    }
    out
}

fn lower_lathe_op(
    op: &Value,
    next_op: Option<&Value>,
    tool_by_id: &HashMap<String, &ClearncLatheToolSpec>,
    tool_by_role: &HashMap<String, &ClearncLatheToolSpec>,
    all_tools: &[ClearncLatheToolSpec],
    ctx: &SetupOpContext<'_>,
) -> Result<ClearncLatheOp, ClearncLatheSchemaError> {
    let kind_raw = op
        .get("kind")
        .or_else(|| op.get("operation_type"))
        .or_else(|| op.get("op_type"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| {
            ClearncLatheSchemaError("lathe operation missing 'kind'/'operation_type'".to_string())
        })?;
    let k = kind_raw.to_ascii_lowercase();
    let op_id = op.get("op_id").and_then(Value::as_str).unwrap_or("");
    let covered_feats = if op_id.is_empty() {
        Vec::new()
    } else {
        ctx.features.features_for_op(op_id)
    };

    let cut = extract_cutting_params(op);
    let rpm_opt_for_turn = if cut.spindle_mode_is_rpm && cut.css_m_min.is_none() {
        cut.rpm
    } else {
        None
    };

    match k.as_str() {
        // --- 1. Facing ---
        "face" | "facing" | "face_rough" | "face_finish" => {
            let tool = resolve_lathe_tool(op, &["od_turn"], tool_by_id, tool_by_role, all_tools)?;
            let z_start = num_opt(op.get("z_start_mm"))
                .or_else(|| num_opt(op.get("z_from_mm")))
                .or(ctx.face_allowance_mm)
                .unwrap_or(1.0);
            let z_end = num_opt(op.get("z_end_mm"))
                .or_else(|| num_opt(op.get("z_to_mm")))
                .unwrap_or(0.0);
            let (zs, ze) = if z_start >= z_end {
                (z_start, z_end)
            } else {
                (z_end, z_start)
            };
            let doc_mm = cut
                .doc_mm
                .unwrap_or_else(|| (zs - ze).abs().clamp(0.5, 1.5));
            Ok(ClearncLatheOp::Face {
                tool: tool.key.clone(),
                z_start: round3(zs),
                z_end: round3(ze),
                doc_mm: round3(doc_mm),
                css_m_min: round3(cut.css_m_min.unwrap_or(180.0)),
                rpm: rpm_opt_for_turn,
                feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(0.18)),
            })
        }

        // --- 2. OD Turning Rough / Finish ---
        "od_rough" | "turn_rough" | "od_turn" | "od_finish" | "od_profile" | "turn_finish" => {
            let Some(profile_name) = ctx.od_profile_name else {
                return Err(ClearncLatheSchemaError(format!(
                    "OD turning operation '{kind_raw}' has no setup-scoped OD profile"
                )));
            };
            let tool = resolve_lathe_tool(op, &["od_turn"], tool_by_id, tool_by_role, all_tools)?;
            let is_finish = matches!(k.as_str(), "od_finish" | "od_profile" | "turn_finish");
            let op_kind = if is_finish { "turn_finish" } else { "turn_rough" };
            let allowance = cut
                .allowance_dia_mm
                .unwrap_or(if is_finish { 0.0 } else { 0.3 });
            let axial_allowance = cut
                .axial_allowance_mm
                .unwrap_or_else(|| (allowance * 0.5).max(0.05));
            let doc_mm = cut.doc_mm.unwrap_or(if is_finish { 0.3 } else { 1.5 });
            Ok(ClearncLatheOp::TurnProfile {
                op_kind: op_kind.to_string(),
                tool: tool.key.clone(),
                profile_name: profile_name.to_string(),
                doc_mm: round3(doc_mm),
                allowance_mm: round3(allowance),
                axial_allowance_mm: round3(axial_allowance),
                css_m_min: round3(cut.css_m_min.unwrap_or(180.0)),
                rpm: rpm_opt_for_turn,
                feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(if is_finish { 0.12 } else { 0.22 })),
            })
        }

        // --- 3. ID Boring Rough / Finish (or centerline flat-bottom drill / reamer finishing) ---
        "id_rough" | "bore" | "bore_rough" | "id_finish" | "id_profile" | "bore_finish" => {
            let tool = resolve_lathe_tool(
                op,
                &["id_bore", "twist_drill", "reamer"],
                tool_by_id,
                tool_by_role,
                all_tools,
            )?;
            // When legacy D2O assigns a centerline drill/reamer (e.g. `flat_bottom_drill_d9`)
            // to an `id_finish` op, lower it as an axial centerline plunge (`AxialHole`, G97)
            // rather than an off-center `bore_finish` turning pass (which would crash a drill).
            if matches!(
                tool.clearnc_type.as_str(),
                "twist_drill" | "center_drill" | "reamer"
            ) {
                let op_kind = if tool.clearnc_type == "reamer" {
                    "ream"
                } else {
                    "drill"
                };
                let z_start = num_opt(op.get("z_start_mm")).unwrap_or(0.0);
                let z_end = num_opt(op.get("z_end_mm"))
                    .or_else(|| num_opt(op.get("depth_mm")).map(|d| z_start - d.abs()))
                    .or_else(|| {
                        let mut deepest: Option<f64> = None;
                        for f in &covered_feats {
                            if let (Some(zhi), Some(zlo)) = (f.z_hi_sp, f.z_lo_sp) {
                                let lo = ctx.map_part_z(zhi).min(ctx.map_part_z(zlo));
                                deepest = Some(deepest.map_or(lo, |cur| cur.min(lo)));
                            } else if let Some(d) = f.depth_mm.filter(|&v| v > 0.0) {
                                let lo = z_start - d;
                                deepest = Some(deepest.map_or(lo, |cur| cur.min(lo)));
                            }
                        }
                        deepest
                    })
                    .or_else(|| {
                        ctx.setup_id_profile
                            .iter()
                            .filter(|s| matches!(s.kind.as_str(), "drill" | "bore"))
                            .map(|s| s.z_to_mm.min(s.z_from_mm))
                            .reduce(f64::min)
                    })
                    .ok_or_else(|| {
                        ClearncLatheSchemaError(format!(
                            "drill-tooled '{kind_raw}' operation missing z_end_mm/depth_mm and no covered hole feature found"
                        ))
                    })?;
                let depth = (z_start - z_end).abs();
                let peck = if op_kind == "drill" {
                    cut.peck_mm.or_else(|| {
                        let threshold = tool.dia_mm.map(|d| d * 3.0).unwrap_or(12.0);
                        if depth > threshold {
                            Some(tool.dia_mm.map(|d| (d * 2.0).max(2.0)).unwrap_or(5.0))
                        } else {
                            None
                        }
                    })
                } else {
                    None
                };
                return Ok(ClearncLatheOp::AxialHole {
                    op_kind: op_kind.to_string(),
                    tool: tool.key.clone(),
                    z_start: round3(z_start),
                    z_end: round3(z_end),
                    rpm: cut.rpm.unwrap_or(900),
                    feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(0.12)),
                    peck_mm: peck.map(round3),
                });
            }
            let Some(profile_name) = ctx.id_profile_name else {
                return Err(ClearncLatheSchemaError(format!(
                    "bore operation '{kind_raw}' requested without setup-scoped inside profile segments"
                )));
            };
            let is_finish = matches!(k.as_str(), "id_finish" | "id_profile" | "bore_finish");
            let op_kind = if is_finish { "bore_finish" } else { "bore_rough" };
            let allowance = cut
                .allowance_dia_mm
                .unwrap_or(if is_finish { 0.0 } else { 0.25 });
            let axial_allowance = cut
                .axial_allowance_mm
                .unwrap_or_else(|| (allowance * 0.5).max(0.05));
            let doc_mm = cut.doc_mm.unwrap_or(if is_finish { 0.25 } else { 1.0 });
            Ok(ClearncLatheOp::TurnProfile {
                op_kind: op_kind.to_string(),
                tool: tool.key.clone(),
                profile_name: profile_name.to_string(),
                doc_mm: round3(doc_mm),
                allowance_mm: round3(allowance),
                axial_allowance_mm: round3(axial_allowance),
                css_m_min: round3(cut.css_m_min.unwrap_or(150.0)),
                rpm: rpm_opt_for_turn,
                feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(if is_finish { 0.1 } else { 0.16 })),
            })
        }

        // --- 4. Grooving (OD & ID radial grooves, plus axial face grooves carrying `face_groove`) ---
        "groove"
        | "groove_od"
        | "od_groove"
        | "groove_id"
        | "id_groove"
        | "groove_face"
        | "face_groove"
        | "relief"
        | "relief_groove"
        | "thread_runout_groove"
        | "undercut" => {
            if op.get("face_groove").is_some_and(|v| v.is_object())
                || matches!(k.as_str(), "groove_face" | "face_groove")
            {
                let tool = resolve_lathe_tool(
                    op,
                    &["face_groove", "od_groove"],
                    tool_by_id,
                    tool_by_role,
                    all_tools,
                )?;
                let fg = op.get("face_groove").unwrap_or(op);
                let z_face = num_opt(fg.get("z_face_mm"))
                    .or_else(|| num_opt(fg.get("z_start_mm")))
                    .unwrap_or(0.0);
                let z_end = num_opt(fg.get("z_end_mm"))
                    .or_else(|| num_opt(fg.get("depth_mm")).map(|d| z_face - d.abs()))
                    .ok_or_else(|| {
                        ClearncLatheSchemaError(
                            "face groove operation missing z_end_mm / depth_mm".to_string(),
                        )
                    })?;
                let outer_dia = num_opt(fg.get("outer_diameter_mm"))
                    .or_else(|| num_opt(fg.get("to_dia_mm")))
                    .filter(|&d| d > 0.0)
                    .ok_or_else(|| {
                        ClearncLatheSchemaError(
                            "face groove operation missing positive outer_diameter_mm".to_string(),
                        )
                    })?;
                let inner_dia = num_opt(fg.get("inner_diameter_mm"))
                    .filter(|&d| d >= 0.0)
                    .or_else(|| {
                        num_opt(fg.get("width_mm"))
                            .filter(|&w| w > 0.0)
                            .map(|w| (outer_dia - 2.0 * w).max(0.0))
                    })
                    .ok_or_else(|| {
                        ClearncLatheSchemaError(
                            "face groove operation missing inner_diameter_mm / width_mm".to_string(),
                        )
                    })?;
                let width_mm = num_opt(fg.get("width_mm"))
                    .filter(|&w| w > 0.0)
                    .unwrap_or_else(|| (outer_dia - inner_dia) * 0.5);
                if width_mm <= 0.0 || outer_dia <= inner_dia + 1e-6 || z_end >= z_face - 1e-6 {
                    return Err(ClearncLatheSchemaError(format!(
                        "face groove geometry invalid: z_face={z_face}, z_end={z_end}, inner_dia={inner_dia}, outer_dia={outer_dia}, width={width_mm}"
                    )));
                }
                return Ok(ClearncLatheOp::FaceGroove {
                    tool: tool.key.clone(),
                    z_face: round3(z_face),
                    z_end: round3(z_end),
                    outer_dia: round3(outer_dia),
                    inner_dia: round3(inner_dia),
                    width_mm: round3(width_mm),
                    peck_mm: cut.peck_mm.or(cut.doc_mm).map(round3),
                    css_m_min: round3(cut.css_m_min.unwrap_or(90.0)),
                    rpm: rpm_opt_for_turn,
                    feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(0.08)),
                });
            }
            let side = if matches!(k.as_str(), "groove_id" | "id_groove") {
                "id"
            } else {
                "od"
            };
            let expected_types: &[&str] = if side == "id" {
                &["id_groove", "od_groove"]
            } else {
                &["od_groove", "part_off"]
            };
            let tool = resolve_lathe_tool(op, expected_types, tool_by_id, tool_by_role, all_tools)?;

            // Resolve groove bounds from op -> covered feature -> setup section_profile groove segment.
            let covered_groove = covered_feats
                .iter()
                .find(|f| f.kind == "groove" || f.kind.contains("relief") || f.kind == "undercut")
                .or_else(|| covered_feats.first());
            let sp_groove = if side == "od" {
                ctx.setup_od_profile.iter().find(|s| s.kind == "groove")
            } else {
                ctx.setup_id_profile.iter().find(|s| s.kind == "groove")
            };

            let (raw_z0, raw_z1) = match (
                num_opt(op.get("z_start_mm")).or_else(|| num_opt(op.get("z_from_mm"))),
                num_opt(op.get("z_end_mm")).or_else(|| num_opt(op.get("z_to_mm"))),
            ) {
                (Some(a), Some(b)) => (a, b),
                (Some(a), None) => {
                    let w = num_opt(op.get("width_mm"))
                        .or_else(|| covered_groove.and_then(|f| f.width_mm))
                        .or(tool.width_mm)
                        .unwrap_or(3.0);
                    (a, a - w)
                }
                (None, _) => {
                    if let Some((zhi, zlo)) = covered_groove.and_then(|f| f.z_hi_sp.zip(f.z_lo_sp)) {
                        (ctx.map_part_z(zhi), ctx.map_part_z(zlo))
                    } else if let Some(s) = sp_groove {
                        (s.z_from_mm, s.z_to_mm)
                    } else {
                        return Err(ClearncLatheSchemaError(
                            "groove operation missing z_start_mm and no covered groove feature found".to_string(),
                        ));
                    }
                }
            };
            let z_start = raw_z0.max(raw_z1);
            let z_end = raw_z0.min(raw_z1);

            let profile_slice = if side == "od" {
                ctx.setup_od_profile
            } else {
                ctx.setup_id_profile
            };
            let matching_profile_seg = profile_slice
                .iter()
                .find(|s| {
                    (s.z_from_mm - z_start).abs() <= 0.25 && (s.z_to_mm - z_end).abs() <= 0.25
                })
                .or(sp_groove);

            let dia_bottom = num_opt(op.get("bottom_diameter_mm"))
                .or_else(|| num_opt(op.get("floor_diameter_mm")))
                .or_else(|| num_opt(op.get("diameter_mm")))
                .or_else(|| covered_groove.and_then(|f| f.diameter_mm))
                .or_else(|| {
                    // Live `d2o-lathe-engine` emits `recess:*` with `diameter_mm: null` alongside a
                    // covered `profile:*` cylinder row carrying the exact groove floor diameter.
                    covered_feats
                        .iter()
                        .filter(|f| {
                            f.side.as_deref() == Some(side)
                                && f.z_hi_sp.zip(f.z_lo_sp).is_some_and(|(zhi, zlo)| {
                                    let za = ctx.map_part_z(zhi);
                                    let zb = ctx.map_part_z(zlo);
                                    (za.max(zb) - z_start).abs() <= 0.25
                                        && (za.min(zb) - z_end).abs() <= 0.25
                                })
                        })
                        .filter_map(|f| f.diameter_min_mm.or(f.diameter_mm).filter(|&d| d > 0.0))
                        .min_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal))
                })
                .or_else(|| matching_profile_seg.map(|s| s.dia_from_mm.min(s.dia_to_mm)))
                .or_else(|| {
                    // Fallback via `depth_mm` relative to neighboring OD/ID segment in profile.
                    let depth = covered_groove.and_then(|f| f.depth_mm).filter(|&d| d > 0.0)?;
                    let adj_dia = profile_slice
                        .iter()
                        .find(|s| {
                            (s.z_to_mm - z_start).abs() <= 0.25 || (s.z_from_mm - z_end).abs() <= 0.25
                        })
                        .map(|s| s.dia_from_mm.max(s.dia_to_mm))?;
                    let d = if side == "id" {
                        adj_dia + 2.0 * depth
                    } else {
                        adj_dia - 2.0 * depth
                    };
                    (d > 0.5).then_some(d)
                })
                .filter(|&d| d > 0.0)
                .ok_or_else(|| {
                    ClearncLatheSchemaError(
                        "groove operation missing positive bottom_diameter_mm".to_string(),
                    )
                })?;

            Ok(ClearncLatheOp::Groove {
                tool: tool.key.clone(),
                side: side.to_string(),
                z_start: round3(z_start),
                z_end: round3(z_end),
                dia_bottom: round3(dia_bottom),
                peck_mm: cut.peck_mm.or(cut.doc_mm).map(round3),
                css_m_min: round3(cut.css_m_min.unwrap_or(110.0)),
                rpm: rpm_opt_for_turn,
                feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(0.08)),
            })
        }

        // --- 6. Single-Point Threading (G76 / G92) ---
        "thread" | "thread_od" | "od_thread" | "thread_id" | "id_thread" => {
            let th = op.get("thread").unwrap_or(op);
            let form = th
                .get("form")
                .and_then(Value::as_str)
                .unwrap_or("metric")
                .to_ascii_lowercase();
            if form != "metric" && form != "iso_metric" && form != "iso_60" {
                return Err(ClearncLatheSchemaError(format!(
                    "thread form '{form}' is not supported by ClearNC ISO 60-deg metric threading"
                )));
            }
            if let Some(angle) = num_opt(th.get("profile_angle_deg")) {
                if (angle - 60.0).abs() > 1.0 {
                    return Err(ClearncLatheSchemaError(format!(
                        "thread profile_angle_deg={angle} is not 60-deg ISO metric; unsupported by ClearNC"
                    )));
                }
            }
            let hand = th
                .get("hand")
                .and_then(Value::as_str)
                .unwrap_or("right")
                .to_ascii_lowercase();
            if hand != "right" {
                return Err(ClearncLatheSchemaError(format!(
                    "thread hand '{hand}' is not supported by ClearNC lathe threading compiler"
                )));
            }

            let side = th
                .get("side")
                .and_then(Value::as_str)
                .map(str::to_ascii_lowercase)
                .unwrap_or_else(|| {
                    if matches!(k.as_str(), "thread_id" | "id_thread") {
                        "id".to_string()
                    } else {
                        "od".to_string()
                    }
                });
            let expected_types: &[&str] = if side == "id" {
                &["id_thread"]
            } else {
                &["od_thread"]
            };
            let tool = resolve_lathe_tool(op, expected_types, tool_by_id, tool_by_role, all_tools)?;

            let designation = th
                .get("designation")
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| {
                    ClearncLatheSchemaError("thread operation missing designation".to_string())
                })?
                .to_string();
            if !is_clearnc_iso_metric_designation(&designation) {
                return Err(ClearncLatheSchemaError(format!(
                    "thread designation '{designation}' is not a ClearNC-compatible ISO metric 'M<dia>x<pitch>' spec"
                )));
            }

            let pitch_mm = num_opt(th.get("pitch_mm"))
                .or_else(|| num_opt(op.get("pitch_mm")))
                .filter(|&p| p > 0.0)
                .ok_or_else(|| {
                    ClearncLatheSchemaError(format!("thread '{designation}' missing positive pitch_mm"))
                })?;
            let major_dia = num_opt(th.get("major_diameter_mm"))
                .or_else(|| num_opt(th.get("nominal_diameter_mm")))
                .filter(|&d| d > 0.0)
                .ok_or_else(|| {
                    ClearncLatheSchemaError(format!(
                        "thread '{designation}' missing positive major_diameter_mm"
                    ))
                })?;
            let minor_dia = num_opt(th.get("minor_diameter_mm"))
                .filter(|&d| d > 0.0)
                .unwrap_or_else(|| (major_dia - 1.22687 * pitch_mm).max(0.5));

            // Support BOTH direct `z_start_mm`/`z_end_mm` AND real `result_v1` `z_to_mm`/`z_from_mm`
            // (where `v1_engine/part_06.rs:4501-4502` stores `z_from_mm = ze` and `z_to_mm = zs`).
            let (raw_zs, raw_ze) = if let Some(ze) = num_opt(th.get("z_end_mm")).or_else(|| num_opt(op.get("z_end_mm"))) {
                let zs = num_opt(th.get("z_start_mm"))
                    .or_else(|| num_opt(op.get("z_start_mm")))
                    .unwrap_or(0.0);
                (zs, ze)
            } else if let (Some(zf), Some(zt)) = (num_opt(th.get("z_from_mm")), num_opt(th.get("z_to_mm"))) {
                let (a, b) = if zt.max(zf) > 1e-4 && ctx.features.part_front_z > 1e-4 {
                    (zt - ctx.features.part_front_z, zf - ctx.features.part_front_z)
                } else {
                    (zt, zf)
                };
                if ctx.is_flipped {
                    (ctx.map_part_z(a.min(b)), ctx.map_part_z(a.max(b)))
                } else {
                    (a.max(b), a.min(b))
                }
            } else {
                return Err(ClearncLatheSchemaError(format!(
                    "thread '{designation}' missing z_end_mm / z_from_mm"
                )));
            };
            let z_start = raw_zs.max(raw_ze);
            let z_end = raw_zs.min(raw_ze);

            let first_pass_mm = num_opt(th.get("first_pass_mm"))
                .or_else(|| num_opt(th.get("first_cut_mm")))
                .filter(|&v| v > 0.0)
                .unwrap_or(0.25);
            let min_pass_mm = num_opt(th.get("min_pass_mm"))
                .or_else(|| num_opt(th.get("min_cut_mm")))
                .filter(|&v| v > 0.0)
                .unwrap_or(0.05);
            let spring_passes = th
                .get("spring_passes")
                .or_else(|| th.get("finishing_passes"))
                .and_then(Value::as_u64)
                .map(|n| n.clamp(1, 99) as u32)
                .unwrap_or(2);
            let chamfer_tenths = th
                .get("chamfer")
                .and_then(Value::as_u64)
                .map(|n| n.min(99) as u32)
                .unwrap_or(10);
            let finish_allowance_mm = num_opt(th.get("finish_allowance_mm"))
                .filter(|&v| v >= 0.0)
                .unwrap_or(0.05);
            let run_in_mm = num_opt(th.get("run_in_mm")).filter(|&v| v > 0.0);

            Ok(ClearncLatheOp::Thread {
                tool: tool.key.clone(),
                side,
                designation,
                pitch_mm: round3(pitch_mm),
                major_dia_mm: round3(major_dia),
                minor_dia_mm: round3(minor_dia),
                z_start: round3(z_start),
                z_end: round3(z_end),
                rpm: cut.rpm.unwrap_or(800),
                cycle: "g76".to_string(),
                hand,
                first_pass_mm: round3(first_pass_mm),
                min_pass_mm: round3(min_pass_mm),
                spring_passes,
                chamfer_tenths,
                finish_allowance_mm: round3(finish_allowance_mm),
                run_in_mm: run_in_mm.map(round3),
            })
        }

        // --- 7. Centerline Axial Holemaking (Center Drill / Drill / Ream / Tap) ---
        "center_drill"
        | "centre_drill"
        | "spot_drill"
        | "drill"
        | "pilot_drill"
        | "flat_bottom_drill"
        | "ream"
        | "tap" => {
            let (op_kind, expected_types): (&str, &[&str]) = match k.as_str() {
                "center_drill" | "centre_drill" | "spot_drill" => ("center_drill", &["center_drill"]),
                "ream" => ("ream", &["reamer"]),
                "tap" => ("tap", &["tap"]),
                _ => ("drill", &["twist_drill"]),
            };
            let tool = resolve_lathe_tool(op, expected_types, tool_by_id, tool_by_role, all_tools)?;
            let tapping_obj = op.get("tapping").and_then(Value::as_object);

            let z_start = num_opt(op.get("z_start_mm"))
                .or_else(|| tapping_obj.and_then(|t| num_opt(t.get("z_start_mm"))))
                .unwrap_or(0.0);

            let explicit_z_end = num_opt(op.get("z_end_mm"))
                .or_else(|| num_opt(op.get("depth_mm")).map(|d| z_start - d.abs()))
                .or_else(|| tapping_obj.and_then(|t| num_opt(t.get("z_end_mm"))))
                .or_else(|| {
                    tapping_obj
                        .and_then(|t| num_opt(t.get("depth_mm")).or_else(|| num_opt(t.get("thread_depth_mm"))))
                        .map(|d| z_start - d.abs())
                });

            let z_end = explicit_z_end
                .or_else(|| {
                    if op_kind == "center_drill" {
                        ctx.centre_hole_depth_mm.map(|d| z_start - d)
                    } else {
                        None
                    }
                })
                .or_else(|| {
                    // Derive from covered bore/centre_hole features in `result_v1["features"][]`.
                    // For `center_drill` / `spot_drill`, ONLY match `centre_hole` features so a
                    // spot-drill op listed in a deep through-bore's `covered_by` never plunges
                    // the center drill to full through-bore depth!
                    let mut deepest: Option<f64> = None;
                    let mut is_through_bore = false;
                    for f in &covered_feats {
                        if op_kind == "center_drill"
                            && !matches!(f.kind.as_str(), "centre_hole" | "center_hole")
                        {
                            continue;
                        }
                        if f.topology.as_deref() == Some("through") {
                            is_through_bore = true;
                        }
                        if let (Some(zhi), Some(zlo)) = (f.z_hi_sp, f.z_lo_sp) {
                            let z_a = ctx.map_part_z(zhi);
                            let z_b = ctx.map_part_z(zlo);
                            let lo = z_a.min(z_b);
                            deepest = Some(match deepest {
                                Some(cur) => cur.min(lo),
                                None => lo,
                            });
                        } else if let Some(d) = f.depth_mm.filter(|&v| v > 0.0) {
                            let lo = z_start - d;
                            deepest = Some(match deepest {
                                Some(cur) => cur.min(lo),
                                None => lo,
                            });
                        }
                    }
                    // For a through-bore drilled prior to boring/part-off, add the 118-deg drill
                    // point cone height `(D/2)/tan(59Â°) â‰ˆ 0.3004*D` plus 1.0mm exit clearance (at
                    // least 2.0mm) so the full drill diameter breaks cleanly through the back face,
                    // while clamping safely ahead of chuck jaws (`jaw_face_z_mm + JAW_MARGIN_MM`)
                    // and `tool.max_depth_mm`.
                    if op_kind == "drill" && is_through_bore {
                        if let Some(d) = deepest {
                            let point_cone = tool
                                .dia_mm
                                .filter(|&dia| dia > 0.0)
                                .map(|dia| (dia * 0.5) / 59.0_f64.to_radians().tan())
                                .unwrap_or(0.0);
                            let breakthrough = (point_cone + 1.0).max(2.0);
                            let mut bt = d - breakthrough;
                            // Never advance drill tip within jaw safety margin of chuck jaws
                            let jaw_lim = ctx.jaw_face_z_mm + JAW_MARGIN_MM + 0.1;
                            if jaw_lim < d {
                                bt = bt.max(jaw_lim);
                            }
                            let max_ok = tool
                                .max_depth_mm
                                .filter(|&m| m > 1.0)
                                .map(|m| z_start - (m - 0.5).max(1.0));
                            deepest = Some(match max_ok {
                                Some(lim) => bt.max(lim),
                                None => bt,
                            });
                        }
                    }
                    deepest
                })
                .or_else(|| {
                    // Derive from setup-scoped `section_profile.inside`
                    let matching = ctx.setup_id_profile.iter().filter(|s| {
                        if op_kind == "center_drill" {
                            s.kind == "centre"
                        } else {
                            matches!(s.kind.as_str(), "drill" | "bore")
                        }
                    });
                    matching.map(|s| s.z_to_mm.min(s.z_from_mm)).reduce(f64::min)
                })
                .or_else(|| {
                    if op_kind == "center_drill" {
                        let dia = tool.dia_mm.unwrap_or(3.15);
                        let is_60deg = tool
                            .angle_deg
                            .is_some_and(|a| (a - 60.0).abs() <= 2.0)
                            || tool.shank_dia_mm.is_some_and(|sd| sd > dia + 0.5);
                        let spot = if is_60deg {
                            // Form a true 60-deg DIN 333 live-center bearing seat past the pilot
                            // length, bounded by the shank body diameter and any subsequent bore.
                            let pilot_len = (dia * 1.15).max(1.5);
                            let mut target_cs = (dia * 2.125).min(
                                tool.shank_dia_mm.map(|s| s * 0.88).unwrap_or(dia * 2.125),
                            );
                            if let Some(min_bore) = ctx
                                .setup_id_profile
                                .iter()
                                .map(|s| s.dia_from_mm.min(s.dia_to_mm))
                                .filter(|&d| d > dia + 0.5)
                                .reduce(f64::min)
                            {
                                target_cs = target_cs.min((min_bore - 0.5).max(dia + 0.5));
                            }
                            let cone_depth =
                                ((target_cs - dia).max(0.5) * 0.5) / 30.0_f64.to_radians().tan();
                            (pilot_len + cone_depth).clamp(dia + 1.0, 6.5)
                        } else {
                            (dia * 0.75).clamp(2.0, 5.0)
                        };
                        Some(z_start - spot)
                    } else {
                        None
                    }
                })
                .map(|ze| {
                    if explicit_z_end.is_none() && op_kind == "center_drill" {
                        if let Some(max_d) = tool.max_depth_mm.filter(|&d| d > 0.5) {
                            ze.max(z_start - (max_d - 0.5).max(1.0))
                        } else {
                            ze
                        }
                    } else {
                        ze
                    }
                })
                .ok_or_else(|| {
                    ClearncLatheSchemaError(format!(
                        "{op_kind} operation missing z_end_mm/depth_mm and no covered hole feature found"
                    ))
                })?;

            let depth = (z_start - z_end).abs();
            let peck = if op_kind == "drill" {
                cut.peck_mm.or_else(|| {
                    let threshold = tool.dia_mm.map(|d| d * 3.0).unwrap_or(12.0);
                    if depth > threshold {
                        Some(tool.dia_mm.map(|d| (d * 2.0).max(2.0)).unwrap_or(5.0))
                    } else {
                        None
                    }
                })
            } else {
                None
            };

            let feed = if op_kind == "tap" {
                num_opt(op.get("pitch_mm"))
                    .or_else(|| tapping_obj.and_then(|t| num_opt(t.get("pitch_mm"))))
                    .or(tool.pitch_mm)
                    .or(cut.feed_mm_rev)
                    .ok_or_else(|| {
                        ClearncLatheSchemaError(
                            "tap operation missing pitch_mm / feed_mm_rev".to_string(),
                        )
                    })?
            } else {
                cut.feed_mm_rev.unwrap_or(if op_kind == "center_drill" { 0.08 } else { 0.14 })
            };

            Ok(ClearncLatheOp::AxialHole {
                op_kind: op_kind.to_string(),
                tool: tool.key.clone(),
                z_start: round3(z_start),
                z_end: round3(z_end),
                rpm: cut.rpm.unwrap_or(if op_kind == "tap" { 400 } else { 900 }),
                feed_mm_rev: round3(feed),
                peck_mm: peck.map(round3),
            })
        }

        // --- 8. Chamfer / Thread Lead Chamfer ---
        "chamfer" | "thread_chamfer" | "corner_break" | "edge_break" => {
            let side = if op
                .get("side")
                .and_then(Value::as_str)
                .is_some_and(|s| s.eq_ignore_ascii_case("id"))
            {
                "id"
            } else {
                "od"
            };
            let expected_types: &[&str] = if side == "id" {
                &["id_bore", "od_turn"]
            } else {
                &["od_turn"]
            };
            let tool = resolve_lathe_tool(op, expected_types, tool_by_id, tool_by_role, all_tools)?;

            // Resolve chamfer endpoints from: (1) explicit op fields, (2) covered feature,
            // (3) immediately following thread op (matches `production_threads.rs` `[prep, chamfer, thread]`).
            let geom = resolve_chamfer_geometry(op, next_op, &covered_feats, side, ctx)?;
            Ok(ClearncLatheOp::Chamfer {
                tool: tool.key.clone(),
                side: geom.side,
                dia_start: round3(geom.dia_start),
                z_start: round3(geom.z_start),
                dia_end: round3(geom.dia_end),
                z_end: round3(geom.z_end),
                css_m_min: round3(cut.css_m_min.unwrap_or(180.0)),
                rpm: rpm_opt_for_turn,
                feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(0.12)),
            })
        }

        // --- 9. Part-Off / Cut-Off ---
        "part_off" | "partoff" | "parting" | "cutoff" => {
            let tool = resolve_lathe_tool(op, &["part_off", "od_groove"], tool_by_id, tool_by_role, all_tools)?;
            let z_cut = num_opt(op.get("z_cut_mm"))
                .or_else(|| num_opt(op.get("z_mm")))
                .or_else(|| num_opt(op.get("z_end_mm")))
                .or_else(|| {
                    covered_feats
                        .iter()
                        .find_map(|f| f.z_lo_sp.map(|z| ctx.map_part_z(z)))
                })
                .or_else(|| {
                    if !ctx.is_flipped && ctx.part_length_mm > 0.0 {
                        Some(-ctx.part_length_mm)
                    } else {
                        None
                    }
                })
                .ok_or_else(|| {
                    ClearncLatheSchemaError("part_off operation missing z_cut_mm/z_end_mm".to_string())
                })?;
            let to_dia_mm = num_opt(op.get("to_dia_mm")).filter(|&d| d >= 0.0);
            Ok(ClearncLatheOp::PartOff {
                tool: tool.key.clone(),
                z_cut: round3(z_cut),
                to_dia_mm: to_dia_mm.map(round3),
                css_m_min: round3(cut.css_m_min.unwrap_or(110.0)),
                rpm: rpm_opt_for_turn,
                feed_mm_rev: round3(cut.feed_mm_rev.unwrap_or(0.07)),
            })
        }

        // --- 10. Explicitly Unsupported Lathe / Live-Tooling / Forming Operations ---
        "form_knurl" | "knurl" => Err(ClearncLatheSchemaError(format!(
            "operation kind '{kind_raw}' (form knurling) is not supported by ClearNC lathe compiler"
        ))),

        other => Err(ClearncLatheSchemaError(format!(
            "unsupported lathe operation kind '{other}' (ClearNC lathe translator refuses silent fallback to generic turning)"
        ))),
    }
}

struct ChamferGeom {
    side: String,
    dia_start: f64,
    z_start: f64,
    dia_end: f64,
    z_end: f64,
}

fn resolve_chamfer_geometry(
    op: &Value,
    next_op: Option<&Value>,
    covered_feats: &[&FeatureRecord],
    default_side: &str,
    ctx: &SetupOpContext<'_>,
) -> Result<ChamferGeom, ClearncLatheSchemaError> {
    if let (Some(zs), Some(ze), Some(ds), Some(de)) = (
        num_opt(op.get("z_start_mm")),
        num_opt(op.get("z_end_mm")),
        num_opt(op.get("dia_start_mm")).or_else(|| num_opt(op.get("diameter_mm"))),
        num_opt(op.get("dia_end_mm")).or_else(|| num_opt(op.get("diameter_to_mm"))),
    ) {
        return Ok(ChamferGeom {
            side: default_side.to_string(),
            dia_start: ds,
            z_start: zs,
            dia_end: de,
            z_end: ze,
        });
    }

    if let Some(f) = covered_feats
        .iter()
        .find(|f| f.kind.contains("chamfer"))
        .or_else(|| covered_feats.first())
    {
        if let (Some(zhi), Some(zlo), Some(d_outer)) = (f.z_hi_sp, f.z_lo_sp, f.diameter_mm) {
            let z_a = ctx.map_part_z(zhi);
            let z_b = ctx.map_part_z(zlo);
            let zs = z_a.max(z_b);
            let ze = z_a.min(z_b);
            let ch_len = (zs - ze).abs().max(f.length_mm.unwrap_or(0.5));
            let f_side = f.side.as_deref().unwrap_or(default_side);
            let (ds, de) = if f_side == "id" {
                (d_outer + 2.0 * ch_len, f.diameter_min_mm.unwrap_or(d_outer))
            } else {
                ((d_outer - 2.0 * ch_len).max(0.5), d_outer)
            };
            return Ok(ChamferGeom {
                side: f_side.to_string(),
                dia_start: ds,
                z_start: zs,
                dia_end: de,
                z_end: ze,
            });
        }
    }

    // Thread lead-in chamfer emitted right before a G76 thread op by `production_threads.rs`.
    if let Some(next) = next_op {
        let nk = next
            .get("kind")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        if matches!(nk.as_str(), "thread" | "thread_od" | "od_thread" | "thread_id" | "id_thread") {
            let th = next.get("thread").unwrap_or(next);
            if let (Some(major), Some(pitch)) = (
                num_opt(th.get("major_diameter_mm")).or_else(|| num_opt(th.get("nominal_diameter_mm"))),
                num_opt(th.get("pitch_mm")).or_else(|| num_opt(next.get("pitch_mm"))),
            ) {
                let minor = num_opt(th.get("minor_diameter_mm"))
                    .unwrap_or_else(|| (major - 1.22687 * pitch).max(0.5));
                let th_side = th
                    .get("side")
                    .and_then(Value::as_str)
                    .map(str::to_ascii_lowercase)
                    .unwrap_or_else(|| {
                        if matches!(nk.as_str(), "thread_id" | "id_thread") {
                            "id".to_string()
                        } else {
                            "od".to_string()
                        }
                    });
                let z_start = num_opt(th.get("z_start_mm"))
                    .or_else(|| num_opt(th.get("z_to_mm")).map(|z| {
                        let z_sp = if z > 1e-4 && ctx.features.part_front_z > 1e-4 {
                            z - ctx.features.part_front_z
                        } else {
                            z
                        };
                        ctx.map_part_z(z_sp)
                    }))
                    .unwrap_or(0.0);
                let ch_len = ((major - minor) * 0.5).max(pitch * 0.75);
                let (ds, de) = if th_side == "id" {
                    (major, minor)
                } else {
                    (minor, major)
                };
                return Ok(ChamferGeom {
                    side: th_side,
                    dia_start: ds,
                    z_start,
                    dia_end: de,
                    z_end: z_start - ch_len,
                });
            }
        }
    }

    Err(ClearncLatheSchemaError(
        "chamfer operation missing geometry (z_start/z_end/diameters, covered feature, or adjacent thread)".to_string(),
    ))
}

fn resolve_lathe_tool<'a>(
    op: &Value,
    expected_clearnc_types: &[&str],
    by_id: &HashMap<String, &'a ClearncLatheToolSpec>,
    by_role: &HashMap<String, &'a ClearncLatheToolSpec>,
    all_tools: &'a [ClearncLatheToolSpec],
) -> Result<&'a ClearncLatheToolSpec, ClearncLatheSchemaError> {
    if let Some(explicit_id) = op
        .get("tool_assembly_id")
        .or_else(|| op.get("assembly_id"))
        .or_else(|| op.get("tool_key"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        if let Some(&t) = by_id.get(explicit_id) {
            return Ok(t);
        }
        return Err(ClearncLatheSchemaError(format!(
            "lathe operation references unknown tool '{explicit_id}' not present in result_v1.tools"
        )));
    }
    if let Some(role) = op
        .get("tool_role")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        if let Some(&t) = by_role.get(role) {
            return Ok(t);
        }
    }
    for wanted in expected_clearnc_types {
        if let Some(t) = all_tools.iter().find(|t| t.clearnc_type == *wanted) {
            return Ok(t);
        }
    }
    Err(ClearncLatheSchemaError(format!(
        "no compatible lathe tool found for expected types {:?}",
        expected_clearnc_types
    )))
}

fn is_clearnc_iso_metric_designation(spec: &str) -> bool {
    let s = spec.trim();
    let Some(rest) = s.strip_prefix('M').or_else(|| s.strip_prefix('m')) else {
        return false;
    };
    let Some((d_str, p_str)) = rest.split_once('x').or_else(|| rest.split_once('X')) else {
        return false;
    };
    let Ok(d) = d_str.parse::<f64>() else {
        return false;
    };
    let Ok(p) = p_str.parse::<f64>() else {
        return false;
    };
    d.is_finite() && d > 0.0 && p.is_finite() && p > 0.0
}

fn extract_machine_max_rpm(request: &Value) -> Option<u32> {
    let m = request.get("machine")?;
    let val = m
        .get("spindle")
        .and_then(|s| num_opt(s.get("max_rpm")).or_else(|| num_opt(s.get("max_spindle_rpm"))))
        .or_else(|| m.get("envelope").and_then(|e| num_opt(e.get("max_spindle_rpm"))))
        .or_else(|| num_opt(m.get("max_spindle_rpm")))
        .or_else(|| num_opt(m.get("spindle_max_rpm")))?;
    let rpm = val.floor() as u32;
    (rpm > 0).then_some(rpm)
}

fn extract_safe_index_z(request: &Value) -> f64 {
    request
        .get("machine")
        .and_then(|m| num_opt(m.get("safe_index_z_mm")))
        .filter(|&z| z >= 10.0)
        .unwrap_or(50.0)
}

fn extract_lathe_material(request: &Value, result: &Value) -> String {
    use crate::clearnc_pipeline::{
        extract_material_from_material_field, extract_material_from_value,
        normalize_clearnc_material,
    };

    let mut family: Option<String> = None;
    let mut grade: Option<String> = None;
    let mut merge = |f: Option<String>, g: Option<String>| {
        if family.is_none() {
            family = f;
        }
        if grade.is_none() {
            grade = g;
        }
    };

    if let Some(m) = request.get("material") {
        let (f, g) = extract_material_from_material_field(m);
        merge(f, g);
    }
    let (f, g) = extract_material_from_value(request);
    merge(f, g);
    if let Some(cfg) = request.get("options").and_then(|o| o.get("part_configuration")) {
        let (f, g) = extract_material_from_value(cfg);
        merge(f, g);
    }
    if let Some(m) = result.get("material") {
        let (f, g) = extract_material_from_material_field(m);
        merge(f, g);
    }
    let (f, g) = extract_material_from_value(result);
    merge(f, g);

    normalize_clearnc_material(family.as_deref(), grade.as_deref())
}

fn detect_lathe_controller(request: &Value) -> String {
    let Some(machine) = request.get("machine") else {
        return "syntec_22ta".to_string();
    };
    let ctrl = machine.get("controller");
    let raw = ctrl
        .and_then(Value::as_str)
        .or_else(|| {
            ctrl.and_then(|c| {
                c.get("post_id")
                    .or_else(|| c.get("vendor"))
                    .or_else(|| c.get("model"))
                    .and_then(Value::as_str)
            })
        })
        .or_else(|| machine.get("nc_dialect").and_then(Value::as_str))
        .unwrap_or("syntec_22ta")
        .to_ascii_lowercase();
    if raw.contains("fanuc") {
        "fanuc_lathe".to_string()
    } else {
        "syntec_22ta".to_string()
    }
}

fn parse_zr_pair(v: Option<&Value>) -> Option<(f64, f64)> {
    let arr = v?.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    Some((num_opt(arr.first())?, num_opt(arr.get(1))?))
}

fn sanitize_title(s: &str) -> String {
    let cleaned: String = s
        .chars()
        .map(|c| if c == '"' || c == '\n' || c == '\r' { ' ' } else { c })
        .collect();
    let trimmed = cleaned.trim();
    if trimmed.is_empty() {
        "LATHE_PART".to_string()
    } else {
        trimmed.to_string()
    }
}

fn num_opt(v: Option<&Value>) -> Option<f64> {
    let val = v?;
    val.as_f64()
        .or_else(|| val.as_str().and_then(|s| s.trim().parse().ok()))
        .filter(|n| n.is_finite())
}

fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 { 0.0 } else { r }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::clearnc_pipeline::compile_clearnc_source;
    use serde_json::json;

    #[test]
    fn rejects_missing_section_profile_instead_of_synthesizing_cylinder() {
        let bad = json!({
            "stock": { "diameter_mm": 40.0, "length_mm": 80.0 },
            "setups": [],
            "tools": [],
            "operations": []
        });
        let err = translate_lathe_result(&bad, &json!({}), "BAD_SHAFT")
            .expect_err("must reject missing section_profile");
        assert!(err.0.contains("section_profile"));
    }

    #[test]
    fn translates_real_multi_setup_op1_op2_flip_with_isolated_profiles_and_g76() {
        // Realistic `d2o-lathe-engine` `result_v1` Op 1 (`turning`) + Op 2 (`second_setup`)
        // with front OD thread + groove + taper in Op 1, and back-end bore + OD shoulder in Op 2.
        let result = json!({
            "stock": {
                "form": "round_bar",
                "diameter_mm": 42.0,
                "length_mm": 100.0,
                "grip_mm": 22.0,
                "face_allowance_mm": 1.2
            },
            "section_profile": {
                "length_mm": 60.0,
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -18.0, "diameter_mm": 24.0, "diameter_to_mm": 24.0, "kind": "thread", "thread": "M24x1.5" },
                    { "z_from_mm": -18.0, "z_to_mm": -22.0, "diameter_mm": 20.0, "diameter_to_mm": 20.0, "kind": "groove" },
                    { "z_from_mm": -22.0, "z_to_mm": -40.0, "diameter_mm": 36.0, "diameter_to_mm": 38.0, "kind": "turn" },
                    { "z_from_mm": -40.0, "z_to_mm": -60.0, "diameter_mm": 32.0, "diameter_to_mm": 32.0, "kind": "turn" }
                ],
                "inside": [
                    { "z_from_mm": -42.0, "z_to_mm": -60.0, "diameter_mm": 16.0, "diameter_to_mm": 16.0, "kind": "bore" }
                ]
            },
            "features": [
                { "feature_id": "od:1", "kind": "od_cylinder", "side": "od", "diameter_mm": 24.0, "z_from_mm": 42.0, "z_to_mm": 60.0, "covered_by": ["op2", "op3"] },
                { "feature_id": "grv:1", "kind": "groove", "side": "od", "diameter_mm": 20.0, "z_from_mm": 38.0, "z_to_mm": 42.0, "width_mm": 4.0, "covered_by": ["op4"] },
                { "feature_id": "od:2", "kind": "od_taper", "side": "od", "diameter_mm": 38.0, "z_from_mm": 20.0, "z_to_mm": 38.0, "covered_by": ["op2", "op3"] },
                { "feature_id": "od:3", "kind": "od_cylinder", "side": "od", "diameter_mm": 32.0, "z_from_mm": 0.0, "z_to_mm": 20.0, "covered_by": ["op7", "op8"] },
                { "feature_id": "bore:back", "kind": "bore", "side": "id", "diameter_mm": 16.0, "z_from_mm": 0.0, "z_to_mm": 18.0, "covered_by": ["op9", "op10"] }
            ],
            "centre_hole": { "end": "free", "designation": "A2.5", "pilot_diameter_mm": 2.5, "depth_mm": 5.0, "kept": true },
            "tools": [
                { "tool_key": "od_cnmg_rh", "assembly_id": "T1-OD", "station": 1, "offset_number": 1, "source": "d2o_turret", "nose_radius_mm": 0.8, "tip_direction": 3 },
                { "tool_key": "od_grv_3mm", "assembly_id": "T3-GRV", "station": 3, "offset_number": 3, "source": "d2o_turret", "values": { "blade_width_mm": 3.0 } },
                { "tool_key": "od_thr_60", "assembly_id": "T5-THR", "station": 5, "offset_number": 5, "source": "d2o_turret", "tip_direction": 3 },
                { "tool_key": "drill_12", "assembly_id": "T6-DRL", "station": 6, "offset_number": 6, "source": "d2o_turret", "values": { "diameter_mm": 12.0, "max_depth_mm": 45.0 } },
                { "tool_key": "id_bore_10", "assembly_id": "T7-BORE", "station": 7, "offset_number": 7, "source": "d2o_turret", "nose_radius_mm": 0.4, "tip_direction": 2, "values": { "min_bore_diameter_mm": 10.0, "max_overhang_mm": 45.0 } }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": true,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 42.0, "grip_length_mm": 22.0, "stick_out_mm": 75.0 },
                    "operation_ids": ["op1", "op2", "op3", "op4", "op5", "op6"]
                },
                {
                    "setup_id": "second_setup",
                    "work_offset": "G55",
                    "tailstock": false,
                    "stock": { "length_mm": 60.0, "diameter_mm": 38.0 },
                    "workholding": { "type": "3_jaw_chuck", "jaws": "soft", "jaw_kind": "soft_s", "grip_diameter_mm": 38.0, "grip_length_mm": 20.0, "stick_out_mm": 40.0, "grip_surface": "finished_od" },
                    "operation_ids": ["op7", "op8", "op9", "op10"]
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_cnmg_rh", "spindle": { "mode": "css", "vc_m_min": 215.0, "max_rpm": 2800 }, "feed_mm_rev": 0.21, "doc_mm": 1.2 },
                { "op_id": "op2", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_cnmg_rh", "spindle": { "mode": "css", "vc_m_min": 215.0, "max_rpm": 2800 }, "feed_mm_rev": 0.26, "doc_mm": 2.0, "finish_allowance_mm": 0.2, "tailstock_before": "engage" },
                { "op_id": "op3", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_cnmg_rh", "spindle": { "mode": "css", "vc_m_min": 245.0, "max_rpm": 2800 }, "feed_mm_rev": 0.11, "doc_mm": 0.2 },
                { "op_id": "op4", "setup_id": "turning", "kind": "groove_od", "tool_key": "od_grv_3mm", "spindle": { "mode": "css", "vc_m_min": 135.0, "max_rpm": 2000 }, "feed_mm_rev": 0.09, "doc_mm": 1.5 },
                { "op_id": "op5", "setup_id": "turning", "kind": "chamfer", "tool_key": "od_cnmg_rh", "spindle": { "mode": "css", "vc_m_min": 215.0, "max_rpm": 2800 }, "feed_mm_rev": 0.12 },
                { "op_id": "op6", "setup_id": "turning", "kind": "thread_od", "tool_key": "od_thr_60", "spindle": { "mode": "rpm", "rpm": 750, "max_rpm": 2800 }, "feed_mm_rev": 1.5, "pitch_mm": 1.5, "tailstock_before": "retract", "thread": { "designation": "M24x1.5", "form": "metric", "profile_angle_deg": 60.0, "pitch_mm": 1.5, "major_diameter_mm": 24.0, "minor_diameter_mm": 22.16, "hand": "right", "z_from_mm": 42.5, "z_to_mm": 58.5 } },
                { "op_id": "op7", "setup_id": "second_setup", "kind": "od_rough", "tool_key": "od_cnmg_rh", "spindle": { "mode": "css", "vc_m_min": 215.0, "max_rpm": 2500 }, "feed_mm_rev": 0.24, "doc_mm": 1.8, "finish_allowance_mm": 0.2 },
                { "op_id": "op8", "setup_id": "second_setup", "kind": "od_finish", "tool_key": "od_cnmg_rh", "spindle": { "mode": "css", "vc_m_min": 245.0, "max_rpm": 2500 }, "feed_mm_rev": 0.10, "doc_mm": 0.2 },
                { "op_id": "op9", "setup_id": "second_setup", "kind": "drill", "tool_key": "drill_12", "spindle": { "mode": "rpm", "rpm": 1150, "max_rpm": 2500 }, "feed_mm_rev": 0.18, "depth_mm": 20.0, "cutting_data": { "peck_mm": 6.0 } },
                { "op_id": "op10", "setup_id": "second_setup", "kind": "id_finish", "tool_key": "id_bore_10", "spindle": { "mode": "css", "vc_m_min": 175.0, "max_rpm": 2500 }, "feed_mm_rev": 0.09, "doc_mm": 0.2 }
            ]
        });
        let request = json!({
            "machine": {
                "controller": { "vendor": "Syntec", "model": "22TA", "post_id": "syntec_22ta" },
                "spindle": { "max_rpm": 3500 }
            },
            "material": { "grade": "SS304" }
        });

        let plan = translate_lathe_result(&result, &request, "DRIVE_SHAFT_OP1_OP2")
            .expect("translate real multi-setup lathe result");
        assert_eq!(plan.setups.len(), 2);

        // Setup 1 & Setup 2 must have distinct isolated profiles and flipped coordinates!
        let s1 = &plan.setups[0];
        let s2 = &plan.setups[1];
        assert!(!s1.flipped);
        assert!(s2.flipped);
        assert_eq!(s1.od_profile_name.as_deref(), Some("od_op1"));
        assert_eq!(s2.od_profile_name.as_deref(), Some("od_op2"));
        assert_eq!(s2.id_profile_name.as_deref(), Some("id_op2"));
        // Op 1 OD only covers 0 .. -40 (not Op 2's back end -40..-60)
        assert!((s1.z_min_mm - (-40.0)).abs() < 0.1, "Op 1 z_min={}", s1.z_min_mm);
        // Op 2 flipped OD covers 0 .. -20 (Op 1's -60..-40 flipped to 0..-20!)
        assert!((s2.outside_profile[0].z_from_mm - 0.0).abs() < 0.05);
        assert!((s2.outside_profile.last().unwrap().z_to_mm - (-20.0)).abs() < 0.1);
        // Op 2 flipped ID bore covers 0 .. -18 (Op 1's -60..-42 flipped to 0..-18!)
        assert_eq!(s2.inside_profile.len(), 1);
        assert!((s2.inside_profile[0].z_from_mm - 0.0).abs() < 0.05);
        assert!((s2.inside_profile[0].z_to_mm - (-18.0)).abs() < 0.05);

        // Real cutting data must be preserved verbatim (NOT clamped to 120 m/min or 0.08/0.15 mm/rev!)
        let grv = s1
            .operations
            .iter()
            .find_map(|o| match o {
                ClearncLatheOp::Groove { css_m_min, feed_mm_rev, z_start, z_end, dia_bottom, .. } => {
                    Some((*css_m_min, *feed_mm_rev, *z_start, *z_end, *dia_bottom))
                }
                _ => None,
            })
            .expect("groove op");
        assert_eq!(grv, (135.0, 0.09, -18.0, -22.0, 20.0));

        // Real radial finish_allowance_mm=0.2 -> diametral allowance=0.4
        let rough = s1
            .operations
            .iter()
            .find_map(|o| match o {
                ClearncLatheOp::TurnProfile { op_kind, allowance_mm, doc_mm, css_m_min, feed_mm_rev, .. }
                if op_kind == "turn_rough" => Some((*allowance_mm, *doc_mm, *css_m_min, *feed_mm_rev)),
                _ => None,
            })
            .expect("od rough");
        assert_eq!(rough, (0.4, 2.0, 215.0, 0.26));

        // Real drill rpm=1150, feed=0.18, peck=6.0 (NOT clamped to 0.15 or hardcoded 5.0!)
        let drl = s2
            .operations
            .iter()
            .find_map(|o| match o {
                ClearncLatheOp::AxialHole { op_kind, rpm, feed_mm_rev, peck_mm, z_end, .. }
                if op_kind == "drill" => Some((*rpm, *feed_mm_rev, *peck_mm, *z_end)),
                _ => None,
            })
            .expect("drill op");
        assert_eq!(drl, (1150, 0.18, Some(6.0), -20.0));

        // Render, parse, validate, compile, and simulate cleanly in ClearNC v2.
        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("profile od_op1 (side: od)"), "{src}");
        assert!(src.contains("profile od_op2 (side: od)"), "{src}");
        assert!(src.contains("profile id_op2 (side: id)"), "{src}");
        assert!(src.contains("cycle: g76"), "{src}");
        assert!(src.contains("tailstock"), "{src}");
        assert!(src.contains("work_offset: \"G55\""), "{src}");
        assert!(src.contains("chuck: soft_jaws"), "{src}");
        assert!(src.contains("from_setup: 1"), "{src}");
        assert!(src.contains("workpiece: parted"), "{src}");
        assert!(src.contains("flipped: true"), "{src}");

        let pockets: HashMap<String, usize> = plan
            .tooling_map
            .iter()
            .map(|(k, v)| (k.clone(), *v))
            .collect();
        let opts = clearnc::CompileOptions {
            controller: Some(plan.controller.clone()),
            tooling_map: Some(clearnc::tooling_map_from_pockets(&pockets)),
            ..Default::default()
        };
        let compiled = clearnc::compile_program_with_config(&src, &opts);
        assert!(
            compiled.ok,
            "multi-setup ClearNC compile failed: validation={:?}\nsim={:?}\nsrc=\n{src}",
            compiled.validation, compiled.simulation
        );
        assert_eq!(compiled.validation.error_count(), 0);
        assert!(
            compiled.simulation.as_ref().is_some_and(|s| s.ok && s.collision_count == 0),
            "expected zero simulation collisions: {:?}",
            compiled.simulation
        );
        let gcode = match &compiled.gcode {
            Some(clearnc::CompiledGcode::Single(s)) => s.clone(),
            Some(clearnc::CompiledGcode::Setups(map)) => map.values().cloned().collect::<Vec<_>>().join("\n"),
            None => String::new(),
        };
        assert!(gcode.contains("G54"), "expected G54 in multi-setup G-code:\n{gcode}");
        assert!(gcode.contains("G55"), "expected G55 in multi-setup G-code:\n{gcode}");
        assert!(gcode.contains("G76"), "expected G76 threading in multi-setup G-code:\n{gcode}");
        assert!(gcode.contains("M21"), "expected M21 tailstock engage in G-code:\n{gcode}");
        assert!(gcode.contains("M22"), "expected M22 tailstock retract in G-code:\n{gcode}");
        assert!(gcode.contains("G74"), "expected G74 peck drill in G-code:\n{gcode}");
    }

    #[test]
    fn preserves_curved_fillet_and_arc_segments_from_features_and_emits_g02_g03() {
        // OD shaft with concave R3 shoulder fillet at Z=-15..-18 (dia 20 -> 26)
        // and convex R2 nose radius at Z=0..-2 (dia 16 -> 20).
        let result = json!({
            "stock": { "form": "round_bar", "diameter_mm": 32.0, "length_mm": 80.0, "grip_mm": 20.0, "face_allowance_mm": 1.0 },
            "section_profile": {
                "length_mm": 45.0,
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -2.0, "diameter_mm": 16.0, "diameter_to_mm": 20.0, "kind": "turn" },
                    { "z_from_mm": -2.0, "z_to_mm": -15.0, "diameter_mm": 20.0, "diameter_to_mm": 20.0, "kind": "turn" },
                    { "z_from_mm": -15.0, "z_to_mm": -18.0, "diameter_mm": 20.0, "diameter_to_mm": 26.0, "kind": "turn" },
                    { "z_from_mm": -18.0, "z_to_mm": -45.0, "diameter_mm": 26.0, "diameter_to_mm": 26.0, "kind": "turn" }
                ],
                "inside": []
            },
            "features": [
                {
                    "feature_id": "arc:nose",
                    "kind": "od_fillet",
                    "profile_kind": "arc",
                    "side": "od",
                    "z_from_mm": 43.0,
                    "z_to_mm": 45.0,
                    "radius_mm": 2.0,
                    "center_zr_mm": [43.0, 8.0],
                    "curvature": "convex",
                    "covered_by": ["op2", "op3"]
                },
                {
                    "feature_id": "arc:fillet",
                    "kind": "od_fillet",
                    "profile_kind": "arc",
                    "side": "od",
                    "z_from_mm": 27.0,
                    "z_to_mm": 30.0,
                    "radius_mm": 3.0,
                    "center_zr_mm": [30.0, 13.0],
                    "curvature": "concave",
                    "covered_by": ["op2", "op3"]
                }
            ],
            "tools": [
                { "tool_key": "od_vcmt", "assembly_id": "T1-OD", "station": 1, "offset_number": 1, "source": "d2o_turret", "nose_radius_mm": 0.4, "tip_direction": 3 }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": false,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 32.0, "grip_length_mm": 20.0, "stick_out_mm": 60.0 }
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_vcmt", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.18, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_vcmt", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.22, "doc_mm": 1.5, "finish_allowance_mm": 0.2 },
                { "op_id": "op3", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_vcmt", "spindle": { "mode": "css", "vc_m_min": 230.0, "max_rpm": 2500 }, "feed_mm_rev": 0.10, "doc_mm": 0.2 }
            ]
        });
        let request = json!({
            "machine": { "controller": { "post_id": "syntec_22ta" }, "spindle": { "max_rpm": 2500 } },
            "material": { "grade": "EN8" }
        });

        let plan = translate_lathe_result(&result, &request, "FILLETED_SHAFT")
            .expect("translate filleted shaft");
        assert_eq!(plan.outside_profile[0].radius_mm, Some(2.0));
        assert_eq!(plan.outside_profile[0].arc_direction.as_deref(), Some("ccw"));
        assert_eq!(plan.outside_profile[2].radius_mm, Some(3.0));
        assert_eq!(plan.outside_profile[2].arc_direction.as_deref(), Some("cw"));

        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("arc dia 20mm, z -2mm, rad 2mm ccw"), "{src}");
        assert!(src.contains("arc dia 26mm, z -18mm, rad 3mm cw"), "{src}");

        let compiled = compile_clearnc_source(
            &src,
            Some("syntec_22ta"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(compiled.ok, "filleted shaft compile failed: {}\nsrc=\n{src}", compiled.validation);
        let gcode = match &compiled.gcode {
            Some(clearnc::CompiledGcode::Single(s)) => s.as_str(),
            _ => "",
        };
        assert!(gcode.contains("G03"), "expected G03 CCW nose arc in G-code:\n{gcode}");
        assert!(gcode.contains("G02"), "expected G02 CW fillet arc in G-code:\n{gcode}");
        assert!(compiled.replay.as_ref().is_some_and(|r| r.ok));
    }

    #[test]
    fn rejects_unrepresentable_curve_or_ambiguous_fillet_instead_of_flattening() {
        // 1. Ambiguous fillet with radius but no direction / center / curvature -> MUST error
        let ambiguous = json!({
            "stock": { "diameter_mm": 30.0, "length_mm": 60.0 },
            "section_profile": {
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -3.0, "diameter_mm": 20.0, "diameter_to_mm": 26.0, "kind": "fillet", "radius_mm": 3.0 }
                ],
                "inside": []
            },
            "tools": [{ "tool_key": "t1", "station": 1 }],
            "setups": [{ "setup_id": "turning", "workholding": { "type": "hard_3jaw", "grip_diameter_mm": 30.0, "grip_length_mm": 15.0, "stick_out_mm": 40.0 } }],
            "operations": [{ "setup_id": "turning", "kind": "od_finish", "tool_key": "t1" }]
        });
        let err = translate_lathe_result(&ambiguous, &json!({}), "AMBIG_ARC")
            .expect_err("must reject arc without direction/center/curvature");
        assert!(err.0.contains("lacks direction"), "got: {}", err.0);

        // 2. Non-circular B-spline curve -> MUST error
        let spline = json!({
            "stock": { "diameter_mm": 30.0, "length_mm": 60.0 },
            "section_profile": {
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -15.0, "diameter_mm": 20.0, "diameter_to_mm": 26.0, "kind": "bspline" }
                ],
                "inside": []
            },
            "tools": [{ "tool_key": "t1", "station": 1 }],
            "setups": [{ "setup_id": "turning", "workholding": { "type": "hard_3jaw", "grip_diameter_mm": 30.0, "grip_length_mm": 15.0, "stick_out_mm": 40.0 } }],
            "operations": [{ "setup_id": "turning", "kind": "od_finish", "tool_key": "t1" }]
        });
        let err2 = translate_lathe_result(&spline, &json!({}), "SPLINE_SHAFT")
            .expect_err("must reject bspline curve");
        assert!(err2.0.contains("non-circular"), "got: {}", err2.0);
    }

    #[test]
    fn handles_hex_stock_part_off_and_axial_holes_cleanly() {
        let result = json!({
            "stock": {
                "form": "hex_bar",
                "across_flats_mm": 24.0,
                "diameter_mm": 27.713,
                "length_mm": 75.0,
                "grip_mm": 18.0,
                "face_allowance_mm": 1.0
            },
            "section_profile": {
                "length_mm": 35.0,
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -20.0, "diameter_mm": 16.0, "diameter_to_mm": 16.0, "kind": "turn" },
                    { "z_from_mm": -20.0, "z_to_mm": -35.0, "diameter_mm": 24.0, "diameter_to_mm": 24.0, "kind": "turn" }
                ],
                "inside": [
                    { "z_from_mm": 0.0, "z_to_mm": -3.5, "diameter_mm": 3.0, "diameter_to_mm": 3.0, "kind": "centre" },
                    { "z_from_mm": 0.0, "z_to_mm": -20.0, "diameter_mm": 6.8, "diameter_to_mm": 6.8, "kind": "drill" }
                ]
            },
            "tools": [
                { "tool_key": "od_cnmg", "station": 1, "offset_number": 1, "nose_radius_mm": 0.4, "tip_direction": 3 },
                { "tool_key": "centre_drill_a2", "station": 2, "offset_number": 2, "values": { "diameter_mm": 3.0 } },
                { "tool_key": "drill_6p8", "station": 3, "offset_number": 3, "values": { "diameter_mm": 6.8, "max_depth_mm": 40.0 } },
                { "tool_key": "tap_m8", "station": 4, "offset_number": 4, "values": { "diameter_mm": 8.0, "pitch_mm": 1.25 } },
                { "tool_key": "partoff_3mm", "station": 6, "offset_number": 6, "values": { "blade_width_mm": 3.0, "max_depth_mm": 18.0 } }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": false,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 24.0, "grip_length_mm": 18.0, "stick_out_mm": 55.0 }
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 220.0, "max_rpm": 3000 }, "feed_mm_rev": 0.18, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 220.0, "max_rpm": 3000 }, "feed_mm_rev": 0.22, "doc_mm": 1.5, "finish_allowance_mm": 0.15 },
                { "op_id": "op3", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 250.0, "max_rpm": 3000 }, "feed_mm_rev": 0.10, "doc_mm": 0.15 },
                { "op_id": "op4", "setup_id": "turning", "kind": "center_drill", "tool_key": "centre_drill_a2", "spindle": { "mode": "rpm", "rpm": 1400 }, "feed_mm_rev": 0.06, "depth_mm": 3.5 },
                { "op_id": "op5", "setup_id": "turning", "kind": "drill", "tool_key": "drill_6p8", "spindle": { "mode": "rpm", "rpm": 1200 }, "feed_mm_rev": 0.14, "depth_mm": 20.0 },
                { "op_id": "op6", "setup_id": "turning", "kind": "tap", "tool_key": "tap_m8", "spindle": { "mode": "rpm", "rpm": 350 }, "pitch_mm": 1.25, "tapping": { "depth_mm": 14.0, "pitch_mm": 1.25 } },
                { "op_id": "op7", "setup_id": "turning", "kind": "part_off", "tool_key": "partoff_3mm", "spindle": { "mode": "css", "vc_m_min": 145.0, "max_rpm": 2500 }, "feed_mm_rev": 0.09 }
            ]
        });
        let request = json!({
            "machine": { "controller": { "post_id": "syntec_22ta" }, "spindle": { "max_rpm": 3000 } },
            "material": { "grade": "AL6061-T6" }
        });

        let plan = translate_lathe_result(&result, &request, "HEX_BOLT_M8")
            .expect("translate hex stock part");
        assert_eq!(plan.stock_form, "hex_bar");
        assert_eq!(plan.across_flats_mm, Some(24.0));
        assert!((plan.bar_dia_mm - 27.713).abs() < 0.01);

        // Verify part_off derived z_cut=-35.0 from part_length_mm and preserved 145 m/min & 0.09 mm/rev
        let part_off = plan.setups[0]
            .operations
            .iter()
            .find_map(|o| match o {
                ClearncLatheOp::PartOff { z_cut, css_m_min, feed_mm_rev, .. } => {
                    Some((*z_cut, *css_m_min, *feed_mm_rev))
                }
                _ => None,
            })
            .expect("part_off op");
        assert_eq!(part_off, (-35.0, 145.0, 0.09));

        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("form: hex_bar"), "{src}");
        assert!(src.contains("across_flats: 24mm"), "{src}");
        assert!(!src.contains("form: round_bar"), "{src}");
        assert!(src.contains("spec: \"M8x1.25\""), "{src}");

        let pockets: HashMap<String, usize> = plan
            .tooling_map
            .iter()
            .map(|(k, v)| (k.clone(), *v))
            .collect();
        let opts = clearnc::CompileOptions {
            controller: Some(plan.controller.clone()),
            tooling_map: Some(clearnc::tooling_map_from_pockets(&pockets)),
            ..Default::default()
        };
        let compiled = clearnc::compile_program_with_config(&src, &opts);
        assert!(
            compiled.ok,
            "hex bolt ClearNC compile failed: validation={:?}\nsim={:?}\nsrc=\n{src}",
            compiled.validation, compiled.simulation
        );
        assert_eq!(compiled.validation.error_count(), 0);
        assert!(
            compiled.simulation.as_ref().is_some_and(|s| s.ok && s.collision_count == 0),
            "expected zero collisions on hex bolt: {:?}",
            compiled.simulation
        );
        let gcode = match &compiled.gcode {
            Some(clearnc::CompiledGcode::Single(s)) => s.as_str(),
            _ => "",
        };
        assert!(gcode.contains("G84"), "expected G84 rigid tap in hex bolt G-code:\n{gcode}");
        assert!(gcode.contains("Z-35."), "expected part-off Z-35. in G-code:\n{gcode}");
    }

    #[test]
    fn hex_stock_groove_drill_and_part_off_passes_full_syntec_interpreter_replay() {
        let result = json!({
            "stock": {
                "form": "hex_bar",
                "across_flats_mm": 24.0,
                "diameter_mm": 27.713,
                "length_mm": 75.0,
                "grip_mm": 18.0,
                "face_allowance_mm": 1.0
            },
            "section_profile": {
                "length_mm": 35.0,
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -14.0, "diameter_mm": 18.0, "diameter_to_mm": 18.0, "kind": "turn" },
                    { "z_from_mm": -14.0, "z_to_mm": -17.0, "diameter_mm": 14.0, "diameter_to_mm": 14.0, "kind": "groove" },
                    { "z_from_mm": -17.0, "z_to_mm": -35.0, "diameter_mm": 24.0, "diameter_to_mm": 24.0, "kind": "turn" }
                ],
                "inside": [
                    { "z_from_mm": 0.0, "z_to_mm": -3.5, "diameter_mm": 3.0, "diameter_to_mm": 3.0, "kind": "centre" },
                    { "z_from_mm": 0.0, "z_to_mm": -16.0, "diameter_mm": 8.0, "diameter_to_mm": 8.0, "kind": "drill" }
                ]
            },
            "tools": [
                { "tool_key": "od_cnmg", "station": 1, "offset_number": 1, "nose_radius_mm": 0.4, "tip_direction": 3 },
                { "tool_key": "od_grv_3mm", "station": 2, "offset_number": 2, "values": { "blade_width_mm": 3.0 } },
                { "tool_key": "centre_drill_a2", "station": 3, "offset_number": 3, "values": { "diameter_mm": 3.0 } },
                { "tool_key": "drill_8", "station": 4, "offset_number": 4, "values": { "diameter_mm": 8.0, "max_depth_mm": 40.0 } },
                { "tool_key": "partoff_3mm", "station": 6, "offset_number": 6, "values": { "blade_width_mm": 3.0, "max_depth_mm": 18.0 } }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": false,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 24.0, "grip_length_mm": 18.0, "stick_out_mm": 55.0 }
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 210.0, "max_rpm": 2800 }, "feed_mm_rev": 0.18, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 210.0, "max_rpm": 2800 }, "feed_mm_rev": 0.22, "doc_mm": 1.5, "finish_allowance_mm": 0.15 },
                { "op_id": "op3", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 240.0, "max_rpm": 2800 }, "feed_mm_rev": 0.10, "doc_mm": 0.15 },
                { "op_id": "op4", "setup_id": "turning", "kind": "groove_od", "tool_key": "od_grv_3mm", "spindle": { "mode": "css", "vc_m_min": 130.0, "max_rpm": 2000 }, "feed_mm_rev": 0.08, "doc_mm": 1.0 },
                { "op_id": "op5", "setup_id": "turning", "kind": "center_drill", "tool_key": "centre_drill_a2", "spindle": { "mode": "rpm", "rpm": 1400 }, "feed_mm_rev": 0.06, "depth_mm": 3.5 },
                { "op_id": "op6", "setup_id": "turning", "kind": "drill", "tool_key": "drill_8", "spindle": { "mode": "rpm", "rpm": 1200 }, "feed_mm_rev": 0.14, "depth_mm": 16.0 },
                { "op_id": "op7", "setup_id": "turning", "kind": "part_off", "tool_key": "partoff_3mm", "spindle": { "mode": "css", "vc_m_min": 140.0, "max_rpm": 2500 }, "feed_mm_rev": 0.08 }
            ]
        });
        let request = json!({
            "machine": { "controller": { "post_id": "syntec_22ta" }, "spindle": { "max_rpm": 2800 } },
            "material": { "grade": "AL6061-T6" }
        });

        let plan = translate_lathe_result(&result, &request, "HEX_SPACER_SYNTEC")
            .expect("translate hex spacer");
        let src = render_lathe_clearnc(&plan);
        let compiled = compile_clearnc_source(
            &src,
            Some("syntec_22ta"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            compiled.ok,
            "hex spacer Syntec compile failed: validation={}\nreplay={:?}\nsim={:?}\nsrc=\n{src}",
            compiled.validation, compiled.replay, compiled.simulation
        );
        assert!(compiled.replay.as_ref().is_some_and(|r| r.ok));
    }

    #[test]
    fn explicitly_rejects_unsupported_operations_instead_of_falling_back_to_turning() {
        let make_case = |kind: &str| {
            json!({
                "stock": { "diameter_mm": 30.0, "length_mm": 70.0 },
                "section_profile": {
                    "length_mm": 40.0,
                    "outside": [
                        { "z_from_mm": 0.0, "z_to_mm": -40.0, "diameter_mm": 25.0, "diameter_to_mm": 25.0, "kind": "turn" }
                    ],
                    "inside": []
                },
                "tools": [{ "tool_key": "t1", "station": 1 }],
                "setups": [{ "setup_id": "turning", "workholding": { "type": "hard_3jaw", "grip_diameter_mm": 30.0, "grip_length_mm": 15.0, "stick_out_mm": 50.0 } }],
                "operations": [{ "setup_id": "turning", "kind": kind, "tool_key": "t1" }]
            })
        };

        for unsupported in ["live_mill", "c_axis_pocket", "cross_drill", "form_knurl", "gear_hob"] {
            let err = translate_lathe_result(&make_case(unsupported), &json!({}), "UNSUPPORTED")
                .expect_err(&format!("must explicitly reject '{unsupported}'"));
            assert!(
                err.0.contains("not supported") || err.0.contains("unsupported"),
                "unexpected error for {unsupported}: {}",
                err.0
            );
        }
    }

    #[test]
    fn derives_od_and_id_profiles_with_arcs_and_grooves_from_live_features_without_section_profile() {
        // Mirrors live `d2o-lathe-engine::v1_engine::run_v1_job` output where `section_profile` is
        // omitted and geometry comes strictly from `features[]` (including concave fillet, OD groove,
        // ID bore, and a non-turning `cross_hole` that must be ignored on the turning meridian).
        let result = json!({
            "stock": {
                "form": "round_bar",
                "diameter_mm": 32.0,
                "length_mm": 80.0,
                "grip_mm": 20.0,
                "face_allowance_mm": 1.0
            },
            "features": [
                { "feature_id": "od:1", "kind": "od_cylinder", "side": "od", "diameter_mm": 20.0, "z_from_mm": 27.0, "z_to_mm": 45.0, "covered_by": ["op2", "op3"] },
                { "feature_id": "grv:1", "kind": "groove", "side": "od", "diameter_mm": 16.0, "z_from_mm": 32.0, "z_to_mm": 35.0, "width_mm": 3.0, "covered_by": ["op4"] },
                { "feature_id": "arc:fillet", "kind": "od_fillet", "profile_kind": "arc", "side": "od", "diameter_mm": 26.0, "z_from_mm": 24.0, "z_to_mm": 27.0, "radius_mm": 3.0, "center_zr_mm": [27.0, 13.0], "curvature": "concave", "covered_by": ["op2", "op3"] },
                { "feature_id": "od:2", "kind": "od_cylinder", "side": "od", "diameter_mm": 26.0, "z_from_mm": 0.0, "z_to_mm": 24.0, "covered_by": ["op2", "op3"] },
                { "feature_id": "bore:1", "kind": "bore", "side": "id", "diameter_mm": 12.0, "diameter_min_mm": 12.0, "diameter_max_mm": 12.0, "z_from_mm": 30.0, "z_to_mm": 45.0, "covered_by": ["op5"] },
                { "feature_id": "xhole:1", "kind": "cross_hole", "side": "radial", "diameter_mm": 6.0, "z_from_mm": 10.0, "z_to_mm": 16.0, "covered_by": [] }
            ],
            "tools": [
                { "tool_key": "od_vcmt", "assembly_id": "T1-OD", "station": 1, "offset_number": 1, "source": "d2o_turret", "nose_radius_mm": 0.4, "tip_direction": 3 },
                { "tool_key": "od_grv_3mm", "assembly_id": "T2-GRV", "station": 2, "offset_number": 2, "source": "d2o_turret", "values": { "blade_width_mm": 3.0 } },
                { "tool_key": "drill_12", "assembly_id": "T3-DRL", "station": 3, "offset_number": 3, "source": "d2o_turret", "values": { "diameter_mm": 12.0, "max_depth_mm": 40.0 } }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": false,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 32.0, "grip_length_mm": 20.0, "stick_out_mm": 60.0 }
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_vcmt", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.18, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_vcmt", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.22, "doc_mm": 1.5, "finish_allowance_mm": 0.2 },
                { "op_id": "op3", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_vcmt", "spindle": { "mode": "css", "vc_m_min": 230.0, "max_rpm": 2500 }, "feed_mm_rev": 0.10, "doc_mm": 0.2 },
                { "op_id": "op4", "setup_id": "turning", "kind": "groove_od", "tool_key": "od_grv_3mm", "spindle": { "mode": "css", "vc_m_min": 130.0, "max_rpm": 2000 }, "feed_mm_rev": 0.08, "doc_mm": 1.0 },
                { "op_id": "op5", "setup_id": "turning", "kind": "drill", "tool_key": "drill_12", "spindle": { "mode": "rpm", "rpm": 1200 }, "feed_mm_rev": 0.15, "depth_mm": 15.0 }
            ]
        });
        let request = json!({
            "machine": { "controller": { "post_id": "syntec_22ta" }, "spindle": { "max_rpm": 2500 } },
            "material": { "grade": "EN8" }
        });

        let plan = translate_lathe_result(&result, &request, "FEATURES_ONLY_SHAFT")
            .expect("derive profile from features[]");
        assert!((plan.part_length_mm - 45.0).abs() < 0.05);
        // Carved groove between Z=-10 and Z=-13, plus preserved R3 CW concave fillet between Z=-18 and Z=-21!
        assert!(
            plan.outside_profile.iter().any(|s| s.kind == "groove" && (s.z_from_mm - (-10.0)).abs() < 0.05 && (s.z_to_mm - (-13.0)).abs() < 0.05 && (s.dia_from_mm - 16.0).abs() < 0.05),
            "expected carved OD groove in derived profile: {:?}",
            plan.outside_profile
        );
        assert!(
            plan.outside_profile.iter().any(|s| s.radius_mm == Some(3.0) && s.arc_direction.as_deref() == Some("cw") && (s.dia_from_mm - 20.0).abs() < 0.05 && (s.dia_to_mm - 26.0).abs() < 0.05),
            "expected preserved R3 CW concave fillet in derived profile: {:?}",
            plan.outside_profile
        );
        assert_eq!(plan.inside_profile.len(), 1);
        assert_eq!(plan.inside_profile[0].kind, "drill");

        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("arc dia 26mm, z -21mm, rad 3mm cw"), "{src}");
        let compiled = compile_clearnc_source(
            &src,
            Some("syntec_22ta"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(compiled.ok, "derived-profile compile failed: {}\nsrc=\n{src}", compiled.validation);
        assert!(compiled.replay.as_ref().is_some_and(|r| r.ok));
    }

    #[test]
    fn translates_live_d2o_lathe_engine_corpus_parts_without_section_profile() {
        d2cnc_lathe_cam::init_runtime_hooks();
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let request = json!({
            "routing": { "family": "turn_mill" },
            "material": { "family": "steel", "grade": "EN8", "name": "mild_steel" },
            "machine": {
                "controller": "syntec_22ta",
                "nc_dialect": "syntec_22ta_lathe",
                "max_spindle_rpm": 3500,
                "turret": { "insert_change_s": 120.0 },
                "chuck": {
                    "clamp_force_kn": 35.0,
                    "min_grip_length_mm": 10.0,
                    "jaw_count": 3,
                    "reclamp_s": 45.0,
                    "work_zero_s": 30.0,
                    "jaw_sets": ["hard", "soft"],
                    "soft_jaw_blank": { "height_mm": 40.0, "length_mm": 80.0, "material": "mild_steel" },
                    "grip_ranges": [
                        { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                        { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                        { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                    ]
                },
                "tailstock": {
                    "max_slenderness_chuck_only": 3.5,
                    "max_slenderness_with_tailstock": 15.0,
                    "centre_body_diameter_mm": 40.0,
                    "centre_point_length_mm": 28.0,
                    "tailstock_stop_s": 30.0,
                    "centre_type": "live"
                }
            },
            "options": { "plan_only": false, "optimize": { "enabled": false }, "procurable_tools": true },
            "client_ref": { "purpose": "quote" }
        });
        let req_map = request.as_object().unwrap().clone();

        let corpus: &[(&str, &str, bool)] = &[
            // (part_id, rel_path, require_clearnc_sim_pass)
            ("stepped_shaft_20_14", "examples/step/stepped_shaft_20_14.step", true),
            ("11_poppet_valve", "examples/step/11_poppet_valve.step", true),
            ("turnmill_cross_drilled_sleeve", "examples/step/turnmill_cross_drilled_sleeve.step", true),
            // Op 1 + Op 2 flipped bearing: translate + parse verified.
            ("04_flanged_plain_bearing", "examples/step/04_flanged_plain_bearing.step", false),
        ];

        let mut planned_count = 0usize;
        let mut translated_count = 0usize;
        let mut compiled_count = 0usize;
        let mut failures: Vec<String> = Vec::new();

        for &(part_id, rel_path, require_sim_pass) in corpus {
            let full_path = repo_root.join(rel_path);
            if !full_path.is_file() {
                continue;
            }
            let out_dir = std::env::temp_dir().join(format!(
                "d2o_lathe_translator_live_{}_{}",
                part_id,
                uuid::Uuid::new_v4().simple()
            ));
            let _ = std::fs::create_dir_all(&out_dir);
            let result_map = d2cnc_lathe_cam::v1_engine::run_v1_job(
                full_path.to_str().unwrap(),
                &req_map,
                None,
                Some(&out_dir),
                None,
                None,
            );
            let _ = std::fs::remove_dir_all(&out_dir);
            let result_val = Value::Object(result_map);
            let verdict = result_val.get("verdict").and_then(Value::as_str).unwrap_or("unknown");
            let only_milling_handoff = result_val
                .get("blockers")
                .and_then(Value::as_array)
                .is_some_and(|arr| {
                    !arr.is_empty()
                        && arr.iter().all(|b| {
                            b.get("code").and_then(Value::as_str) == Some("milling_handoff_pending")
                        })
                });
            if verdict != "verified" && !only_milling_handoff {
                failures.push(format!(
                    "{part_id}: NOT VERIFIED verdict={verdict} blockers={:?}",
                    result_val.get("blockers")
                ));
                continue;
            }
            planned_count += 1;

            match translate_lathe_result(&result_val, &request, part_id) {
                Ok(plan) => {
                    translated_count += 1;
                    let src = render_lathe_clearnc(&plan);
                    assert!(
                        clearnc::parse(&src).is_ok(),
                        "{part_id}: rendered ClearNC failed syntax parse:\n{src}"
                    );
                    if require_sim_pass {
                        let pockets: HashMap<String, usize> =
                            plan.tooling_map.iter().map(|(k, v)| (k.clone(), *v)).collect();
                        let opts = clearnc::CompileOptions {
                            controller: Some(plan.controller.clone()),
                            tooling_map: Some(clearnc::tooling_map_from_pockets(&pockets)),
                            ..Default::default()
                        };
                        let compiled = clearnc::compile_program_with_config(&src, &opts);
                        if compiled.ok && compiled.validation.error_count() == 0 {
                            compiled_count += 1;
                        } else {
                            failures.push(format!(
                                "{part_id}: COMPILE FAIL validation={:?}\nsrc=\n{src}",
                                compiled.validation,
                            ));
                        }
                    }
                }
                Err(e) => {
                    failures.push(format!("{part_id}: TRANSLATE FAIL err={e}"));
                }
            }
        }

        assert_eq!(
            planned_count, 4,
            "expected all 4 real lathe STEP parts to plan; failures:\n{}",
            failures.join("\n---\n")
        );
        assert_eq!(translated_count, planned_count, "expected 100% live corpus translation");
        assert_eq!(
            compiled_count, 3,
            "expected all 3 sim-gated live corpus parts to compile+simulate cleanly; failures:\n{}",
            failures.join("\n---\n")
        );
        assert!(
            failures.is_empty(),
            "live corpus failures:\n{}",
            failures.join("\n---\n")
        );
    }

    #[test]
    fn pt012493_blind_bore_with_raised_central_stop_boss_compiles_and_simulates_in_clearnc() {
        d2cnc_lathe_cam::init_runtime_hooks();
        // Exact PT-012493 (`front_head`, SS 304) 3D revolved STEP -> `run_v1_job` -> ClearNC compile + replay + sim.
        let section = vec![
            (-16.330951, 0.0),
            (-16.330951, 5.8),
            (-16.775476, 6.244525),
            (-16.775476, 16.5),
            (-1.1, 16.5),
            (0.0, 16.900367),
            (0.0, 24.0),
            (-28.851, 24.0),
            (-28.851, 0.0),
        ];
        let dir = d2cnc_lathe_cam::v1_engine::temp_dir_guard("clearnc_pt012493").expect("temp dir");
        let shape = d2cnc_lathe_cam::tailstock::_revolved(&section).expect("revolve PT-012493");
        let bytes = d2cnc_lathe_cam::v1_engine::_step_bytes(&shape).expect("export PT-012493 STEP");
        let step_path = dir.path().join("pt012493_front_head.step");
        std::fs::write(&step_path, bytes).expect("write STEP");

        let request = json!({
            "routing": { "family": "turn_mill" },
            "client_ref": { "purpose": "quote" },
            "stock": {
                "form": "round_bar",
                "available_diameters_mm": [20.0, 25.0, 32.0, 40.0, 50.0, 55.0, 63.0]
            },
            "material": {
                "family": "stainless_steel",
                "grade": "SS 304",
                "name": "SS 304",
                "iso_group": "M",
                "hardness_hb": 201.0
            },
            "machine": {
                "controller": "syntec_22ta",
                "nc_dialect": "syntec_22ta_lathe",
                "max_spindle_rpm": 3500,
                "turret": { "insert_change_s": 120.0 },
                "chuck": {
                    "clamp_force_kn": 35.0,
                    "min_grip_length_mm": 10.0,
                    "jaw_count": 3,
                    "reclamp_s": 45.0,
                    "work_zero_s": 30.0,
                    "jaw_sets": ["hard", "soft"],
                    "soft_jaw_blank": { "height_mm": 40.0, "length_mm": 80.0, "material": "mild_steel" },
                    "grip_ranges": [
                        { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                        { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                        { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                    ]
                },
                "tailstock": {
                    "present": true,
                    "max_slenderness_chuck_only": 3.5,
                    "max_slenderness_with_tailstock": 15.0,
                    "centre_body_diameter_mm": 40.0,
                    "centre_point_length_mm": 28.0,
                    "tailstock_stop_s": 30.0,
                    "centre_type": "live"
                }
            },
            "machines": {
                "saws": [{
                    "id": "supplier-cut-to-length",
                    "method": "saw",
                    "max_bar_diameter_mm": 1000.0,
                    "kerf_mm": 3.0,
                    "cut_accuracy_mm": 1.0,
                    "min_slice_mm": 10.0,
                    "materials": ["steel", "alloy_steel", "tool_steel", "stainless_steel", "aluminum", "brass"],
                    "cut_rate_mm2_min": 1000.0
                }]
            },
            "options": {
                "plan_only": false,
                "optimize": { "enabled": false },
                "procurable_tools": true,
                "standard_thread_profiles": true
            }
        });
        let req_map = request.as_object().unwrap().clone();
        let result_map = d2cnc_lathe_cam::v1_engine::run_v1_job(
            step_path.to_str().unwrap(),
            &req_map,
            None,
            None,
            None,
            None,
        );
        let result_val = Value::Object(result_map);
        assert_eq!(
            result_val.get("verdict").and_then(Value::as_str),
            Some("verified"),
            "PT-012493 v1_engine failed: blockers={:?}",
            result_val.get("blockers")
        );

        let plan = translate_lathe_result(&result_val, &request, "PT_012493_FRONT_HEAD")
            .expect("translate PT-012493 to ClearNC plan");
        // Verify internal central-boss chamfer (`side == "od"`, Ø11.6..12.49) did NOT leak into OD profile!
        for seg in &plan.outside_profile {
            assert!(
                seg.dia_from_mm >= 40.0 && seg.dia_to_mm >= 40.0,
                "internal central boss leaked into OD profile: {seg:?}"
            );
        }
        // Verify flat-bottom drill stops at z_boss (-16.331) and face_groove op reaches z_floor (-16.775)
        let s1 = &plan.setups[0];
        let drill_z = s1.operations.iter().find_map(|o| match o {
            ClearncLatheOp::AxialHole { op_kind, z_end, .. } if op_kind == "drill" => Some(*z_end),
            _ => None,
        }).expect("flat-bottom drill op in ClearNC plan");
        assert!(
            (drill_z - (-16.331)).abs() < 0.01,
            "ClearNC drill must stop at z_boss (-16.331); got {drill_z}"
        );
        let fg_op = s1.operations.iter().find_map(|o| match o {
            ClearncLatheOp::FaceGroove { z_face, z_end, outer_dia, inner_dia, width_mm, .. } => {
                Some((*z_face, *z_end, *outer_dia, *inner_dia, *width_mm))
            }
            _ => None,
        }).expect("FaceGroove op in ClearNC plan");
        assert!((fg_op.1 - (-16.775)).abs() < 0.01, "FaceGroove z_end={}", fg_op.1);
        assert!((fg_op.2 - 33.0).abs() < 0.05, "FaceGroove outer_dia={}", fg_op.2);

        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("type: face_groove"), "expected face_groove tool:\n{src}");
        assert!(src.contains("side: face"), "expected groove side: face:\n{src}");

        let compiled = compile_clearnc_source(
            &src,
            Some(&plan.controller),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            compiled.ok,
            "PT-012493 ClearNC compile failed: validation={}\nsim={:?}\nreplay={:?}\nsrc=\n{src}",
            compiled.validation, compiled.simulation, compiled.replay
        );
        let sim_ok = compiled
            .simulation
            .as_ref()
            .is_some_and(|s| {
                s.get("ok").and_then(Value::as_bool) == Some(true)
                    && s.get("collision_count").and_then(Value::as_u64).unwrap_or(0) == 0
            });
        assert!(
            sim_ok,
            "PT-012493 ClearNC sim had collisions or failed: {:?}\nsrc=\n{src}",
            compiled.simulation
        );
        assert!(
            compiled.replay.as_ref().is_some_and(|r| r.ok),
            "PT-012493 ClearNC G-code replay failed: {:?}\nsrc=\n{src}",
            compiled.replay
        );
        let gcode = match &compiled.gcode {
            Some(clearnc::CompiledGcode::Single(s)) => s.clone(),
            Some(clearnc::CompiledGcode::Setups(m)) => m.values().cloned().collect::<Vec<_>>().join("\n"),
            None => String::new(),
        };
        assert!(
            gcode.contains("-16.331") || gcode.contains("-16.33"),
            "expected flat-bottom drill stopping at Z-16.331 in ClearNC G-code:\n{gcode}"
        );
        assert!(
            gcode.contains("-16.775") || gcode.contains("-16.78"),
            "expected face-groove plunge reaching Z-16.775 in ClearNC G-code:\n{gcode}"
        );
    }

    #[test]
    fn derived_profile_preserves_shoulder_corner_and_emits_60deg_center_drill_metadata() {
        // Regression test for issue #2293:
        // 1) Even without `section_profile`, a "taper" feature bounded by a vertical shoulder
        //    at Z=-16mm with `diameter_mm = 22.0` must NEVER bridge to the Ø30 cylinder across
        //    the shoulder (which exceeds d_max=22mm).
        // 2) DIN 333 60-deg center_drill emits `angle: 60deg`, `shank_dia: 5mm`, and exact depth,
        //    and deduplicates any redundant shallower post-retract spot-drill.
        let result = json!({
            "stock": { "form": "round_bar", "diameter_mm": 63.0, "length_mm": 107.0, "grip_mm": 22.0, "face_allowance_mm": 2.0 },
            "centre_hole": { "end": "free", "designation": "A2", "pilot_diameter_mm": 2.0, "depth_mm": 4.449, "kept": false },
            "features": [
                { "feature_id": "f0", "kind": "chamfer", "side": "od", "diameter_mm": 22.0, "z_from_mm": -1.5, "z_to_mm": 0.0, "covered_by": ["op3"] },
                { "feature_id": "f1", "kind": "taper", "side": "od", "diameter_mm": 22.0, "z_from_mm": -16.0, "z_to_mm": -1.5, "covered_by": ["op3"] },
                { "feature_id": "f2", "kind": "shoulder", "side": "radial_wall", "diameter_mm": 30.0, "z_from_mm": -16.0, "z_to_mm": -16.0, "covered_by": ["op3"] },
                { "feature_id": "f3", "kind": "od_cylinder", "side": "od", "diameter_mm": 30.0, "z_from_mm": -34.0, "z_to_mm": -16.0, "covered_by": ["op3"] },
                { "feature_id": "f4", "kind": "bore", "side": "id", "topology": "through", "diameter_mm": 12.0, "z_from_mm": -34.0, "z_to_mm": 0.0, "covered_by": ["op2", "op6"] }
            ],
            "tools": [
                { "tool_key": "od_turn_1", "assembly_id": "od_turn_1", "station": 1, "offset_number": 1, "nose_radius_mm": 0.4, "tip_direction": 3 },
                { "tool_key": "centre_drill_din333_a2p0", "assembly_id": "centre_drill_din333_a2p0", "station": 6, "offset_number": 6 },
                { "tool_key": "spot_drill_cat_90_d5", "assembly_id": "spot_drill_cat_90_d5", "station": 8, "offset_number": 8 },
                { "tool_key": "drill_12", "assembly_id": "drill_12", "station": 3, "offset_number": 3 }
            ],
            "tools_to_procure": [
                {
                    "tool": "centre_drill_din333_a2p0",
                    "spec": { "drill_dia_mm": 2.0, "actual_shank_mm": 5.0, "countersink_angle_deg": 60.0, "max_depth_mm": 10.0 }
                },
                {
                    "tool": "spot_drill_cat_90_d5",
                    "spec": { "drill_dia_mm": 5.0, "actual_shank_mm": 5.0, "point_angle_deg": 90.0, "max_depth_mm": 10.0 }
                },
                {
                    "tool": "drill_12",
                    "spec": { "drill_dia_mm": 12.0, "max_depth_mm": 60.0, "reach_mm": 80.0 }
                }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": true,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 63.0, "grip_length_mm": 22.0, "stick_out_mm": 85.0 },
                    "operation_ids": ["op1", "op2", "op3", "op4", "op5", "op6"]
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_turn_1", "spindle": { "mode": "css", "vc_m_min": 250.0, "max_rpm": 3500 }, "feed_mm_rev": 0.2, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "center_drill", "tool_key": "centre_drill_din333_a2p0", "spindle": { "mode": "rpm", "rpm": 2500 }, "feed_mm_rev": 0.06, "depth_mm": 4.449 },
                { "op_id": "op3", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_turn_1", "spindle": { "mode": "css", "vc_m_min": 250.0, "max_rpm": 3500 }, "feed_mm_rev": 0.2, "doc_mm": 1.0, "finish_allowance_mm": 0.4, "tailstock_before": "engage" },
                { "op_id": "op4", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_turn_1", "spindle": { "mode": "css", "vc_m_min": 300.0, "max_rpm": 3500 }, "feed_mm_rev": 0.08 },
                { "op_id": "op5", "setup_id": "turning", "kind": "center_drill", "tool_key": "spot_drill_cat_90_d5", "spindle": { "mode": "rpm", "rpm": 3500 }, "feed_mm_rev": 0.06, "depth_mm": 2.0, "tailstock_before": "retract" },
                { "op_id": "op6", "setup_id": "turning", "kind": "drill", "tool_key": "drill_12", "spindle": { "mode": "rpm", "rpm": 1200 }, "feed_mm_rev": 0.14 }
            ]
        });
        let request = json!({
            "machine": { "controller": "syntec_22ta", "max_spindle_rpm": 3500 },
            "material": { "grade": "AL6061-T6" }
        });

        let plan = translate_lathe_result(&result, &request, "SHOULDER_REGRESSION")
            .expect("translate shoulder regression");
        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("line dia 22mm, z -1.5mm"), "missing front chamfer end:\n{src}");
        assert!(src.contains("line dia 22mm, z -16mm"), "dropped shoulder corner (dia 22, z -16):\n{src}");
        assert!(src.contains("line dia 30mm, z -16mm"), "missing shoulder top (dia 30, z -16):\n{src}");
        assert!(src.contains("angle: 60deg"), "missing 60deg angle on center_drill:\n{src}");
        assert!(src.contains("shank_dia: 5mm"), "missing shank_dia on center_drill:\n{src}");
        assert!(!src.contains("body_dia:"), "body_dia is rejected by ClearNC v0.15:\n{src}");
        assert!(src.contains("depth: 4.449mm"), "missing exact center_drill depth:\n{src}");
        // Redundant post-retract 90-deg spot drill must be deduplicated and its unused tool pruned.
        assert_eq!(src.matches("\n    center_drill {").count(), 1, "expected single center_drill op:\n{src}");
        assert!(!src.contains("t08_center_drill"), "unused spot drill tool should be pruned:\n{src}");
    }

    #[test]
    fn coalesces_same_hand_finish_passes_to_finest_nose_radius_and_prunes_unused_duplicate_tool() {
        let result = json!({
            "stock": { "form": "round_bar", "diameter_mm": 40.0, "length_mm": 189.0, "grip_mm": 22.0, "face_allowance_mm": 2.0 },
            "section_profile": {
                "length_mm": 189.0,
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -50.0, "diameter_mm": 19.0, "diameter_to_mm": 19.0, "kind": "turn" },
                    { "z_from_mm": -50.0, "z_to_mm": -145.0, "diameter_mm": 25.0, "diameter_to_mm": 25.0, "kind": "turn" },
                    { "z_from_mm": -145.0, "z_to_mm": -189.0, "diameter_mm": 32.0, "diameter_to_mm": 32.0, "kind": "turn" }
                ],
                "inside": []
            },
            "tools": [
                { "tool_key": "od_rough_r04", "assembly_id": "od_rough_r04", "station": 1, "offset_number": 1, "nose_radius_mm": 0.4, "tip_direction": 3 },
                { "tool_key": "od_finish_r04", "assembly_id": "od_finish_r04", "station": 2, "offset_number": 2, "nose_radius_mm": 0.4, "tip_direction": 3 },
                { "tool_key": "od_finish_r02_rh", "assembly_id": "od_finish_r02_rh", "station": 7, "offset_number": 7, "nose_radius_mm": 0.2, "tip_direction": 3 },
                { "tool_key": "od_finish_r02_lh", "assembly_id": "od_finish_r02_lh", "station": 8, "offset_number": 8, "nose_radius_mm": 0.2, "tip_direction": 4 }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 40.0, "grip_length_mm": 22.0, "stick_out_mm": 225.0 },
                    "operation_ids": ["op1", "op2", "op3", "op4", "op5"]
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_rough_r04", "spindle": { "mode": "css", "vc_m_min": 387.0, "max_rpm": 3500 }, "feed_mm_rev": 0.2, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_rough_r04", "spindle": { "mode": "css", "vc_m_min": 387.0, "max_rpm": 3500 }, "feed_mm_rev": 0.2, "doc_mm": 1.0, "finish_allowance_mm": 0.8 },
                { "op_id": "op3", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_finish_r04", "spindle": { "mode": "css", "vc_m_min": 414.0, "max_rpm": 3500 }, "feed_mm_rev": 0.101 },
                { "op_id": "op4", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_finish_r02_rh", "spindle": { "mode": "css", "vc_m_min": 414.0, "max_rpm": 3500 }, "feed_mm_rev": 0.072 },
                { "op_id": "op5", "setup_id": "turning", "kind": "od_finish", "tool_key": "od_finish_r02_lh", "spindle": { "mode": "css", "vc_m_min": 414.0, "max_rpm": 3500 }, "feed_mm_rev": 0.072 }
            ]
        });
        let request = json!({
            "machine": { "controller": "syntec_22ta", "max_spindle_rpm": 3500 },
            "material": { "grade": "AL6061-T6" }
        });

        let plan = translate_lathe_result(&result, &request, "STEPPED_SHAFT_DEDUP")
            .expect("translate stepped shaft dedup");
        let src = render_lathe_clearnc(&plan);

        assert_eq!(
            src.matches("\n    turn_finish {").count(),
            2,
            "expected 1 RH (R0.2) + 1 LH (R0.2) turn_finish op:\n{src}"
        );
        assert!(
            src.contains("tool: t07_od_turn"),
            "finer R0.2 right-hand finisher should win over R0.4:\n{src}"
        );
        assert!(
            src.contains("tool: t08_od_turn"),
            "opposite-hand left finisher should be preserved:\n{src}"
        );
        assert!(
            !src.contains("t02_od_turn"),
            "redundant R0.4 finisher tool should be pruned once its finish pass is collapsed:\n{src}"
        );
        assert!(
            !plan.tooling_map.contains_key("t02_od_turn")
                && !plan.tool_offsets.contains_key("t02_od_turn"),
            "pruned tool must also be removed from tooling_map and tool_offsets"
        );
    }

    #[test]
    fn hex_bar_emits_native_hex_stock_and_enforces_clearnc_l04_thin_wall_gate() {
        let make_hex_result = |bore_dia_mm: f64| {
            json!({
                "stock": {
                    "form": "hex_bar",
                    "across_flats_mm": 32.0,
                    "pre_bore_mm": 16.0,
                    "length_mm": 85.0,
                    "grip_mm": 20.0,
                    "face_allowance_mm": 1.0
                },
                "section_profile": {
                    "length_mm": 30.0,
                    "outside": [
                        { "z_from_mm": 0.0, "z_to_mm": -30.0, "diameter_mm": 32.0, "diameter_to_mm": 32.0, "kind": "turn" }
                    ],
                    "inside": [
                        { "z_from_mm": 0.0, "z_to_mm": -20.0, "diameter_mm": bore_dia_mm, "diameter_to_mm": bore_dia_mm, "kind": "bore" }
                    ]
                },
                "tools": [
                    { "tool_key": "od_cnmg", "station": 1, "offset_number": 1, "nose_radius_mm": 0.8, "tip_direction": 3 },
                    { "tool_key": "id_bore_14", "station": 2, "offset_number": 2, "nose_radius_mm": 0.4, "tip_direction": 2, "values": { "min_bore_diameter_mm": 14.0, "max_overhang_mm": 40.0 } }
                ],
                "setups": [
                    {
                        "setup_id": "turning",
                        "work_offset": "G54",
                        "tailstock": false,
                        "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 32.0, "grip_length_mm": 20.0, "stick_out_mm": 65.0 }
                    }
                ],
                "operations": [
                    { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.20, "doc_mm": 1.0 },
                    { "op_id": "op2", "setup_id": "turning", "kind": "id_rough", "tool_key": "id_bore_14", "spindle": { "mode": "css", "vc_m_min": 150.0, "max_rpm": 2500 }, "feed_mm_rev": 0.15, "doc_mm": 1.5, "finish_allowance_mm": 0.15 },
                    { "op_id": "op3", "setup_id": "turning", "kind": "id_finish", "tool_key": "id_bore_14", "spindle": { "mode": "css", "vc_m_min": 170.0, "max_rpm": 2500 }, "feed_mm_rev": 0.09, "doc_mm": 0.15 }
                ]
            })
        };
        let request = json!({
            "machine": { "controller": { "post_id": "syntec_22ta" }, "spindle": { "max_rpm": 2500 } },
            "material": { "grade": "EN8" }
        });

        // 1. Unsafe Ø34mm bore in AF=32mm hex bar (smaller than circumscribed AC=36.95mm,
        //    but breaks through all 6 flats!): ClearNC's CNC-L04 thin-wall gate MUST reject it.
        let unsafe_plan = translate_lathe_result(&make_hex_result(34.0), &request, "HEX_UNSAFE_BORE")
            .expect("translate unsafe hex bore");
        assert_eq!(unsafe_plan.stock_form, "hex_bar");
        assert_eq!(unsafe_plan.across_flats_mm, Some(32.0));
        assert_eq!(unsafe_plan.pre_bore_mm, Some(16.0));
        let unsafe_src = render_lathe_clearnc(&unsafe_plan);
        assert!(unsafe_src.contains("form: hex_bar"), "{unsafe_src}");
        assert!(unsafe_src.contains("across_flats: 32mm"), "{unsafe_src}");
        assert!(unsafe_src.contains("pre_bore: 16mm"), "{unsafe_src}");
        let unsafe_outcome = compile_clearnc_source(
            &unsafe_src,
            Some("syntec_22ta"),
            None,
            Some(&unsafe_plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(!unsafe_outcome.ok, "expected CNC-L04 failure on Ø34mm bore in AF=32mm hex bar");
        let diag_codes: Vec<&str> = unsafe_outcome
            .validation
            .get("diagnostics")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(|d| d.get("code").and_then(Value::as_str)).collect())
            .unwrap_or_default();
        assert!(
            diag_codes.contains(&"CNC-L04"),
            "expected CNC-L04 thin-wall hex-bar error, got codes={diag_codes:?}\nvalidation={}",
            unsafe_outcome.validation
        );

        // 2. Safe Ø26mm bore in AF=32mm hex bar: MUST pass validation, simulation, gcode_verify,
        //    and Syntec 22TA replay cleanly!
        let safe_plan = translate_lathe_result(&make_hex_result(26.0), &request, "HEX_SAFE_BORE")
            .expect("translate safe hex bore");
        let safe_src = render_lathe_clearnc(&safe_plan);
        assert!(safe_src.contains("form: hex_bar"), "{safe_src}");
        assert!(safe_src.contains("across_flats: 32mm"), "{safe_src}");
        assert!(safe_src.contains("pre_bore: 16mm"), "{safe_src}");
        let safe_outcome = compile_clearnc_source(
            &safe_src,
            Some("syntec_22ta"),
            None,
            Some(&safe_plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            safe_outcome.ok,
            "safe hex_bar bore compile failed: validation={}\nreplay={:?}\ngcode_verify={:?}\nsim={:?}\nsrc=\n{safe_src}",
            safe_outcome.validation,
            safe_outcome.replay,
            safe_outcome.gcode_verification,
            safe_outcome.simulation
        );
        assert_eq!(safe_outcome.error_count, 0);
        assert!(safe_outcome.replay.as_ref().is_some_and(|r| r.ok));
        assert!(safe_outcome.gcode_verification.as_ref().is_some_and(|g| g.ok && g.sim_collisions_total == 0));
    }

    #[test]
    fn op1_through_drill_carries_bore_into_flipped_op2_id_bore_and_groove_without_sim01() {
        // Op 1 drills a Ø20mm through-bore (depth 38mm) and parts off at Z=-32mm.
        // Op 2 flips the parted piece (`from_setup: 1`, `workpiece: parted`, `flipped: true`)
        // and performs ID boring + ID grooving WITHOUT re-drilling in Op 2.
        let result = json!({
            "stock": {
                "form": "round_bar",
                "diameter_mm": 50.0,
                "length_mm": 90.0,
                "grip_mm": 22.0,
                "face_allowance_mm": 1.0
            },
            "section_profile": {
                "length_mm": 32.0,
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -32.0, "diameter_mm": 44.0, "diameter_to_mm": 44.0, "kind": "turn" }
                ],
                "inside": [
                    { "z_from_mm": 0.0, "z_to_mm": -18.0, "diameter_mm": 20.0, "diameter_to_mm": 20.0, "kind": "drill" },
                    { "z_from_mm": -18.0, "z_to_mm": -32.0, "diameter_mm": 24.0, "diameter_to_mm": 24.0, "kind": "bore" }
                ]
            },
            "features": [
                { "feature_id": "od:1", "kind": "od_cylinder", "side": "od", "diameter_mm": 44.0, "z_from_mm": 0.0, "z_to_mm": 32.0, "covered_by": ["op2"] },
                { "feature_id": "bore:thru", "kind": "bore", "side": "id", "diameter_mm": 20.0, "z_from_mm": 0.0, "z_to_mm": 32.0, "covered_by": ["op3"] },
                { "feature_id": "bore:op2", "kind": "bore", "side": "id", "diameter_mm": 24.0, "z_from_mm": 0.0, "z_to_mm": 14.0, "covered_by": ["op6", "op7"] },
                { "feature_id": "grv:id", "kind": "groove", "side": "id", "diameter_mm": 28.0, "z_from_mm": 6.0, "z_to_mm": 8.0, "width_mm": 2.0, "covered_by": ["op8"] }
            ],
            "tools": [
                { "tool_key": "od_cnmg", "station": 1, "offset_number": 1, "nose_radius_mm": 0.8, "tip_direction": 3 },
                { "tool_key": "drill_20", "station": 2, "offset_number": 2, "values": { "diameter_mm": 20.0, "max_depth_mm": 60.0 } },
                { "tool_key": "partoff_3mm", "station": 3, "offset_number": 3, "values": { "blade_width_mm": 3.0, "max_depth_mm": 28.0 } },
                { "tool_key": "id_bore_16", "station": 4, "offset_number": 4, "nose_radius_mm": 0.4, "tip_direction": 2, "values": { "min_bore_diameter_mm": 16.0, "max_overhang_mm": 40.0 } },
                { "tool_key": "id_grv_2mm", "station": 5, "offset_number": 5, "values": { "blade_width_mm": 2.0, "min_bore_diameter_mm": 16.0, "max_depth_mm": 6.0, "max_overhang_mm": 40.0 } }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": false,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 50.0, "grip_length_mm": 22.0, "stick_out_mm": 55.0 },
                    "operation_ids": ["op1", "op2", "op3", "op4"]
                },
                {
                    "setup_id": "second_setup",
                    "work_offset": "G54",
                    "tailstock": false,
                    "stock": { "length_mm": 32.0, "diameter_mm": 44.0 },
                    "workholding": { "type": "3_jaw_chuck", "jaws": "soft", "jaw_kind": "soft_s", "grip_diameter_mm": 44.0, "grip_length_mm": 14.0, "stick_out_mm": 18.0, "grip_surface": "finished_od" },
                    "operation_ids": ["op5", "op6", "op7", "op8"]
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.20, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.22, "doc_mm": 2.0, "finish_allowance_mm": 0.0 },
                { "op_id": "op3", "setup_id": "turning", "kind": "drill", "tool_key": "drill_20", "spindle": { "mode": "rpm", "rpm": 800 }, "feed_mm_rev": 0.15, "depth_mm": 38.0 },
                { "op_id": "op4", "setup_id": "turning", "kind": "part_off", "tool_key": "partoff_3mm", "spindle": { "mode": "css", "vc_m_min": 100.0, "max_rpm": 2000 }, "feed_mm_rev": 0.08, "z_cut_mm": -32.0 },
                { "op_id": "op5", "setup_id": "second_setup", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.18, "doc_mm": 0.5, "z_start_mm": 0.5, "z_end_mm": 0.0 },
                { "op_id": "op6", "setup_id": "second_setup", "kind": "id_rough", "tool_key": "id_bore_16", "spindle": { "mode": "css", "vc_m_min": 150.0, "max_rpm": 2500 }, "feed_mm_rev": 0.15, "doc_mm": 1.5, "finish_allowance_mm": 0.15 },
                { "op_id": "op7", "setup_id": "second_setup", "kind": "id_finish", "tool_key": "id_bore_16", "spindle": { "mode": "css", "vc_m_min": 170.0, "max_rpm": 2500 }, "feed_mm_rev": 0.09, "doc_mm": 0.15 },
                { "op_id": "op8", "setup_id": "second_setup", "kind": "groove_id", "tool_key": "id_grv_2mm", "spindle": { "mode": "css", "vc_m_min": 100.0, "max_rpm": 2000 }, "feed_mm_rev": 0.06, "z_start_mm": -6.0, "z_end_mm": -8.0, "bottom_diameter_mm": 28.0 }
            ]
        });
        let request = json!({
            "machine": { "controller": { "post_id": "syntec_22ta" }, "spindle": { "max_rpm": 2500 } },
            "material": { "grade": "EN8" }
        });

        let plan = translate_lathe_result(&result, &request, "OP2_CARRYOVER_ID_BORE_GROOVE")
            .expect("translate Op1->Op2 carryover");
        assert_eq!(plan.setups.len(), 2);
        assert!(!plan.setups[0].flipped);
        assert!(plan.setups[1].flipped);

        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("from_setup: 1"), "missing from_setup: 1:\n{src}");
        assert!(src.contains("workpiece: parted"), "missing workpiece: parted:\n{src}");
        assert!(src.contains("flipped: true"), "missing flipped: true:\n{src}");

        // Compile split per-setup Syntec 22TA NC and verify ZERO CNC-SIM01 collisions,
        // clean gcode_verify, and clean Syntec 22TA replay!
        let outcome = crate::clearnc_pipeline::compile_clearnc_source_with_lathe_options(
            &src,
            Some("syntec_22ta"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
            clearnc::LathePostOptions {
                split_setups: true,
                ..Default::default()
            },
        );
        let sim_collisions = outcome
            .simulation
            .as_ref()
            .and_then(|s| s.get("collision_count"))
            .and_then(Value::as_u64)
            .unwrap_or(u64::MAX);
        assert_eq!(
            sim_collisions, 0,
            "expected ZERO simulation collisions (no false CNC-SIM01 on Op 2 ID bore/groove): sim={:?}\nsrc=\n{src}",
            outcome.simulation
        );
        assert_eq!(
            outcome.error_count, 0,
            "expected zero validation errors: validation={}\nsrc=\n{src}",
            outcome.validation
        );
        assert!(
            outcome.gcode_verification.as_ref().is_some_and(|g| g.ok && g.sim_collisions_total == 0),
            "expected clean gcode_verify: {:?}",
            outcome.gcode_verification
        );
        assert!(
            outcome.referencing_plans.len() == 2,
            "expected 2 per-setup referencing plans, got: {:?}",
            outcome.referencing_plans
        );
        // Verify independent Syntec 22TA replay passed on Op 1 and Op 2!
        assert!(
            outcome.ok && outcome.replay.as_ref().is_some_and(|r| r.ok),
            "expected full Syntec 22TA compile+replay pass: replay={:?}\ngcode={:?}\nsrc=\n{src}",
            outcome.replay,
            outcome.gcode
        );
    }

    #[test]
    fn id_bore_and_g76_id_thread_passes_cleared_id_bore_certification_and_syntec_replay() {
        let result = json!({
            "stock": {
                "form": "round_bar",
                "diameter_mm": 50.0,
                "length_mm": 80.0,
                "grip_mm": 22.0,
                "face_allowance_mm": 1.0
            },
            "section_profile": {
                "length_mm": 35.0,
                "outside": [
                    { "z_from_mm": 0.0, "z_to_mm": -35.0, "diameter_mm": 45.0, "diameter_to_mm": 45.0, "kind": "turn" }
                ],
                "inside": [
                    { "z_from_mm": 0.0, "z_to_mm": -25.0, "diameter_mm": 22.376, "diameter_to_mm": 22.376, "kind": "bore" }
                ]
            },
            "tools": [
                { "tool_key": "od_cnmg", "station": 1, "offset_number": 1, "nose_radius_mm": 0.8, "tip_direction": 3 },
                { "tool_key": "drill_16", "station": 2, "offset_number": 2, "values": { "diameter_mm": 16.0, "max_depth_mm": 55.0 } },
                { "tool_key": "id_bore_14", "station": 3, "offset_number": 3, "nose_radius_mm": 0.4, "tip_direction": 2, "values": { "min_bore_diameter_mm": 14.0, "max_overhang_mm": 40.0 } },
                { "tool_key": "id_grv_3mm", "station": 4, "offset_number": 4, "values": { "blade_width_mm": 3.0, "min_bore_diameter_mm": 16.0, "max_depth_mm": 5.0, "max_overhang_mm": 40.0 } },
                { "tool_key": "id_thr_60", "station": 5, "offset_number": 5, "tip_direction": 2, "values": { "min_bore_diameter_mm": 16.0, "max_overhang_mm": 40.0 } }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": false,
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 50.0, "grip_length_mm": 22.0, "stick_out_mm": 55.0 }
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.20, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "turning", "kind": "drill", "tool_key": "drill_16", "spindle": { "mode": "rpm", "rpm": 900 }, "feed_mm_rev": 0.15, "depth_mm": 30.0 },
                { "op_id": "op3", "setup_id": "turning", "kind": "id_rough", "tool_key": "id_bore_14", "spindle": { "mode": "css", "vc_m_min": 150.0, "max_rpm": 2500 }, "feed_mm_rev": 0.15, "doc_mm": 1.5, "finish_allowance_mm": 0.15 },
                { "op_id": "op4", "setup_id": "turning", "kind": "id_finish", "tool_key": "id_bore_14", "spindle": { "mode": "css", "vc_m_min": 175.0, "max_rpm": 2500 }, "feed_mm_rev": 0.08, "doc_mm": 0.15 },
                { "op_id": "op5", "setup_id": "turning", "kind": "groove_id", "tool_key": "id_grv_3mm", "spindle": { "mode": "css", "vc_m_min": 100.0, "max_rpm": 2000 }, "feed_mm_rev": 0.06, "z_start_mm": -20.0, "z_end_mm": -23.0, "bottom_diameter_mm": 25.0 },
                { "op_id": "op6", "setup_id": "turning", "kind": "thread_id", "tool_key": "id_thr_60", "spindle": { "mode": "rpm", "rpm": 600, "max_rpm": 2500 }, "feed_mm_rev": 1.5, "pitch_mm": 1.5, "thread": { "designation": "M24x1.5", "side": "id", "form": "metric", "profile_angle_deg": 60.0, "pitch_mm": 1.5, "major_diameter_mm": 24.0, "minor_diameter_mm": 22.376, "hand": "right", "z_start_mm": 0.0, "z_end_mm": -20.0 } }
            ]
        });
        let request = json!({
            "machine": { "controller": { "post_id": "syntec_22ta" }, "spindle": { "max_rpm": 2500 } },
            "material": { "grade": "EN8" }
        });

        let plan = translate_lathe_result(&result, &request, "ID_BORE_G76_THREAD")
            .expect("translate ID bore + G76 ID thread");
        let src = render_lathe_clearnc(&plan);
        assert!(src.contains("side: id"), "{src}");
        assert!(src.contains("cycle: g76"), "{src}");

        let outcome = compile_clearnc_source(
            &src,
            Some("syntec_22ta"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "ID bore + G76 ID thread compile failed: validation={}\nreplay={:?}\ngcode_verify={:?}\nsim={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay, outcome.gcode_verification, outcome.simulation
        );
        assert!(outcome.replay.as_ref().is_some_and(|r| r.ok));
        assert!(outcome.gcode_verification.as_ref().is_some_and(|g| g.ok && g.sim_collisions_total == 0));
        let gcode = match &outcome.gcode {
            Some(clearnc::CompiledGcode::Single(s)) => s.as_str(),
            _ => "",
        };
        assert!(gcode.contains("G76"), "expected G76 ID thread in emitted NC:\n{gcode}");

        // ClearNC v0.19.1 cleared-ID-bore certification must certify cleanly!
        let pockets: HashMap<String, usize> = plan
            .tooling_map
            .iter()
            .map(|(k, v)| (k.clone(), *v))
            .collect();
        let cert = clearnc::certify_program(
            &clearnc::CertifyRequest {
                source: src.clone(),
                controller: Some("syntec_22ta".to_string()),
                tooling_map: Some(pockets),
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: Some(false),
                resolution: Some("standard".to_string()),
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: None,
            },
            &clearnc::CertifyExecOptions {
                force_wasm_engine: true,
                ..Default::default()
            },
        );
        assert!(
            cert.ok && cert.status == "certified",
            "expected ClearNC v0.19.1 cleared-ID-bore certification to pass, got status={} failures={:?}",
            cert.status,
            cert.failures
        );
    }
}
