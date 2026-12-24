//! 5-axis tool selection (`d2cnc-toolcat` + `d2cnc-milling-math::end_mill_rule`)
//! and cutting-data resolution (`d2cnc-milling-math::cutting_data`), validating
//! reach, flute length, neck relief, and holder clearance (`CNC-5X03`).

use std::collections::{BTreeMap, HashSet};

use d2cnc_milling_math::cutting_data::{resolve, ResolveOptions};
use d2cnc_milling_math::end_mill_rule::{fits, hole_reach, wall_reach};
use serde_json::{json, Value};

use crate::kinematics::r4;
use crate::types::{Mill5MachineSpec, Mill5PlanRequest, Mill5ToolCribEntry, Mill5ToolKind};

/// Resolved cutting parameters for a single operation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CuttingParams {
    pub rpm: u32,
    pub feed_mm_min: f64,
    pub plunge_feed_mm_min: f64,
    pub step_down_mm: f64,
    pub step_over_mm: f64,
}

/// Infer ISO material cutting group (`N`, `P`, `M`, `S`, `K`) from material name or explicit override.
pub fn infer_iso_group(material: &str, explicit_group: Option<&str>) -> &'static str {
    if let Some(g) = explicit_group {
        match g.trim().to_ascii_uppercase().as_str() {
            "N" => return "N",
            "P" => return "P",
            "M" => return "M",
            "S" => return "S",
            "K" => return "K",
            _ => {}
        }
    }
    let m = material.to_ascii_lowercase();
    if m.contains("alum")
        || m.contains("6061")
        || m.contains("7075")
        || m.contains("2024")
        || m.contains("5052")
        || m.contains("brass")
        || m.contains("copper")
        || m.contains("delrin")
        || m.contains("acetal")
        || m.contains("pom")
        || m.contains("peek")
        || m.contains("nylon")
    {
        "N"
    } else if m.contains("ti-")
        || m.contains("ti6")
        || m.contains("titan")
        || m.contains("inconel")
        || m.contains("hastelloy")
        || m.contains("waspaloy")
    {
        "S"
    } else if m.contains("stain")
        || m.contains("304")
        || m.contains("316")
        || m.contains("17-4")
        || m.contains("15-5")
        || m.contains("ss")
    {
        "M"
    } else if m.contains("cast iron") || m.contains("ductile") || m.contains("ggg") {
        "K"
    } else {
        "P"
    }
}

/// Canonical cutting speed `Vc` (m/min) and baseline chip load `fz` (mm/tooth) per ISO group.
fn baseline_vc_fz(iso_group: &str, kind: Mill5ToolKind, dia_mm: f64, finishing: bool) -> (f64, f64) {
    let d_scale = (dia_mm / 10.0).clamp(0.25, 1.8);
    let (vc_rough, fz_10) = match iso_group {
        "N" => (260.0, 0.065),
        "K" => (130.0, 0.055),
        "P" => (140.0, 0.050),
        "M" => (85.0, 0.038),
        "S" => (45.0, 0.028),
        _ => (140.0, 0.050),
    };
    let kind_vc = match kind {
        Mill5ToolKind::FaceMill => 1.15,
        Mill5ToolKind::BallEndMill => 1.10,
        Mill5ToolKind::ChamferMill => 1.05,
        Mill5ToolKind::SpotDrill => 0.55,
        Mill5ToolKind::TwistDrill => 0.45,
        _ => 1.0,
    };
    let finish_vc = if finishing { 1.15 } else { 1.0 };
    let finish_fz = if finishing { 0.72 } else { 1.0 };
    let vc = vc_rough * kind_vc * finish_vc;
    let fz = (fz_10 * d_scale * finish_fz).clamp(0.012, 0.16);
    (vc, fz)
}

/// Stateful 5-axis tool crib & selector backed by user tools + `d2cnc-toolcat`.
pub struct ToolLibrary {
    pub iso_group: &'static str,
    pub machine: Mill5MachineSpec,
    pool: Vec<Mill5ToolCribEntry>,
    used_ids: Vec<String>,
    used_set: HashSet<String>,
}

impl ToolLibrary {
    /// Build a tool library from `req.tools` plus standard `d2cnc-toolcat` tools when allowed.
    pub fn build(req: &Mill5PlanRequest) -> Self {
        let iso_group = infer_iso_group(&req.material, req.material_group.as_deref());
        let mut pool: Vec<Mill5ToolCribEntry> = Vec::new();
        let mut seen_ids: HashSet<String> = HashSet::new();

        for t in &req.tools {
            let mut normalized = t.clone();
            normalize_tool_geometry(&mut normalized);
            let id = make_unique_id(&normalized.id, &mut seen_ids);
            normalized.id = id;
            pool.push(normalized);
        }

        if !req.strict_owned_tools || pool.is_empty() {
            load_catalogue_tools(iso_group, &mut pool, &mut seen_ids);
            ensure_baseline_fallback_tools(&mut pool, &mut seen_ids);
        }

        Self {
            iso_group,
            machine: req.machine.clone(),
            pool,
            used_ids: Vec::new(),
            used_set: HashSet::new(),
        }
    }

    fn mark_used(&mut self, id: &str) {
        if self.used_set.insert(id.to_string()) {
            self.used_ids.push(id.to_string());
        }
    }

    /// Return only the tools actually referenced by planned operations, guaranteeing unique
    /// `pocket`, `h_offset`, and `d_offset` values even when mixing crib tools with explicit
    /// pockets and auto-selected catalogue tools (`pocket: None`).
    pub fn used_tools(&self) -> Vec<Mill5ToolCribEntry> {
        let by_id: BTreeMap<&str, &Mill5ToolCribEntry> =
            self.pool.iter().map(|t| (t.id.as_str(), t)).collect();

        // First pass: reserve all explicitly declared non-zero pockets from used crib tools.
        let mut claimed_pockets: HashSet<u32> = HashSet::new();
        for id in &self.used_ids {
            if let Some(t) = by_id.get(id.as_str()) {
                if let Some(p) = t.pocket.filter(|&p| p > 0) {
                    claimed_pockets.insert(p);
                }
            }
        }

        let mut assigned_pockets: HashSet<u32> = HashSet::new();
        let mut assigned_h: HashSet<u32> = HashSet::new();
        let mut assigned_d: HashSet<u32> = HashSet::new();
        let mut next_free: u32 = 1;
        let mut out = Vec::with_capacity(self.used_ids.len());

        for id in &self.used_ids {
            if let Some(t) = by_id.get(id.as_str()) {
                let mut entry = (*t).clone();
                let mut reassigned = false;
                let pocket = match entry.pocket.filter(|&p| p > 0) {
                    Some(p) if assigned_pockets.insert(p) => p,
                    _ => {
                        while claimed_pockets.contains(&next_free)
                            || assigned_pockets.contains(&next_free)
                        {
                            next_free += 1;
                        }
                        let p = next_free;
                        next_free += 1;
                        claimed_pockets.insert(p);
                        assigned_pockets.insert(p);
                        reassigned = true;
                        p
                    }
                };
                let h_off = match entry.h_offset.filter(|&h| h > 0 && !reassigned) {
                    Some(h) if assigned_h.insert(h) => h,
                    _ => {
                        assigned_h.insert(pocket);
                        pocket
                    }
                };
                let d_off = match entry.d_offset.filter(|&d| d > 0 && !reassigned) {
                    Some(d) if assigned_d.insert(d) => d,
                    _ => {
                        assigned_d.insert(pocket);
                        pocket
                    }
                };
                entry.pocket = Some(pocket);
                entry.h_offset = Some(h_off);
                entry.d_offset = Some(d_off);
                out.push(entry);
            }
        }
        out
    }

    /// Look up a tool in the pool by ID.
    pub fn get(&self, id: &str) -> Option<&Mill5ToolCribEntry> {
        self.pool.iter().find(|t| t.id == id)
    }

    /// Select a face mill (or largest flat end mill fallback) sized for `min_stock_xy_mm`.
    pub fn select_face_mill(&mut self, min_stock_xy_mm: f64) -> Option<Mill5ToolCribEntry> {
        let target_dia = (min_stock_xy_mm * 0.65).clamp(16.0, 63.0);
        let chosen = self
            .pool
            .iter()
            .filter(|t| t.kind == Mill5ToolKind::FaceMill && t.diameter_mm >= 16.0)
            .min_by(|a, b| {
                let ow_a = if a.owned { 0 } else { 1 };
                let ow_b = if b.owned { 0 } else { 1 };
                ow_a.cmp(&ow_b).then_with(|| {
                    (a.diameter_mm - target_dia)
                        .abs()
                        .total_cmp(&(b.diameter_mm - target_dia).abs())
                })
            })
            .or_else(|| {
                self.pool
                    .iter()
                    .filter(|t| {
                        matches!(
                            t.kind,
                            Mill5ToolKind::FlatEndMill | Mill5ToolKind::BullNoseEndMill
                        )
                    })
                    .max_by(|a, b| a.diameter_mm.total_cmp(&b.diameter_mm))
            })
            .cloned()?;
        self.mark_used(&chosen.id);
        Some(chosen)
    }

    /// Select a flat or bull-nose end mill that fits `max_dia_mm` and satisfies `wall_reach`/`reach` (`CNC-5X03`).
    pub fn select_flat_end_mill(
        &mut self,
        max_dia_mm: f64,
        wall_depth_mm: f64,
        total_depth_mm: f64,
        prefer_rough: bool,
    ) -> Option<Mill5ToolCribEntry> {
        let target_dia = if prefer_rough {
            max_dia_mm.clamp(3.0, 16.0)
        } else {
            max_dia_mm.clamp(2.0, 12.0)
        };
        let depth_req = total_depth_mm.max(wall_depth_mm).max(0.5);

        let mut candidates: Vec<&Mill5ToolCribEntry> = self
            .pool
            .iter()
            .filter(|t| {
                matches!(
                    t.kind,
                    Mill5ToolKind::FlatEndMill | Mill5ToolKind::BullNoseEndMill
                ) && t.diameter_mm <= max_dia_mm + 1e-6
                    && t.diameter_mm >= 1.0
                    && tool_fits_depth(t, wall_depth_mm, depth_req)
            })
            .collect();

        if candidates.is_empty() {
            // Relax wall_reach slightly to reach_mm (stepped cuts / relieved neck) while keeping diameter constraint.
            candidates = self
                .pool
                .iter()
                .filter(|t| {
                    matches!(
                        t.kind,
                        Mill5ToolKind::FlatEndMill | Mill5ToolKind::BullNoseEndMill
                    ) && t.diameter_mm <= max_dia_mm + 1e-6
                        && t.reach_mm + 0.05 >= depth_req
                })
                .collect();
        }

        let chosen = candidates
            .into_iter()
            .min_by(|a, b| {
                // Prefer already-used tool to minimize tool changes when diameter & reach fit cleanly.
                let used_a = if self.used_set.contains(&a.id) { 0 } else { 1 };
                let used_b = if self.used_set.contains(&b.id) { 0 } else { 1 };
                let own_a = if a.owned { 0 } else { 1 };
                let own_b = if b.owned { 0 } else { 1 };
                let stiff_a = (a.reach_mm / a.diameter_mm.max(0.5))
                    + 0.35 * (a.diameter_mm - target_dia).abs();
                let stiff_b = (b.reach_mm / b.diameter_mm.max(0.5))
                    + 0.35 * (b.diameter_mm - target_dia).abs();
                own_a
                    .cmp(&own_b)
                    .then_with(|| {
                        if (a.diameter_mm - b.diameter_mm).abs() <= 2.0 {
                            used_a.cmp(&used_b)
                        } else {
                            std::cmp::Ordering::Equal
                        }
                    })
                    .then_with(|| stiff_a.total_cmp(&stiff_b))
            })
            .cloned()?;
        self.mark_used(&chosen.id);
        Some(chosen)
    }

    /// Select a ball-nose end mill (preferring standard 2D stub, stepping up to 4D/6D long-neck when reach demands it).
    pub fn select_ball_end_mill(
        &mut self,
        target_dia_mm: f64,
        reach_needed_mm: f64,
    ) -> Option<Mill5ToolCribEntry> {
        let req_reach = reach_needed_mm.max(4.0);
        let mut candidates: Vec<&Mill5ToolCribEntry> = self
            .pool
            .iter()
            .filter(|t| t.kind == Mill5ToolKind::BallEndMill && t.reach_mm + 0.05 >= req_reach)
            .collect();
        if candidates.is_empty() {
            candidates = self
                .pool
                .iter()
                .filter(|t| t.kind == Mill5ToolKind::BallEndMill)
                .collect();
        }
        let chosen = candidates
            .into_iter()
            .min_by(|a, b| {
                let own_a = if a.owned { 0 } else { 1 };
                let own_b = if b.owned { 0 } else { 1 };
                let sc_a = (a.diameter_mm - target_dia_mm).abs()
                    + 0.15 * (a.reach_mm - req_reach).max(0.0);
                let sc_b = (b.diameter_mm - target_dia_mm).abs()
                    + 0.15 * (b.reach_mm - req_reach).max(0.0);
                own_a.cmp(&own_b).then_with(|| sc_a.total_cmp(&sc_b))
            })
            .cloned()?;
        self.mark_used(&chosen.id);
        Some(chosen)
    }

    /// Select a spot drill for a hole diameter.
    pub fn select_spot_drill(&mut self, hole_dia_mm: f64) -> Option<Mill5ToolCribEntry> {
        let min_dia = (hole_dia_mm * 0.6).clamp(4.0, 12.0);
        let chosen = self
            .pool
            .iter()
            .filter(|t| t.kind == Mill5ToolKind::SpotDrill)
            .min_by(|a, b| {
                let fit_a = if a.diameter_mm >= min_dia { 0 } else { 1 };
                let fit_b = if b.diameter_mm >= min_dia { 0 } else { 1 };
                fit_a
                    .cmp(&fit_b)
                    .then_with(|| a.diameter_mm.total_cmp(&b.diameter_mm))
            })
            .cloned()?;
        self.mark_used(&chosen.id);
        Some(chosen)
    }

    /// Select an exact-diameter twist drill (`|d - hole_dia| <= 0.15 mm`) with sufficient reach/flute length.
    pub fn select_twist_drill(
        &mut self,
        hole_dia_mm: f64,
        depth_mm: f64,
    ) -> Option<Mill5ToolCribEntry> {
        let chosen = self
            .pool
            .iter()
            .filter(|t| {
                t.kind == Mill5ToolKind::TwistDrill
                    && (t.diameter_mm - hole_dia_mm).abs() <= 0.15
                    && t.max_depth_mm.unwrap_or(t.flute_len_mm) + 0.05 >= depth_mm
                    && hole_reach(&tool_to_math_value(t)) + 0.05 >= depth_mm
            })
            .min_by(|a, b| {
                let own_a = if a.owned { 0 } else { 1 };
                let own_b = if b.owned { 0 } else { 1 };
                own_a
                    .cmp(&own_b)
                    .then_with(|| {
                        (a.diameter_mm - hole_dia_mm)
                            .abs()
                            .total_cmp(&(b.diameter_mm - hole_dia_mm).abs())
                    })
                    .then_with(|| a.flute_len_mm.total_cmp(&b.flute_len_mm))
            })
            .cloned()?;
        self.mark_used(&chosen.id);
        Some(chosen)
    }

    /// Select a chamfer mill for edge breaks.
    pub fn select_chamfer_mill(&mut self, chamfer_mm: f64) -> Option<Mill5ToolCribEntry> {
        let min_dia = (chamfer_mm * 3.0).clamp(4.0, 12.0);
        let chosen = self
            .pool
            .iter()
            .filter(|t| t.kind == Mill5ToolKind::ChamferMill && t.diameter_mm >= min_dia)
            .min_by(|a, b| a.diameter_mm.total_cmp(&b.diameter_mm))
            .or_else(|| {
                self.pool
                    .iter()
                    .find(|t| t.kind == Mill5ToolKind::ChamferMill)
            })
            .cloned()?;
        self.mark_used(&chosen.id);
        Some(chosen)
    }

    /// Resolve RPM, feed, plunge feed, step-down, and step-over via `d2cnc-milling-math::cutting_data::resolve`,
    /// clamped strictly to `self.machine` spindle and feed limits.
    pub fn resolve_cutting_params(
        &self,
        tool: &Mill5ToolCribEntry,
        ap_mm: f64,
        ae_mm: f64,
        finishing: bool,
    ) -> CuttingParams {
        let dia = tool.diameter_mm.max(0.5);
        let flutes = tool.flutes.max(1) as f64;
        let is_drill = matches!(
            tool.kind,
            Mill5ToolKind::TwistDrill | Mill5ToolKind::SpotDrill | Mill5ToolKind::CenterDrill
        );

        let machine_val = json!({
            "max_rpm": self.machine.max_rpm,
            "max_feed_mm_min": self.machine.max_feed_mm_min,
            "spindle_power_kw": self.machine.spindle_power_kw,
        });
        let tool_val = tool_to_math_value(tool);
        let (vc_base, fz_base) = baseline_vc_fz(self.iso_group, tool.kind, dia, finishing);

        let cutting_val = if is_drill {
            json!({
                "drill": {
                    "carbide": {
                        self.iso_group: {
                            "vc_m_min": vc_base,
                            "fz_mm": fz_base,
                            "f_rev_mm": fz_base * 2.0
                        }
                    }
                }
            })
        } else {
            json!({
                "end_mill": {
                    "carbide": {
                        self.iso_group: {
                            "vc_m_min": vc_base,
                            "fz_mm": fz_base
                        }
                    }
                },
                "indexable": {
                    "carbide": {
                        self.iso_group: {
                            "vc_m_min": vc_base,
                            "fz_mm": fz_base
                        }
                    }
                }
            })
        };

        let opts = ResolveOptions {
            operation: if is_drill { "drill" } else { "mill" },
            machine: Some(&machine_val),
            group: Some(self.iso_group),
            ae_mm: (!is_drill).then_some(ae_mm.max(0.1)),
            ap_mm: (!is_drill).then_some(ap_mm.max(0.1)),
            section_mm2: None,
            deflection_limit_mm: Some(if finishing { 0.025 } else { 0.05 }),
            tolerance_mm: None,
            reach_mm: Some(tool.reach_mm),
            chip_thinning: !finishing && !is_drill,
            finishing,
        };

        let (raw_rpm, raw_feed) = match resolve(Some(&tool_val), Some(&cutting_val), &opts) {
            Some(f) if f.rpm.is_finite() && f.feed_mm_min.is_finite() && f.rpm > 10.0 => {
                (f.rpm, f.feed_mm_min)
            }
            _ => {
                let rpm = (1000.0 * vc_base / (std::f64::consts::PI * dia))
                    .clamp(300.0, self.machine.max_rpm);
                let feed = (rpm * flutes * fz_base).clamp(40.0, self.machine.max_feed_mm_min);
                (rpm, feed)
            }
        };

        let max_rpm = self.machine.max_rpm.max(500.0);
        let max_feed = self.machine.max_feed_mm_min.max(200.0);
        let rpm = (raw_rpm.clamp(300.0, max_rpm) / 50.0).round() * 50.0;
        let rpm = rpm.clamp(300.0, max_rpm) as u32;
        let feed = raw_feed.clamp(40.0, max_feed);
        let plunge_feed = (feed * 0.35).clamp(30.0, (max_feed * 0.4).max(80.0));

        let step_down = ap_mm.clamp(0.25, (tool.flute_len_mm * 0.75).max(0.5));
        let step_over = ae_mm.clamp(0.2, (dia * 0.75).max(0.5));

        CuttingParams {
            rpm,
            feed_mm_min: r4(feed.round()),
            plunge_feed_mm_min: r4(plunge_feed.round()),
            step_down_mm: r4(step_down),
            step_over_mm: r4(step_over),
        }
    }
}

fn tool_to_math_value(t: &Mill5ToolCribEntry) -> Value {
    let cat = match t.kind {
        Mill5ToolKind::FaceMill => "face_mill",
        Mill5ToolKind::TwistDrill => "drill",
        Mill5ToolKind::SpotDrill | Mill5ToolKind::CenterDrill => "spot_drill",
        Mill5ToolKind::Reamer => "reamer",
        _ => "end_mill",
    };
    let mut obj = serde_json::Map::new();
    obj.insert("category".to_string(), json!(cat));
    obj.insert("diameter_mm".to_string(), json!(t.diameter_mm));
    obj.insert("flutes".to_string(), json!(t.flutes));
    obj.insert("flute_mm".to_string(), json!(t.flute_len_mm));
    obj.insert("flute_length_mm".to_string(), json!(t.flute_len_mm));
    obj.insert("reach_mm".to_string(), json!(t.reach_mm));
    obj.insert("stickout_mm".to_string(), json!(t.reach_mm));
    obj.insert("material".to_string(), json!(t.material));
    if let Some(n) = t.neck_dia_mm {
        obj.insert("neck_diameter_mm".to_string(), json!(n));
    }
    if let Some(nl) = t.neck_len_mm {
        obj.insert("neck_length_mm".to_string(), json!(nl));
    }
    if let Some(s) = t.shank_dia_mm {
        obj.insert("shank_diameter_mm".to_string(), json!(s));
    }
    Value::Object(obj)
}

fn tool_fits_depth(t: &Mill5ToolCribEntry, wall_depth_mm: f64, total_depth_mm: f64) -> bool {
    let v = tool_to_math_value(t);
    let wall = wall_depth_mm.max(0.0);
    let depth = total_depth_mm.max(wall);
    fits(&v, wall, Some(depth), None)
        && wall_reach(&v) + 0.05 >= wall
        && t.reach_mm + 0.05 >= depth
}

fn normalize_tool_geometry(t: &mut Mill5ToolCribEntry) {
    let dia = t.diameter_mm.max(0.5);
    t.diameter_mm = r4(dia);
    t.flutes = t.flutes.max(1);
    t.flute_len_mm = r4(t.flute_len_mm.max(dia * 1.2));
    t.reach_mm = r4(t.reach_mm.max(t.flute_len_mm + 4.0));
    let shank = t.shank_dia_mm.unwrap_or(dia.max(6.0));
    t.shank_dia_mm = Some(r4(shank));
    // CNC-5X03 stepped holder dimensions (must be realistic and non-zero for 3D sim).
    let holder_dia = t
        .holder_dia_mm
        .unwrap_or_else(|| (shank + 18.0).clamp(24.0, 50.0));
    let holder_len = t.holder_len_mm.unwrap_or(42.0).max(20.0);
    let gauge_len = t
        .gauge_len_mm
        .unwrap_or_else(|| t.reach_mm + holder_len + 8.0)
        .max(t.reach_mm + holder_len);
    t.holder_dia_mm = Some(r4(holder_dia));
    t.holder_len_mm = Some(r4(holder_len));
    t.gauge_len_mm = Some(r4(gauge_len));
    if matches!(t.kind, Mill5ToolKind::TwistDrill) {
        let md = t
            .max_depth_mm
            .unwrap_or((t.flute_len_mm * 0.92).max(dia * 2.0))
            .min(t.reach_mm);
        t.max_depth_mm = Some(r4(md));
    }
    if t.kind == Mill5ToolKind::BallEndMill {
        t.corner_rad_mm = Some(r4(0.5 * dia));
    }
}

fn sanitize_tool_id(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len() + 2);
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            out.push(ch.to_ascii_lowercase());
        } else if ch == '.' {
            out.push('p');
        } else {
            out.push('_');
        }
    }
    if out.is_empty() || !out.as_bytes()[0].is_ascii_alphabetic() {
        out.insert(0, 't');
    }
    out
}

fn make_unique_id(raw: &str, seen: &mut HashSet<String>) -> String {
    let base = sanitize_tool_id(raw);
    if seen.insert(base.clone()) {
        return base;
    }
    for n in 2..1000 {
        let cand = format!("{base}_{n}");
        if seen.insert(cand.clone()) {
            return cand;
        }
    }
    format!("{base}_x")
}

fn format_dia_slug(d: f64) -> String {
    let r = (d * 10.0).round() / 10.0;
    if (r - r.round()).abs() < 1e-6 {
        format!("{}", r.round() as i64)
    } else {
        format!("{r:.1}").replace('.', "p")
    }
}

/// Populate standard & long-neck tools from `d2cnc-toolcat`.
fn load_catalogue_tools(
    iso_group: &str,
    pool: &mut Vec<Mill5ToolCribEntry>,
    seen_ids: &mut HashSet<String>,
) {
    let cat = d2cnc_toolcat::catalogue();
    let Some(rows) = cat.get("rows").and_then(Value::as_array) else {
        return;
    };

    for row in rows {
        let fam = row.get("family").and_then(Value::as_str).unwrap_or("");
        let kind = match fam {
            "face_mill" => Mill5ToolKind::FaceMill,
            "end_mill" => Mill5ToolKind::FlatEndMill,
            "ball_end_mill" => Mill5ToolKind::BallEndMill,
            "twist_drill" => Mill5ToolKind::TwistDrill,
            "spot_drill" => Mill5ToolKind::SpotDrill,
            "chamfer_mill" => Mill5ToolKind::ChamferMill,
            _ => continue,
        };

        // Check ISO material group compatibility (default accept if groups absent or S fallback to M).
        let groups = row.get("material_groups").and_then(Value::as_array);
        let group_ok = match groups {
            None => true,
            Some(arr) if arr.is_empty() => true,
            Some(arr) => {
                let target = if iso_group == "S" { "M" } else { iso_group };
                arr.iter()
                    .any(|g| g.as_str() == Some(iso_group) || g.as_str() == Some(target))
            }
        };
        if !group_ok {
            continue;
        }

        let Some(p) = row.get("params").and_then(Value::as_object) else {
            continue;
        };
        let dia = p
            .get("diameter_mm")
            .or_else(|| p.get("cutting_diameter_mm"))
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        if dia <= 0.4 || dia > 125.0 {
            continue;
        }

        let flutes = p
            .get("flutes")
            .or_else(|| p.get("inserts"))
            .and_then(Value::as_u64)
            .unwrap_or(match kind {
                Mill5ToolKind::FaceMill => 5,
                Mill5ToolKind::BallEndMill
                | Mill5ToolKind::TwistDrill
                | Mill5ToolKind::SpotDrill => 2,
                _ => 3,
            }) as u32;
        let flute_len = p
            .get("flute_length_mm")
            .or_else(|| p.get("length_of_cut_mm"))
            .and_then(Value::as_f64)
            .unwrap_or_else(|| match kind {
                Mill5ToolKind::FaceMill => (dia * 0.25).clamp(6.0, 14.0),
                Mill5ToolKind::TwistDrill => (dia * 5.0).clamp(18.0, 90.0),
                Mill5ToolKind::BallEndMill => (dia * 2.25).clamp(6.0, 32.0),
                _ => (dia * 2.2).clamp(6.0, 36.0),
            });
        let reach = p
            .get("reach_mm")
            .and_then(Value::as_f64)
            .unwrap_or_else(|| flute_len + (dia * 0.8).clamp(6.0, 20.0));
        let shank_dia = p.get("shank_diameter_mm").and_then(Value::as_f64);
        let neck_dia = p.get("neck_diameter_mm").and_then(Value::as_f64);
        let neck_len = if neck_dia.is_some() {
            Some(reach)
        } else {
            None
        };
        let angle = p
            .get("point_angle_deg")
            .or_else(|| p.get("angle_deg"))
            .and_then(Value::as_f64);
        let center_cutting = p
            .get("centre_cutting")
            .or_else(|| p.get("center_cutting"))
            .and_then(Value::as_bool)
            .unwrap_or(kind != Mill5ToolKind::FaceMill);
        let cat_id = row.get("id").and_then(Value::as_str).map(String::from);

        let prefix = match kind {
            Mill5ToolKind::FaceMill => "fm",
            Mill5ToolKind::FlatEndMill => "em",
            Mill5ToolKind::BallEndMill => "bm",
            Mill5ToolKind::TwistDrill => "dr",
            Mill5ToolKind::SpotDrill => "sd",
            Mill5ToolKind::ChamferMill => "ch",
            _ => "tl",
        };
        let reach_tag = if reach > dia * 3.5 && matches!(kind, Mill5ToolKind::FlatEndMill | Mill5ToolKind::BallEndMill) {
            let mult = (reach / dia).round() as i64;
            format!("{prefix}{}_{}d", format_dia_slug(dia), mult)
        } else {
            format!("{prefix}{}", format_dia_slug(dia))
        };
        let id = make_unique_id(&reach_tag, seen_ids);

        let mut entry = Mill5ToolCribEntry {
            id,
            kind,
            diameter_mm: dia,
            flutes,
            flute_len_mm: flute_len,
            reach_mm: reach,
            shank_dia_mm: shank_dia,
            neck_dia_mm: neck_dia,
            neck_len_mm: neck_len,
            holder_dia_mm: None,
            holder_len_mm: None,
            gauge_len_mm: None,
            corner_rad_mm: p.get("corner_radius_mm").and_then(Value::as_f64),
            angle_deg: angle,
            center_cutting,
            max_depth_mm: (kind == Mill5ToolKind::TwistDrill)
                .then_some((flute_len * 0.92).max(dia * 2.0)),
            material: if kind == Mill5ToolKind::FaceMill {
                "indexable".to_string()
            } else {
                "carbide".to_string()
            },
            coolant_type: "flood".to_string(),
            pocket: None,
            h_offset: None,
            d_offset: None,
            catalog_id: cat_id,
            owned: false,
        };
        normalize_tool_geometry(&mut entry);
        pool.push(entry);
    }
}

/// Ensure at least one face mill, spot drill, chamfer mill, flat end mill, and ball end mill exist.
fn ensure_baseline_fallback_tools(
    pool: &mut Vec<Mill5ToolCribEntry>,
    seen_ids: &mut HashSet<String>,
) {
    let defaults = [
        (Mill5ToolKind::FaceMill, "fm50", 50.0, 5, 10.0, 42.0, None),
        (Mill5ToolKind::FlatEndMill, "em12_std", 12.0, 3, 28.0, 48.0, None),
        (Mill5ToolKind::FlatEndMill, "em8_std", 8.0, 3, 22.0, 40.0, None),
        (Mill5ToolKind::FlatEndMill, "em6_std", 6.0, 3, 18.0, 36.0, None),
        (Mill5ToolKind::FlatEndMill, "em4_std", 4.0, 3, 14.0, 28.0, None),
        (Mill5ToolKind::BallEndMill, "bm8_std", 8.0, 2, 18.0, 40.0, None),
        (Mill5ToolKind::BallEndMill, "bm6_std", 6.0, 2, 14.0, 36.0, None),
        (Mill5ToolKind::BallEndMill, "bm4_std", 4.0, 2, 10.0, 28.0, None),
        (Mill5ToolKind::SpotDrill, "sd10", 10.0, 2, 18.0, 36.0, Some(90.0)),
        (Mill5ToolKind::ChamferMill, "ch10", 10.0, 4, 12.0, 34.0, Some(90.0)),
    ];

    for (kind, slug, dia, flutes, fl, reach, angle) in defaults {
        let has_similar = pool
            .iter()
            .any(|t| t.kind == kind && (t.diameter_mm - dia).abs() < 1.5);
        if has_similar {
            continue;
        }
        let id = make_unique_id(slug, seen_ids);
        let mut entry = Mill5ToolCribEntry {
            id,
            kind,
            diameter_mm: dia,
            flutes,
            flute_len_mm: fl,
            reach_mm: reach,
            shank_dia_mm: Some(dia.min(20.0)),
            neck_dia_mm: None,
            neck_len_mm: None,
            holder_dia_mm: None,
            holder_len_mm: None,
            gauge_len_mm: None,
            corner_rad_mm: (kind == Mill5ToolKind::BallEndMill).then_some(dia * 0.5),
            angle_deg: angle,
            center_cutting: kind != Mill5ToolKind::FaceMill,
            max_depth_mm: None,
            material: if kind == Mill5ToolKind::FaceMill {
                "indexable".to_string()
            } else {
                "carbide".to_string()
            },
            coolant_type: "flood".to_string(),
            pocket: None,
            h_offset: None,
            d_offset: None,
            catalog_id: None,
            owned: false,
        };
        normalize_tool_geometry(&mut entry);
        pool.push(entry);
    }
}
