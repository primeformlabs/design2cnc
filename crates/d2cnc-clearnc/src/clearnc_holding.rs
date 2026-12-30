//! Holding check of a compiled ClearNC milling program (`design2cnc check-holding`).
//!
//! For every cutting feature (ClearNC operation) it works out, along the real tool path, the
//! force the cut puts on the workpiece and checks it against the clamps that are on the part at
//! that moment (ClearNC's clamp stages: `installed_at_segment` / `released_at_segment`).
//!
//! Force: per-edge Kienzle (`Ft = kc1.1 * b * h^(1-mc)`, `h = fz * sin(phi) * sin(kappa)`), with
//! the engaged edges found by probing the in-process stock height field that ClearNC hands over
//! (`simulation.setups[].mill.initial_z_b64`), carved segment by segment as the program runs.
//! Feed per tooth and spindle speed come from `process_health.ops` (same source line).
//!
//! Holding: rigid part on the table, strap/toe clamps pressing down at their pad on the part.
//! Checks per sample point, each with the safety factor:
//! - `sliding`:  |Fxy| <= mu_top * sum N + mu_table * (sum N + W + Fz_down - Fz_up)
//! - `twisting`: combined force + moment about the clamp centre (elliptic limit surface,
//!               (F/Fmax)^2 + (M/Mmax)^2 <= 1), M includes the spindle torque.
//! - `tipping`:  side force at the cut height and any lift, about the bottom edge it pushes toward,
//!               against the clamp forces and weight at their lever arms.
//! - `lift`:     upward pull of the cut against clamp forces + weight.
//! The clamp force each clamp would need for the check to pass is reported as well.

use serde_json::{json, Value};
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct HoldingOptions {
    /// Clamp force of one strap / toe clamp at the part (kN). ClearNC has no clamp force.
    pub strap_kn: f64,
    /// Vise clamp force (kN), for `hard_jaws` / `soft_jaws` setups.
    pub vise_kn: f64,
    /// Static friction, clamp pad and table / parallels.
    pub friction: f64,
    /// Safety factor on the cutting force.
    pub safety_factor: f64,
    /// Ratio of radial (thrust) to tangential edge force.
    pub radial_ratio: f64,
    /// Ratio of axial to tangential edge force for end mills (helix pull). Face mills push down.
    pub axial_ratio: f64,
    /// Lead angle kappa of face mill inserts (deg).
    pub face_kappa_deg: f64,
    /// Spindle turns sampled per position (edges are stepped through one tooth pitch).
    pub angle_steps: usize,
}

impl Default for HoldingOptions {
    fn default() -> Self {
        // strap 10 kN and friction 0.15 / SF 2.5 are design2cnc's own holding defaults
        // (milling_holding_force::ASSUMED_STRAP_FORCE_N, milling_placement holding_*).
        HoldingOptions {
            strap_kn: 10.0,
            vise_kn: 20.0,
            friction: 0.15,
            safety_factor: 2.5,
            radial_ratio: 0.4,
            axial_ratio: 0.3,
            face_kappa_deg: 90.0,
            angle_steps: 12,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Mat {
    kc1: f64,
    mc: f64,
    rho: f64, // kg/m^3
}

fn material(family: &str, input: &str) -> (Mat, String) {
    let t = format!("{} {}", family, input).to_lowercase();
    let pick = |n: &str, kc1, mc, rho| (Mat { kc1, mc, rho }, n.to_string());
    if t.contains("stainless") || t.contains("sus") || t.contains("304") || t.contains("316") {
        pick("stainless steel", 2000.0, 0.21, 7930.0)
    } else if t.contains("alumin") || t.contains("6061") || t.contains("7075") {
        pick("aluminium", 700.0, 0.25, 2700.0)
    } else if t.contains("titan") {
        pick("titanium", 1400.0, 0.23, 4430.0)
    } else if t.contains("cast") {
        pick("cast iron", 1100.0, 0.28, 7200.0)
    } else if t.contains("brass") || t.contains("bronze") || t.contains("copper") {
        pick("copper alloy", 780.0, 0.18, 8500.0)
    } else if t.contains("plastic") || t.contains("pom") || t.contains("nylon") {
        pick("plastic", 150.0, 0.2, 1400.0)
    } else if t.contains("alloy") || t.contains("4140") || t.contains("en24") || t.contains("tool") {
        pick("alloy steel", 2100.0, 0.25, 7850.0)
    } else {
        pick("carbon steel", 1700.0, 0.25, 7850.0)
    }
}

fn b64decode(s: &str) -> Vec<u8> {
    let mut map = [255u8; 256];
    for (i, c) in b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/".iter().enumerate() {
        map[*c as usize] = i as u8;
    }
    let mut out = Vec::with_capacity(s.len() * 3 / 4);
    let (mut buf, mut bits) = (0u32, 0u32);
    for &c in s.as_bytes() {
        let v = map[c as usize];
        if v == 255 {
            continue;
        }
        buf = (buf << 6) | v as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((buf >> bits) as u8);
        }
    }
    out
}

/// Stock top-surface height field (work coordinates, mm).
struct Field {
    z: Vec<f64>,
    nx: usize,
    ny: usize,
    x0: f64,
    y0: f64,
    dx: f64,
    dy: f64,
    zmin: f64,
}

impl Field {
    fn from_mill(mill: &Value) -> Option<Field> {
        let nx = mill.get("nx")?.as_u64()? as usize;
        let ny = mill.get("ny")?.as_u64()? as usize;
        let smin = mill.get("stock_min")?.as_array()?;
        let smax = mill.get("stock_max")?.as_array()?;
        let f = |a: &Vec<Value>, i: usize| a.get(i).and_then(Value::as_f64).unwrap_or(0.0);
        let scale = mill.get("height_scale").and_then(Value::as_f64).unwrap_or(0.01);
        let raw = b64decode(mill.get("initial_z_b64")?.as_str()?);
        if raw.len() < nx * ny * 2 {
            return None;
        }
        let z = (0..nx * ny)
            .map(|k| i16::from_le_bytes([raw[2 * k], raw[2 * k + 1]]) as f64 * scale)
            .collect();
        let (x0, y0, x1, y1) = (f(smin, 0), f(smin, 1), f(smax, 0), f(smax, 1));
        Some(Field {
            z,
            nx,
            ny,
            x0,
            y0,
            dx: (x1 - x0) / nx as f64,
            dy: (y1 - y0) / ny as f64,
            zmin: f(smin, 2),
        })
    }
    fn at(&self, x: f64, y: f64) -> f64 {
        let i = ((x - self.x0) / self.dx).floor();
        let j = ((y - self.y0) / self.dy).floor();
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            return f64::NEG_INFINITY;
        }
        self.z[j as usize * self.nx + i as usize]
    }
    /// Highest stock top within radius r of (x, y) (bounding square), or -inf off the stock.
    fn zmax_near(&self, x: f64, y: f64, r: f64) -> f64 {
        let i0 = (((x - r) - self.x0) / self.dx).floor().max(0.0) as usize;
        let i1 = ((((x + r) - self.x0) / self.dx).ceil().max(0.0) as usize).min(self.nx);
        let j0 = (((y - r) - self.y0) / self.dy).floor().max(0.0) as usize;
        let j1 = ((((y + r) - self.y0) / self.dy).ceil().max(0.0) as usize).min(self.ny);
        let mut m = f64::NEG_INFINITY;
        for j in j0..j1 {
            for i in i0..i1 {
                m = m.max(self.z[j * self.nx + i]);
            }
        }
        m
    }
    /// Flat-bottom disc of radius r down to z at (x, y).
    fn carve(&mut self, x: f64, y: f64, r: f64, z: f64) {
        let i0 = (((x - r) - self.x0) / self.dx).floor().max(0.0) as usize;
        let i1 = ((((x + r) - self.x0) / self.dx).ceil().max(0.0) as usize).min(self.nx);
        let j0 = (((y - r) - self.y0) / self.dy).floor().max(0.0) as usize;
        let j1 = ((((y + r) - self.y0) / self.dy).ceil().max(0.0) as usize).min(self.ny);
        for j in j0..j1 {
            let cy = self.y0 + (j as f64 + 0.5) * self.dy;
            for i in i0..i1 {
                let cx = self.x0 + (i as f64 + 0.5) * self.dx;
                if (cx - x).powi(2) + (cy - y).powi(2) <= r * r {
                    let k = j * self.nx + i;
                    if self.z[k] > z {
                        self.z[k] = z;
                    }
                }
            }
        }
    }
    fn weight_n(&self, rho: f64) -> (f64, f64, f64) {
        let (mut v, mut mx, mut my) = (0.0, 0.0, 0.0);
        for j in 0..self.ny {
            for i in 0..self.nx {
                let h = (self.z[j * self.nx + i] - self.zmin).max(0.0) * self.dx * self.dy;
                v += h;
                mx += h * (self.x0 + (i as f64 + 0.5) * self.dx);
                my += h * (self.y0 + (j as f64 + 0.5) * self.dy);
            }
        }
        let w = v * 1e-9 * rho * 9.81;
        if v > 0.0 {
            (w, mx / v, my / v)
        } else {
            (0.0, 0.0, 0.0)
        }
    }
}

#[derive(Clone, Debug)]
struct Clamp {
    name: String,
    px: f64,
    py: f64,
    installed: Option<u64>,
    released: Option<u64>,
}

impl Clamp {
    fn active(&self, seg: u64) -> bool {
        self.installed.map_or(true, |s| seg >= s) && self.released.map_or(true, |s| seg < s)
    }
}

#[derive(Clone, Copy, Default, Debug)]
struct Load {
    fx: f64,
    fy: f64,
    fz: f64, // + up (pulls the part off the table)
    torque: f64, // N m, about +Z on the part
}

/// Peak loads of the cut at one tool position, over one tooth pitch.
#[allow(clippy::too_many_arguments)]
fn cut_load(
    field: &Field,
    kind: &str,
    dia: f64,
    flutes: usize,
    fz_mm: f64,
    tip: (f64, f64, f64),
    dir: (f64, f64),
    mat: Mat,
    o: &HoldingOptions,
) -> Vec<Load> {
    let r = dia / 2.0;
    let face = kind == "face_mill";
    let kappa = if face { o.face_kappa_deg.to_radians() } else { PI / 2.0 };
    // probe just inside the cutting circle: material there that is still above the tip is what
    // the edge is about to cut (material already swept by earlier moves has been carved away)
    let probe_r = (r - field.dx.max(field.dy) * 0.75).max(r * 0.5);
    let n = o.angle_steps.max(1);
    let pitch = 2.0 * PI / flutes.max(1) as f64;
    let mut out = Vec::with_capacity(n);
    for s in 0..n {
        let mut l = Load::default();
        for e in 0..flutes.max(1) {
            // clockwise spindle (M03) seen from above: edge angle decreases with time
            let th = -(s as f64 / n as f64) * pitch + e as f64 * pitch;
            let (ux, uy) = (th.cos(), th.sin());
            let along = ux * dir.0 + uy * dir.1; // >0: edge on the side the tool moves into
            if along <= 0.0 {
                continue;
            }
            let top = field.at(tip.0 + probe_r * ux, tip.1 + probe_r * uy);
            let ap = top - tip.2;
            if ap <= 0.005 {
                continue;
            }
            let ap = if face { ap.min(12.0) } else { ap.min(dia * 3.0) };
            let h = (fz_mm * along * kappa.sin()).max(0.0);
            if h <= 1e-5 {
                continue;
            }
            let b = ap / kappa.sin();
            let ft = mat.kc1 * b * h.powf(1.0 - mat.mc);
            let fr = o.radial_ratio * ft;
            // cutting velocity of a CW edge at angle th: (sin th, -cos th); force on the part
            // is along the edge velocity (tangential) and outward from the tool (radial).
            let (vx, vy) = (th.sin(), -th.cos());
            l.fx += ft * vx + fr * kappa.sin() * ux;
            l.fy += ft * vy + fr * kappa.sin() * uy;
            l.fz += if face {
                -(fr * kappa.cos() + o.axial_ratio * ft) // face mills push the part down
            } else {
                o.axial_ratio * ft // right-hand helix pulls the part up
            };
            l.torque += -ft * r / 1000.0; // CW spindle turns the part clockwise
        }
        out.push(l);
    }
    out
}

#[derive(Clone, Debug, Default)]
struct CheckAcc {
    util: f64,
    need_kn: f64,
    at: [f64; 3],
    seg: u64,
}

impl CheckAcc {
    fn put(&mut self, util: f64, need_kn: f64, at: [f64; 3], seg: u64) {
        if util > self.util {
            self.util = util;
            self.at = at;
            self.seg = seg;
        }
        if need_kn > self.need_kn {
            self.need_kn = need_kn;
        }
    }
}

#[derive(Clone, Debug, Default)]
struct OpAcc {
    setup: usize,
    setup_title: String,
    step_title: String,
    op_kind: String,
    tool: String,
    line: i64,
    rpm: f64,
    fz: f64,
    samples: usize,
    cutting: usize,
    max_fxy: f64,
    max_down: f64,
    max_up: f64,
    max_torque: f64,
    clamps: Vec<String>,
    no_clamp: usize,
    pins_only: usize,
    slide: CheckAcc,
    twist: CheckAcc,
    tip: CheckAcc,
    lift: CheckAcc,
}

fn num(v: Option<&Value>) -> Option<f64> {
    v.and_then(Value::as_f64)
}

fn xyz(v: Option<&Value>) -> Option<[f64; 3]> {
    let a = v?.as_array()?;
    Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?])
}

/// Run the holding check over a compiled ClearNC result (`serde_json::to_value(CompileResult)`).
pub fn check_holding(compiled: &Value, o: &HoldingOptions) -> Value {
    let ph = compiled.get("process_health");
    let fam = ph.and_then(|p| p.get("material_family")).and_then(Value::as_str).unwrap_or("");
    let inp = ph.and_then(|p| p.get("material_input")).and_then(Value::as_str).unwrap_or("");
    let (mat, mat_name) = material(fam, inp);
    let ph_ops: Vec<&Value> =
        ph.and_then(|p| p.get("ops")).and_then(Value::as_array).map(|a| a.iter().collect()).unwrap_or_default();
    let feed_for = |setup: usize, line: i64| -> (f64, f64, f64) {
        for op in &ph_ops {
            if op.get("setup_index").and_then(Value::as_u64) == Some(setup as u64)
                && op.get("source_line").and_then(Value::as_i64) == Some(line)
            {
                let rpm = num(op.pointer("/speed/actual_rpm")).unwrap_or(0.0);
                let fz = num(op.pointer("/feed/actual_fz_mm_tooth")).unwrap_or(0.0);
                let vf = if op.pointer("/feed/prog_unit").and_then(Value::as_str) == Some("mm/min") {
                    num(op.pointer("/feed/prog_value")).unwrap_or(0.0)
                } else {
                    0.0
                };
                return (rpm, fz, vf);
            }
        }
        (0.0, 0.0, 0.0)
    };

    let mut ops_out: Vec<Value> = vec![];
    let mut setups_out: Vec<Value> = vec![];
    let mut worst = 0.0f64;
    let sim_setups = compiled.pointer("/simulation/setups").and_then(Value::as_array).cloned().unwrap_or_default();
    for s in &sim_setups {
        let setup_idx = s.get("setup_index").and_then(Value::as_u64).unwrap_or(0) as usize;
        let title = s.get("title").and_then(Value::as_str).unwrap_or("").to_string();
        let Some(mill) = s.get("mill") else { continue };
        let Some(mut field) = Field::from_mill(mill) else { continue };
        let wh_type = mill.get("workholding_type").and_then(Value::as_str).unwrap_or("").to_string();
        let is_vise = wh_type.contains("jaw") || wh_type.contains("vise");
        let mut bounds = [field.x0, field.x0 + field.dx * field.nx as f64, field.y0, field.y0 + field.dy * field.ny as f64];
        let mut clamps: Vec<Clamp> = vec![];
        let mut clamp_items = mill.get("clamps").and_then(Value::as_array).cloned().unwrap_or_default();
        // toe (edge) clamps: modelled like straps pressing on their pad (they also push the part
        // against the opposite stop, which only adds holding)
        clamp_items.extend(mill.get("toe_clamps").and_then(Value::as_array).cloned().unwrap_or_default());
        let form_fit = wh_type == "dowel_subplate";
        for c in clamp_items {
            if let Some(b) = c.get("workpiece_bounds").and_then(Value::as_array) {
                if b.len() == 4 {
                    for k in 0..4 {
                        bounds[k] = b[k].as_f64().unwrap_or(bounds[k]);
                    }
                }
            }
            let g = |k: &str| num(c.get(k)).unwrap_or(0.0);
            // pad = the part of the clamp footprint that lies on the workpiece
            let (x0, x1) = (g("x_min").max(bounds[0]), g("x_max").min(bounds[1]));
            let (y0, y1) = (g("y_min").max(bounds[2]), g("y_max").min(bounds[3]));
            let (px, py) = if x1 > x0 && y1 > y0 {
                ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
            } else {
                ((g("x_min") + g("x_max")) / 2.0, (g("y_min") + g("y_max")) / 2.0)
            };
            clamps.push(Clamp {
                name: c.get("name").and_then(Value::as_str).unwrap_or("clamp").to_string(),
                px,
                py,
                installed: c.get("installed_at_segment").and_then(Value::as_u64),
                released: c.get("released_at_segment").and_then(Value::as_u64),
            });
        }
        let tools = s.get("tools").cloned().unwrap_or(Value::Null);
        let segs = s.get("segments").and_then(Value::as_array).cloned().unwrap_or_default();
        let part_bottom = field.zmin;
        let mut per_op: Vec<OpAcc> = vec![];
        let mut key_of: std::collections::HashMap<(i64, String, String), usize> = Default::default();
        let (mut w, mut gx, mut gy) = field.weight_n(mat.rho);
        let start_weight = w;
        let mut since_weight = 0usize;
        for seg in &segs {
            let kind = seg.get("kind").and_then(Value::as_str).unwrap_or("");
            if !matches!(kind, "cut" | "linear" | "arc_cw" | "arc_ccw" | "drill") {
                continue;
            }
            let idx = seg.get("index").and_then(Value::as_u64).unwrap_or(0);
            let op_kind = seg.get("op_kind").and_then(Value::as_str).unwrap_or("").to_string();
            let tool_name = seg.get("tool_name").and_then(Value::as_str).unwrap_or("").to_string();
            let line = seg.get("source_line").and_then(Value::as_i64).unwrap_or(0);
            let (Some(a), Some(b)) = (xyz(seg.get("from")), xyz(seg.get("to"))) else { continue };
            let t = tools.get(&tool_name);
            let dia = t.and_then(|t| num(t.get("dia_mm"))).unwrap_or(10.0);
            let ttype = t.and_then(|t| t.get("tool_type")).and_then(Value::as_str).unwrap_or("");
            let flutes = t.and_then(|t| t.get("flutes")).and_then(Value::as_u64).unwrap_or(if ttype.contains("drill") { 2 } else { 4 }) as usize;
            let step_t = seg.get("step_title").and_then(Value::as_str).unwrap_or("").to_string();
            let key = (line, op_kind.clone(), step_t);
            let oi = *key_of.entry(key).or_insert_with(|| {
                let (rpm, mut fz, vf) = feed_for(setup_idx, line);
                if fz <= 0.0 && rpm > 0.0 && vf > 0.0 {
                    fz = vf / rpm / flutes.max(1) as f64; // drills: feed per lip
                }
                per_op.push(OpAcc {
                    setup: setup_idx,
                    setup_title: title.clone(),
                    step_title: seg.get("step_title").and_then(Value::as_str).unwrap_or("").to_string(),
                    op_kind: op_kind.clone(),
                    tool: tool_name.clone(),
                    line,
                    rpm,
                    fz,
                    ..Default::default()
                });
                per_op.len() - 1
            });
            let op = &mut per_op[oi];
            // sample points along the segment (arcs as chords through the arc centre)
            let mut pts: Vec<[f64; 3]> = vec![];
            let len_xy = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            if kind.starts_with("arc") {
                if let (Some(c), Some(sw)) = (xyz(seg.get("arc_center")), num(seg.get("arc_sweep_rad"))) {
                    let r0 = ((a[0] - c[0]).powi(2) + (a[1] - c[1]).powi(2)).sqrt();
                    let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
                    let sgn = if kind == "arc_cw" { -1.0 } else { 1.0 };
                    let n = ((r0 * sw.abs()) / (dia / 4.0).max(1.0)).ceil().max(1.0) as usize;
                    for k in 1..=n {
                        let f = k as f64 / n as f64;
                        let ang = a0 + sgn * sw.abs() * f;
                        pts.push([c[0] + r0 * ang.cos(), c[1] + r0 * ang.sin(), a[2] + (b[2] - a[2]) * f]);
                    }
                }
            }
            if pts.is_empty() {
                let n = (len_xy / (dia / 4.0).max(1.0)).ceil().max(1.0) as usize;
                for k in 1..=n {
                    let f = k as f64 / n as f64;
                    pts.push([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f]);
                }
            }
            let active: Vec<&Clamp> = clamps.iter().filter(|c| c.active(idx)).collect();
            for c in &active {
                if !op.clamps.contains(&c.name) {
                    op.clamps.push(c.name.clone());
                }
            }
            let mut prev = a;
            for p in pts {
                let (ddx, ddy) = (p[0] - prev[0], p[1] - prev[1]);
                let dl = (ddx * ddx + ddy * ddy).sqrt();
                op.samples += 1;
                let loads: Vec<Load> = if kind == "drill" || dl < 1e-6 {
                    // plunge / drill: thrust ~ 0.5 * kc * (d/2) * f * sin(kappa_drill), torque from kc
                    let top = field.at(p[0], p[1]);
                    if top > p[2] + 0.005 && op.fz > 0.0 {
                        let f_rev = op.fz * flutes as f64;
                        let fc = mat.kc1 * (dia / 2.0) * (f_rev / 2.0) * (f_rev / 2.0).powf(-mat.mc);
                        let thrust = 0.6 * fc;
                        vec![Load { fx: 0.0, fy: 0.0, fz: -thrust, torque: -(fc * dia / 4.0) / 1000.0 }]
                    } else {
                        vec![]
                    }
                } else {
                    cut_load(&field, &op_kind, dia, flutes, op.fz, (p[0], p[1], p[2]), (ddx / dl, ddy / dl), mat, o)
                };
                let hit = loads.iter().any(|l| l.fx.abs() + l.fy.abs() + l.fz.abs() > 1e-3);
                if hit {
                    op.cutting += 1;
                    if active.is_empty() && !is_vise && !form_fit {
                        op.no_clamp += 1;
                    }
                    if active.is_empty() && form_fit {
                        op.pins_only += 1;
                    }
                }
                for l in loads.iter().filter(|_| !form_fit || !active.is_empty()) {
                    let fxy = (l.fx * l.fx + l.fy * l.fy).sqrt();
                    if fxy + l.fz.abs() < 1e-3 {
                        continue;
                    }
                    op.max_fxy = op.max_fxy.max(fxy);
                    op.max_down = op.max_down.max(-l.fz);
                    op.max_up = op.max_up.max(l.fz);
                    op.max_torque = op.max_torque.max(l.torque.abs());
                    let sf = o.safety_factor;
                    let mu = o.friction;
                    let up = l.fz.max(0.0);
                    let down = (-l.fz).max(0.0);
                    // ---- holding elements
                    let (pads, each_n): (Vec<(f64, f64)>, f64) = if is_vise {
                        // two jaws at the middle of the long faces; jaw force acts sideways, friction holds
                        let ylong = (bounds[1] - bounds[0]) >= (bounds[3] - bounds[2]);
                        let cx = (bounds[0] + bounds[1]) / 2.0;
                        let cy = (bounds[2] + bounds[3]) / 2.0;
                        let pads = if ylong { vec![(cx, bounds[2]), (cx, bounds[3])] } else { vec![(bounds[0], cy), (bounds[1], cy)] };
                        (pads, o.vise_kn * 1000.0)
                    } else {
                        (active.iter().map(|c| (c.px, c.py)).collect(), o.strap_kn * 1000.0)
                    };
                    let n_pads = pads.len() as f64;
                    let sum_n = if is_vise { each_n } else { each_n * n_pads };
                    // sliding
                    let cap_slide = |sum_n: f64| {
                        if is_vise {
                            2.0 * mu * sum_n + mu * (w + down - up).max(0.0)
                        } else {
                            mu * sum_n + mu * (sum_n + w + down - up).max(0.0)
                        }
                    };
                    let cap = cap_slide(sum_n);
                    let u_slide = if cap > 0.0 { sf * fxy / cap } else { f64::INFINITY };
                    let need_slide = if n_pads > 0.0 {
                        let per = if is_vise { 2.0 * mu } else { 2.0 * mu * n_pads };
                        ((sf * fxy - mu * (w + down - up).max(0.0)) / per).max(0.0) / 1000.0
                    } else {
                        f64::INFINITY
                    };
                    op.slide.put(u_slide, need_slide, p, idx);
                    // twisting about the centre of the holding pads
                    let (cx, cy) = if n_pads > 0.0 {
                        (pads.iter().map(|q| q.0).sum::<f64>() / n_pads, pads.iter().map(|q| q.1).sum::<f64>() / n_pads)
                    } else {
                        (gx, gy)
                    };
                    let mz = ((p[0] - cx) * l.fy - (p[1] - cy) * l.fx) / 1000.0 + l.torque; // N m
                    let arm_sum: f64 = pads.iter().map(|q| ((q.0 - cx).powi(2) + (q.1 - cy).powi(2)).sqrt()).sum::<f64>() / 1000.0;
                    let span = ((bounds[1] - bounds[0]).powi(2) + (bounds[3] - bounds[2]).powi(2)).sqrt() / 1000.0;
                    let per_n_m = if is_vise { 2.0 * mu * (arm_sum / n_pads.max(1.0)).max(span / 6.0) } else { 2.0 * mu * arm_sum.max(span / 6.0 * n_pads) };
                    let w_m = mu * (w + down - up).max(0.0) * span / 6.0;
                    let mcap = per_n_m * each_n + w_m;
                    let fcap = cap;
                    let u_twist = if fcap > 0.0 && mcap > 0.0 {
                        sf * ((fxy / fcap).powi(2) + (mz / mcap).powi(2)).sqrt()
                    } else {
                        f64::INFINITY
                    };
                    // clamp force for u = 1 (both caps scale ~ linearly with N): bisection
                    let need_twist = {
                        let util_at = |n: f64| {
                            let fc = cap_slide(if is_vise { n } else { n * n_pads });
                            let mc = per_n_m * n + w_m;
                            if fc <= 0.0 || mc <= 0.0 {
                                f64::INFINITY
                            } else {
                                sf * ((fxy / fc).powi(2) + (mz / mc).powi(2)).sqrt()
                            }
                        };
                        if n_pads == 0.0 {
                            f64::INFINITY
                        } else if util_at(0.0) <= 1.0 {
                            0.0
                        } else {
                            let (mut lo, mut hi) = (0.0, 1.0e6);
                            for _ in 0..60 {
                                let mid = (lo + hi) / 2.0;
                                if util_at(mid) > 1.0 { lo = mid } else { hi = mid }
                            }
                            hi / 1000.0
                        }
                    };
                    op.twist.put(u_twist, need_twist, p, idx);
                    // tipping about the bottom edge the side force pushes toward (straps only)
                    if !is_vise && fxy > 1e-6 {
                        let (ex, ey) = (l.fx / fxy, l.fy / fxy);
                        // support edge: furthest bottom point along (ex, ey)
                        let corners = [(bounds[0], bounds[2]), (bounds[1], bounds[2]), (bounds[0], bounds[3]), (bounds[1], bounds[3])];
                        let edge = corners.iter().map(|c| c.0 * ex + c.1 * ey).fold(f64::NEG_INFINITY, f64::max);
                        let arm = |x: f64, y: f64| (edge - (x * ex + y * ey)).max(0.0) / 1000.0;
                        let h = (p[2] - part_bottom).max(0.0) / 1000.0;
                        let over = sf * fxy * h;
                        let resist_n: f64 = pads.iter().map(|q| arm(q.0, q.1)).sum();
                        let resist_w = w * arm(gx, gy) + down * arm(p[0], p[1]);
                        let resist = resist_n * each_n + resist_w;
                        let u_tip = if resist > 0.0 { over / resist } else { f64::INFINITY };
                        let need_tip = if resist_n > 0.0 { ((over - resist_w) / resist_n).max(0.0) / 1000.0 } else { f64::INFINITY };
                        op.tip.put(u_tip, need_tip, p, idx);
                    }
                    // lift
                    if up > 0.0 {
                        let hold = if is_vise { 2.0 * mu * each_n + w } else { sum_n + w };
                        let u_lift = sf * up / hold.max(1e-9);
                        let need = if n_pads > 0.0 {
                            let per = if is_vise { 2.0 * mu } else { n_pads };
                            ((sf * up - w) / per).max(0.0) / 1000.0
                        } else {
                            f64::INFINITY
                        };
                        op.lift.put(u_lift, need, p, idx);
                    }
                }
                // remove the material this step cut
                // (the tool centre can be off the stock, e.g. outside profiles: carve anyway)
                if p[2] < field.zmax_near(p[0], p[1], dia / 2.0) {
                    field.carve(p[0], p[1], dia / 2.0, p[2]);
                    since_weight += 1;
                }
                prev = p;
            }
            if since_weight > 400 {
                let r = field.weight_n(mat.rho);
                w = r.0;
                gx = r.1;
                gy = r.2;
                since_weight = 0;
            }
        }
        for op in &per_op {
            if op.cutting == 0 {
                continue;
            }
            let check = |name: &str, c: &CheckAcc, holder: &str| -> Value {
                json!({
                    "check": name,
                    "utilisation": if c.util.is_finite() { json!((c.util * 100.0).round() / 100.0) } else { json!("no holding") },
                    "ok": c.util <= 1.0,
                    "needed_kn_per_clamp": if c.need_kn.is_finite() { json!((c.need_kn * 100.0).round() / 100.0) } else { Value::Null },
                    "holder": holder,
                    "worst_at": [ (c.at[0]*10.0).round()/10.0, (c.at[1]*10.0).round()/10.0, (c.at[2]*100.0).round()/100.0 ],
                    "worst_segment": c.seg,
                })
            };
            let holder = if is_vise { "vise".to_string() } else { format!("{} clamp(s)", op.clamps.len()) };
            let mut checks = vec![check("sliding", &op.slide, &holder), check("twisting", &op.twist, &holder)];
            if !is_vise {
                checks.push(check("tipping", &op.tip, &holder));
            }
            if op.max_up > 0.0 {
                checks.push(check("lift", &op.lift, &holder));
            }
            let u = [op.slide.util, op.twist.util, op.tip.util, op.lift.util].iter().cloned().fold(0.0, f64::max);
            worst = worst.max(u);
            let r1 = |v: f64| (v * 10.0).round() / 10.0;
            ops_out.push(json!({
                "setup": op.setup,
                "setup_title": op.setup_title,
                "step": op.step_title,
                "op_kind": op.op_kind,
                "line": op.line,
                "tool": op.tool,
                "rpm": op.rpm,
                "fz_mm": op.fz,
                "workholding": if is_vise { wh_type.clone() } else { wh_type.clone() },
                "active_clamps": op.clamps,
                "cutting_samples": op.cutting,
                "cutting_with_no_clamp": op.no_clamp,
                "pins_only_unchecked": op.pins_only,
                "peak_side_n": r1(op.max_fxy),
                "peak_down_n": r1(op.max_down),
                "peak_lift_n": r1(op.max_up),
                "peak_torque_nm": r1(op.max_torque),
                "worst_utilisation": if u.is_finite() { json!((u * 100.0).round() / 100.0) } else { json!("no holding") },
                "ok": u <= 1.0 && op.no_clamp == 0,
                "checks": checks,
            }));
        }
        setups_out.push(json!({
            "setup": setup_idx,
            "title": title,
            "workholding_type": wh_type,
            "clamps": clamps.iter().map(|c| json!({"name": c.name, "pad": [c.px, c.py], "installed_at_segment": c.installed, "released_at_segment": c.released})).collect::<Vec<_>>(),
            "part_weight_n": (start_weight * 10.0).round() / 10.0,
            "part_weight_after_n": (field.weight_n(mat.rho).0 * 10.0).round() / 10.0,
        }));
    }
    // ClearNC's own workholding findings (bite, over-air, overhang deflection, ...)
    let mut clearnc_findings = vec![];
    if let Some(diags) = compiled.pointer("/validation/diagnostics").and_then(Value::as_array) {
        for d in diags {
            let code = d.get("code").and_then(Value::as_str).unwrap_or("");
            if matches!(code, "CNC-M19" | "CNC-M20" | "CNC-M21" | "CNC-M22" | "CNC-M23" | "CNC-M24" | "CNC-SIM02") {
                clearnc_findings.push(json!({
                    "code": code,
                    "severity": d.get("severity"),
                    "message": d.get("message"),
                }));
            }
        }
    }
    let ok = ops_out.iter().all(|o| o["ok"].as_bool().unwrap_or(false));
    json!({
        "ok": ok,
        "worst_utilisation": if worst.is_finite() { json!((worst * 100.0).round() / 100.0) } else { json!("no holding") },
        "material": mat_name,
        "assumptions": {
            "strap_clamp_kn": o.strap_kn,
            "vise_kn": o.vise_kn,
            "friction": o.friction,
            "safety_factor": o.safety_factor,
            "kc1_n_mm2": mat.kc1,
            "mc": mat.mc,
            "radial_ratio": o.radial_ratio,
            "axial_ratio": o.axial_ratio,
            "face_kappa_deg": o.face_kappa_deg,
            "spindle": "M03 clockwise",
            "note": "ClearNC gives clamp positions and stages but no clamp force; strap force is assumed per clamp."
        },
        "setups": setups_out,
        "operations": ops_out,
        "clearnc_workholding_findings": clearnc_findings,
    })
}

/// `"[1A End Clamps 50mm - partial] Face ..."` -> `"1A"`.
fn stage_tag(step: &str) -> String {
    if let Some(rest) = step.strip_prefix('[') {
        if let Some(w) = rest.split_whitespace().next() {
            return w.trim_end_matches(']').chars().take(5).collect();
        }
    }
    "-".to_string()
}

/// Plain-text report of [`check_holding`].
pub fn holding_report_text(r: &Value) -> String {
    let mut s = String::new();
    let a = &r["assumptions"];
    s.push_str(&format!(
        "Holding check ({}): strap {} kN/clamp, friction {}, safety factor {}\n",
        r["material"].as_str().unwrap_or(""),
        a["strap_clamp_kn"], a["friction"], a["safety_factor"]
    ));
    for st in r["setups"].as_array().into_iter().flatten() {
        s.push_str(&format!("\n== Setup {}: {} ({}, part {} N)\n", st["setup"], st["title"].as_str().unwrap_or(""), st["workholding_type"].as_str().unwrap_or(""), st["part_weight_n"]));
        s.push_str("  line  stage  op               tool      clamps  side N  down N  lift N  T N·m  slide  twist  tip   lift  need kN  verdict\n");
        for op in r["operations"].as_array().into_iter().flatten().filter(|o| o["setup"] == st["setup"]) {
            let get = |name: &str| -> (String, f64) {
                for c in op["checks"].as_array().into_iter().flatten() {
                    if c["check"] == name {
                        let u = c["utilisation"].as_f64().map(|v| format!("{:.2}", v)).unwrap_or("none".into());
                        return (u, c["needed_kn_per_clamp"].as_f64().unwrap_or(0.0));
                    }
                }
                ("-".into(), 0.0)
            };
            let (us, ns) = get("sliding");
            let (ut, nt) = get("twisting");
            let (up, np) = get("tipping");
            let (ul, nl) = get("lift");
            let need = ns.max(nt).max(np).max(nl);
            let verdict = if op["pins_only_unchecked"].as_u64().unwrap_or(0) > 0 {
                "pins, not checked".to_string()
            } else if op["ok"].as_bool().unwrap_or(false) {
                "ok".to_string()
            } else if op["cutting_with_no_clamp"].as_u64().unwrap_or(0) > 0 {
                "NO CLAMP".to_string()
            } else {
                "MOVES".to_string()
            };
            s.push_str(&format!(
                "  {:>4}  {:<5}  {:<16} {:<9} {:>6}  {:>6.0}  {:>6.0}  {:>6.0}  {:>5.1}  {:>5}  {:>5}  {:>4}  {:>4}  {:>7.2}  {}\n",
                op["line"], stage_tag(op["step"].as_str().unwrap_or("")), op["op_kind"].as_str().unwrap_or(""), op["tool"].as_str().unwrap_or(""),
                op["active_clamps"].as_array().map(|a| a.len()).unwrap_or(0),
                op["peak_side_n"].as_f64().unwrap_or(0.0), op["peak_down_n"].as_f64().unwrap_or(0.0),
                op["peak_lift_n"].as_f64().unwrap_or(0.0), op["peak_torque_nm"].as_f64().unwrap_or(0.0),
                us, ut, up, ul, need, verdict
            ));
        }
    }
    let f = r["clearnc_workholding_findings"].as_array().cloned().unwrap_or_default();
    if !f.is_empty() {
        s.push_str("\nClearNC workholding findings:\n");
        for d in f {
            s.push_str(&format!("  {} {}: {}\n", d["code"].as_str().unwrap_or(""), d["severity"].as_str().unwrap_or(""), d["message"].as_str().unwrap_or("")));
        }
    }
    s.push_str(&format!(
        "\nWorst utilisation {} (1.00 = at the limit with the safety factor). {}\n",
        r["worst_utilisation"],
        if r["ok"].as_bool().unwrap_or(false) { "All features held." } else { "Some features are not held: see MOVES / NO CLAMP." }
    ));
    s
}
