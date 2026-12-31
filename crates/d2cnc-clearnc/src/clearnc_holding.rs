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
//! Holding, each check with the safety factor:
//! - straps / toe clamps: `sliding`, `twisting` (force + moment about the clamp centre, elliptic
//!   limit surface, with the spindle torque), `tipping` about the bottom edges, `lift`. Every clamp
//!   presses with its own force: the program's `force_kn:` / `clamp_force_kn:`, else the option.
//! - vise: along the jaws friction holds, across them the jaws do; tipping out of the grip and lift
//!   use the grip height (`jaw_top_z`).
//! - dowel pins: the pins take side force and twisting (shear of the pin, bearing in the hole);
//!   only hold-down clamps and weight resist tipping and lift.
//!
//! Vibration: where the cut is over an unsupported span or overhang (between parallels, beyond the
//! jaws), the plate's first natural frequency against the tooth-pass frequency and its harmonics,
//! and the bending under the cut including resonance. Reported next to the holding verdict.

use crate::clearnc_contacts::{least_forces, load_factor, pin_grip, strap_grip, vise_grip, Case, Grip, Press};
use d2cnc_milling_cam::cutting_forces::{cutting_material, CuttingMaterial};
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
    /// Vise jaw width along X (mm).
    pub jaw_width_mm: f64,
    /// Shear stress a dowel pin may carry (MPa).
    pub pin_shear_mpa: f64,
    /// Damping ratio of the clamped part.
    pub damping: f64,
    /// Bending / vibration of the part under the tool that is still accepted (mm).
    pub vibration_limit_mm: f64,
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
            radial_ratio: 0.5,
            axial_ratio: 0.3,
            face_kappa_deg: 90.0,
            angle_steps: 12,
            jaw_width_mm: 150.0,
            pin_shear_mpa: 250.0,
            damping: 0.03,
            vibration_limit_mm: 0.05,
        }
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
    /// Greatest height above the bottom, near (x, y), of what is still there in `finished`.
    fn wall_near(&self, finished: &Field, x: f64, y: f64, r: f64) -> f64 {
        let mut m = 0.0f64;
        let n = 16;
        for ring in [0.5, 1.0] {
            for k in 0..n {
                let t = 2.0 * PI * k as f64 / n as f64;
                let (px, py) = (x + ring * r * t.cos(), y + ring * r * t.sin());
                if finished.at(px, py) - self.zmin > 0.5 {
                    m = m.max(self.at(px, py) - self.zmin);
                }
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
    force_n: f64,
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
    mat: &CuttingMaterial,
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

/// What holds the part at one moment.
enum Holder<'a> {
    Straps(&'a [&'a Clamp]),
    Vise { force_n: f64, x: (f64, f64), y: (f64, f64), z: (f64, f64) },
    Pins { pins: &'a [Pin], cap_n: &'a [f64], clamps: &'a [&'a Clamp] },
}

#[derive(Clone, Copy, Debug)]
struct Pin {
    x: f64,
    y: f64,
    dia: f64,
    height: f64,
}

/// The part: outline, underside, weight and centre of gravity.
#[derive(Clone, Copy)]
struct Part {
    bounds: [f64; 4],
    bottom: f64,
    w: f64,
    gx: f64,
    gy: f64,
}

const SLIDE: usize = 0;
const TWIST: usize = 1;
const TIP: usize = 2;
const LIFT: usize = 3;
const CONTACT: usize = 4;
const CHECKS: [&str; 5] = ["sliding", "twisting", "tipping", "lift", "contacts"];

fn ratio(need: f64, hold: f64) -> f64 {
    if need <= 1e-9 {
        0.0
    } else if hold > 0.0 {
        need / hold
    } else {
        f64::INFINITY
    }
}

/// Utilisation of the four checks (1 = at the limit, safety factor included) under load `l` at
/// `p`, with every clamp force multiplied by `k`.
fn utilisation(h: &Holder, part: &Part, l: &Load, p: [f64; 3], o: &HoldingOptions, k: f64) -> [f64; 5] {
    let (sf, mu) = (o.safety_factor, o.friction);
    let fxy = l.fx.hypot(l.fy);
    let (up, down) = (l.fz.max(0.0), (-l.fz).max(0.0));
    let b = part.bounds;
    let dead = (part.w + down - up).max(0.0); // presses the part on the table without clamps
    let span = (b[1] - b[0]).hypot(b[3] - b[2]) / 1000.0;
    let mut u = [0.0; 5]; // the contacts are balanced apart: `contact_figures`
    // tipping about the bottom edge the side force pushes toward
    let tip_over = |clamps: &[&Clamp]| {
        if fxy < 1e-6 {
            return 0.0;
        }
        let (ex, ey) = (l.fx / fxy, l.fy / fxy);
        let edge = (if ex > 0.0 { b[1] } else { b[0] }) * ex + (if ey > 0.0 { b[3] } else { b[2] }) * ey;
        let arm = |x: f64, y: f64| (edge - (x * ex + y * ey)).max(0.0) / 1000.0;
        let height = (p[2] - part.bottom).max(0.0) / 1000.0;
        let hold = clamps.iter().map(|c| k * c.force_n * arm(c.px, c.py)).sum::<f64>()
            + part.w * arm(part.gx, part.gy)
            + down * arm(p[0], p[1]);
        ratio(sf * (fxy * height + up * arm(p[0], p[1])), hold)
    };
    match h {
        Holder::Straps(clamps) => {
            let sum: f64 = clamps.iter().map(|c| k * c.force_n).sum();
            let cap = if clamps.is_empty() { 0.0 } else { 2.0 * mu * sum + mu * (part.w + down - up).max(-sum) };
            u[SLIDE] = ratio(sf * fxy, cap);
            let n = clamps.len().max(1) as f64;
            let cx = clamps.iter().map(|c| c.px).sum::<f64>() / n;
            let cy = clamps.iter().map(|c| c.py).sum::<f64>() / n;
            let mz = ((p[0] - cx) * l.fy - (p[1] - cy) * l.fx) / 1000.0 + l.torque;
            // friction moment of the pads, at least that of pressure spread over the part
            let pads: f64 = clamps
                .iter()
                .map(|c| k * c.force_n * ((c.px - cx).hypot(c.py - cy) / 1000.0).max(span / 6.0))
                .sum();
            let mcap = 2.0 * mu * pads + mu * dead * span / 6.0;
            u[TWIST] = if clamps.is_empty() {
                f64::INFINITY
            } else {
                ratio(sf * fxy, cap).hypot(ratio(sf * mz.abs(), mcap))
            };
            u[TIP] = tip_over(clamps);
            u[LIFT] = ratio(sf * up, sum + part.w);
        }
        Holder::Vise { force_n, x, y, z } => {
            let n = k * force_n;
            let along = ratio(sf * l.fx.abs(), 2.0 * mu * n + mu * dead);
            let across = ratio(sf * l.fy.abs(), n); // the jaws themselves stop the part
            u[SLIDE] = along.hypot(across);
            let (len, grip) = ((x.1 - x.0).max(1.0), (z.1 - z.0).max(0.1));
            let (cx, cy) = ((x.0 + x.1) / 2.0, (y.0 + y.1) / 2.0);
            let mz = ((p[0] - cx) * l.fy - (p[1] - cy) * l.fx) / 1000.0 + l.torque;
            // turning opens the jaws once the pressure has moved to one end of the contact
            let mcap = n * len / 2.0 / 1000.0;
            u[TWIST] = along.hypot(ratio(sf * mz.abs(), mcap));
            let arm = (p[2] - (z.0 + z.1) / 2.0).max(0.0) / 1000.0;
            let width = (y.1 - y.0) / 1000.0;
            let hold_y = n * (grip / 2000.0 + mu * width) + dead * width / 2.0;
            let hold_x = mu * n * len.hypot(grip) / 1000.0 + dead * len / 2000.0;
            u[TIP] = ratio(sf * l.fy.abs() * arm, hold_y).hypot(ratio(sf * l.fx.abs() * arm, hold_x));
            u[LIFT] = ratio(sf * up, 2.0 * mu * n + part.w);
        }
        Holder::Pins { pins, cap_n, clamps } => {
            let n = pins.len() as f64;
            let cx = pins.iter().map(|q| q.x).sum::<f64>() / n;
            let cy = pins.iter().map(|q| q.y).sum::<f64>() / n;
            let mz = ((p[0] - cx) * l.fy - (p[1] - cy) * l.fx) + l.torque * 1000.0; // N mm
            let polar: f64 = pins.iter().map(|q| (q.x - cx).powi(2) + (q.y - cy).powi(2)).sum();
            for (q, cap) in pins.iter().zip(cap_n.iter()) {
                u[SLIDE] = f64::max(u[SLIDE], ratio(sf * fxy / n, *cap));
                let (tx, ty) = if polar > 1e-6 {
                    (-(q.y - cy) * mz / polar, (q.x - cx) * mz / polar)
                } else {
                    // a single pin does not stop turning
                    (if mz.abs() > 1.0 { f64::INFINITY } else { 0.0 }, 0.0)
                };
                u[TWIST] = f64::max(u[TWIST], ratio(sf * (l.fx / n + tx).hypot(l.fy / n + ty), *cap));
            }
            u[TIP] = tip_over(clamps);
            u[LIFT] = ratio(sf * up, clamps.iter().map(|c| k * c.force_n).sum::<f64>() + part.w);
        }
    }
    u
}

/// Factor on the clamp forces that brings check `i` to its limit (`None`: more force does not help).
fn needed_factor(h: &Holder, part: &Part, l: &Load, p: [f64; 3], o: &HoldingOptions, i: usize) -> Option<f64> {
    let at = |k: f64| utilisation(h, part, l, p, o, k)[i];
    if at(0.0) <= 1.0 {
        return Some(0.0);
    }
    if at(1.0e4) > 1.0 {
        return None;
    }
    let (mut lo, mut hi) = (0.0, 1.0e4);
    for _ in 0..60 {
        let mid = (lo + hi) / 2.0;
        if at(mid) > 1.0 { lo = mid } else { hi = mid }
    }
    Some(hi)
}

/// Unsupported part of the plate under the tool.
#[derive(Clone, Copy, Debug)]
struct Unsupported {
    kind: &'static str,
    /// Free length of the span / overhang (mm).
    length: f64,
    /// Distance from the nearest support to the tool (mm).
    at: f64,
    /// Width of the part across the span (mm).
    width: f64,
    /// Point of the nearest support, next to the tool.
    from: (f64, f64),
}

/// Where the underside is carried, along one axis: `None` = everywhere (part flat on the table).
struct Supports {
    x: Option<Vec<(f64, f64)>>,
    y: Option<Vec<(f64, f64)>>,
}

impl Supports {
    fn from_mill(mill: &Value, bounds: [f64; 4], bottom: f64, vise_x: Option<(f64, f64)>) -> Supports {
        let mut s = Supports { x: None, y: None };
        if let Some(j) = vise_x {
            s.x = Some(vec![j]);
        }
        if let (Some(a), Some(b)) = (num(mill.get("front_parallel_y_mm")), num(mill.get("rear_parallel_y_mm"))) {
            // a pin subplate carries the whole underside
            if vise_x.is_none() && mill.get("subplate").map_or(true, Value::is_null) {
                s.y = Some(vec![(a.min(b), a.min(b)), (a.max(b), a.max(b))]);
            }
        }
        let boxes: Vec<[f64; 4]> = mill
            .get("under_supports")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter(|b| num(b.get("z_top")).is_some_and(|z| z >= bottom - 2.0))
            .filter_map(|b| Some([num(b.get("x_min"))?, num(b.get("x_max"))?, num(b.get("y_min"))?, num(b.get("y_max"))?]))
            .collect();
        if !boxes.is_empty() {
            let merge = |i: usize| {
                let mut v: Vec<(f64, f64)> = boxes
                    .iter()
                    .map(|b| (b[i].max(bounds[i]), b[i + 1].min(bounds[i + 1])))
                    .filter(|b| b.1 > b.0)
                    .collect();
                v.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut out: Vec<(f64, f64)> = vec![];
                for b in v {
                    match out.last_mut() {
                        Some(l) if b.0 <= l.1 + 1.0 => l.1 = l.1.max(b.1),
                        _ => out.push(b),
                    }
                }
                Some(out).filter(|v| !v.is_empty())
            };
            s.x = merge(0).or(s.x);
            s.y = merge(2).or(s.y);
        }
        s
    }
    fn under(&self, p: [f64; 3], bounds: [f64; 4]) -> Option<Unsupported> {
        let axis = |sup: &Option<Vec<(f64, f64)>>, c: f64, lo: f64, hi: f64, width: f64, on: &dyn Fn(f64) -> (f64, f64)| -> Option<Unsupported> {
            let v = sup.as_ref()?;
            let c = c.clamp(lo, hi);
            if v.iter().any(|s| c >= s.0 && c <= s.1) {
                return None;
            }
            let left = v.iter().filter(|s| s.1 < c).map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
            let right = v.iter().filter(|s| s.0 > c).map(|s| s.0).fold(f64::INFINITY, f64::min);
            Some(if left.is_finite() && right.is_finite() {
                Unsupported { kind: "span", length: right - left, at: (c - left).min(right - c), width, from: on(if c - left < right - c { left } else { right }) }
            } else if left.is_finite() {
                Unsupported { kind: "overhang", length: hi - left, at: c - left, width, from: on(left) }
            } else {
                Unsupported { kind: "overhang", length: right - lo, at: right - c, width, from: on(right) }
            })
        };
        let a = axis(&self.x, p[0], bounds[0], bounds[1], bounds[3] - bounds[2], &|x| (x, p[1]));
        let b = axis(&self.y, p[1], bounds[2], bounds[3], bounds[1] - bounds[0], &|y| (p[0], y));
        // the longer free length bends more
        match (a, b) {
            (Some(a), Some(b)) => Some(if b.length > a.length { b } else { a }),
            (a, b) => a.or(b),
        }
    }
}

#[derive(Clone, Debug, Default)]
struct VibAcc {
    amp_mm: f64,
    static_mm: f64,
    natural_hz: f64,
    tooth_hz: f64,
    kind: &'static str,
    length: f64,
    thickness: f64,
    at: [f64; 3],
}

/// Bending of an unsupported plate strip under the vertical cutting force, and how far resonance
/// with the first three tooth-pass harmonics raises it.
fn vibration(u: Unsupported, thickness: f64, force_n: f64, tooth_hz: f64, mat: &CuttingMaterial, o: &HoldingOptions) -> VibAcc {
    let (t, l, a) = (thickness.max(0.1), u.length.max(1.0), u.at.max(0.0).min(u.length));
    // Euler-Bernoulli strip as wide as it is long, at most the part (the load spreads about 45 degrees)
    let ei = mat.e_gpa * 1000.0 * l.min(u.width) * t.powi(3) / 12.0; // N mm²
    let c = (mat.e_gpa * 1e9 / (12.0 * mat.rho)).sqrt() * (t / 1000.0) / (l / 1000.0).powi(2);
    let (delta, natural) = if u.kind == "span" {
        (force_n * (a * (l - a)).powi(2) / (3.0 * ei * l), PI / 2.0 * c) // simply supported
    } else {
        (force_n * a.powi(3) / (3.0 * ei), 3.516 / (2.0 * PI) * c) // cantilever
    };
    let mut gain = 1.0f64;
    for harmonic in 1..=3 {
        let r = harmonic as f64 * tooth_hz / natural.max(1e-6);
        let g = 1.0 / ((1.0 - r * r).powi(2) + (2.0 * o.damping * r).powi(2)).sqrt();
        gain = gain.max(g / harmonic as f64); // higher harmonics carry less of the force
    }
    VibAcc { amp_mm: delta * gain, static_mm: delta, natural_hz: natural, tooth_hz, kind: u.kind, length: l, thickness: t, at: [0.0; 3] }
}

#[derive(Clone, Debug, Default)]
struct CheckAcc {
    util: f64,
    need_kn: Option<f64>,
    at: [f64; 3],
    seg: u64,
}

/// Points along a move, a quarter of the tool diameter apart (arcs about their centre).
fn segment_points(seg: &Value, kind: &str, a: [f64; 3], b: [f64; 3], dia: f64) -> Vec<[f64; 3]> {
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
    pts
}

/// Utilisation of the contacts at the rated clamp forces with the case that gives it, and the least
/// force (N) of each clamp over all cases.
/// `grips`: the ways the part may be held in a case (a vise whose fixed jaw is not known has two).
fn contact_figures(clamps: usize, cases: &[Case], o: &HoldingOptions, grips: impl Fn(&Case) -> Vec<Grip>) -> (f64, usize, Option<Vec<f64>>) {
    let (mut worst, mut at) = (0.0, 0);
    let mut least = Some(vec![0.0f64; clamps]);
    for (i, c) in cases.iter().enumerate() {
        for g in grips(c) {
            let u = ratio(o.safety_factor, load_factor(&g, c, o.friction));
            if u > worst {
                (worst, at) = (u, i);
            }
            least = match (least, least_forces(&g, c, o.friction, o.safety_factor)) {
                (Some(a), Some(b)) => Some(a.iter().zip(&b).map(|(x, y)| x.max(*y)).collect()),
                _ => None,
            };
        }
    }
    (worst, at, least)
}

fn presses(on: &[&Clamp]) -> Vec<Press> {
    on.iter().map(|c| Press { x: c.px, y: c.py, force_n: c.force_n }).collect()
}

/// Size of a strap that is proposed: width, bite on the part, length beyond the edge, height (mm).
const STRAP: [f64; 4] = [32.0, 16.0, 46.0, 18.0];

/// Up to three more clamps that hold the feature, on places at the edge of the part that the tool
/// does not reach while these clamps are on. Greedy: each time the place that helps most.
fn more_clamps(on: &[&Clamp], all: &[Clamp], cases: &[Case], swept: &Swept, finished: &Field, b: [f64; 4], o: &HoldingOptions) -> Value {
    let [width, bite, beyond, height] = STRAP;
    let contact = |set: &[&Clamp]| {
        let press = presses(set);
        cases.iter().map(|c| ratio(o.safety_factor, load_factor(&strap_grip(&press, c), c, o.friction))).fold(0.0, f64::max)
    };
    let together = |set: &[&Clamp]| {
        cases
            .iter()
            .flat_map(|c| {
                let part = Part { bounds: c.bounds, bottom: c.bottom, w: c.weight_n, gx: c.cg.0, gy: c.cg.1 };
                let l = Load { fx: c.force[0], fy: c.force[1], fz: c.force[2], torque: c.torque_nm };
                utilisation(&Holder::Straps(set), &part, &l, c.at, o, 1.0)
            })
            .fold(0.0, f64::max)
    };
    let names: Vec<&String> = on.iter().map(|c| &c.name).collect();
    // every stage in which these clamps are on together
    let cells: Vec<&([f64; 3], f64)> =
        swept.0.iter().filter(|(k, _)| names.iter().all(|n| k.contains(n))).flat_map(|(_, m)| m.values()).collect();
    let force_n = if on.is_empty() { o.strap_kn * 1000.0 } else { on.iter().map(|c| c.force_n).sum::<f64>() / on.len() as f64 };
    // (pad centre, strap box)
    let mut places: Vec<([f64; 2], [f64; 4])> = vec![];
    for (side, lo, hi) in [(0, b[2], b[3]), (1, b[2], b[3]), (2, b[0], b[1]), (3, b[0], b[1])] {
        let n = ((hi - lo - width) / 10.0).floor().max(0.0) as usize;
        for i in 0..=n {
            let c = lo + (hi - lo - n as f64 * 10.0) / 2.0 + i as f64 * 10.0;
            let (a, z) = (c - width / 2.0, c + width / 2.0);
            let (pad, strap) = match side {
                0 => ([b[0] + bite / 2.0, c], [b[0] - beyond, b[0] + bite, a, z]),
                1 => ([b[1] - bite / 2.0, c], [b[1] - bite, b[1] + beyond, a, z]),
                2 => ([c, b[2] + bite / 2.0], [a, z, b[2] - beyond, b[2] + bite]),
                _ => ([c, b[3] - bite / 2.0], [a, z, b[3] - bite, b[3] + beyond]),
            };
            // solid and level under the pad, and nothing in the way
            let reach = bite / 2.0 - 1.0;
            let under: Vec<f64> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (0.0, 0.0)]
                .iter()
                .map(|(x, y)| finished.at(pad[0] + x * reach, pad[1] + y * reach) - finished.zmin)
                .collect();
            let level = under.iter().all(|h| (h - under[4]).abs() < 0.1) && under[4] > 3.0;
            let gap = |x: f64, y: f64| (strap[0] - x).max(x - strap[1]).max(0.0).hypot((strap[2] - y).max(y - strap[3]).max(0.0));
            let clear = cells.iter().all(|(p, r)| gap(p[0], p[1]) > r + 2.0 + 4.0);
            let apart = all.iter().filter(|c| names.contains(&&c.name)).all(|c| (c.px - pad[0]).hypot(c.py - pad[1]) > width + 4.0);
            if level && clear && apart {
                places.push((pad, strap));
            }
        }
    }
    let mut added: Vec<Clamp> = vec![];
    let mut rows: Vec<Value> = vec![];
    let mut now = if on.is_empty() { f64::INFINITY } else { together(on).max(contact(on)) };
    while now > 1.0 && rows.len() < 3 {
        // the contact balance is slow: only for the places that do best in the other checks
        let mut tried: Vec<(f64, [f64; 4], Clamp)> = places
            .iter()
            .filter(|(q, _)| added.iter().all(|c| (c.px - q[0]).hypot(c.py - q[1]) > width + 4.0))
            .map(|(q, strap)| {
                let c = Clamp { name: String::new(), px: q[0], py: q[1], force_n, installed: None, released: None };
                let set: Vec<&Clamp> = on.iter().copied().chain(&added).chain(std::iter::once(&c)).collect();
                (together(&set), *strap, c.clone())
            })
            .collect();
        tried.sort_by(|a, b| a.0.total_cmp(&b.0));
        let every = (tried.len() / 12).max(1);
        let best = tried
            .into_iter()
            .step_by(every)
            .map(|(u, strap, c)| {
                let set: Vec<&Clamp> = on.iter().copied().chain(&added).chain(std::iter::once(&c)).collect();
                (u.max(contact(&set)), strap, c.clone())
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((u, strap, c)) = best.filter(|b| b.0 < now) else { break };
        let r = |v: f64| (v * 100.0).round() / 100.0;
        let top = finished.at(c.px, c.py) + height;
        rows.push(json!({
            "pad": [r(c.px), r(c.py)],
            "force_kn": r(force_n / 1000.0),
            "worst_utilisation_with_it": r(u),
            "clearnc": format!(
                "clamp(name: \"added_{}\", center: ({}mm, {}mm), size: ({}mm, {}mm), z_top: {}mm)",
                rows.len() + 1, r((strap[0] + strap[1]) / 2.0), r((strap[2] + strap[3]) / 2.0), r(strap[1] - strap[0]), r(strap[3] - strap[2]), r(top)
            ),
        }));
        added.push(c);
        now = u;
    }
    json!({ "holds": now <= 1.0, "free_places": places.len(), "clamps": rows })
}

/// The stock as this setup leaves it: what is not in it is scrap.
fn finished_field(start: &Field, segs: &[Value], tools: &Value) -> Field {
    let mut f = Field { z: start.z.clone(), ..*start };
    for seg in segs {
        let kind = seg.get("kind").and_then(Value::as_str).unwrap_or("");
        if !matches!(kind, "cut" | "linear" | "arc_cw" | "arc_ccw" | "drill") {
            continue;
        }
        let (Some(a), Some(b)) = (xyz(seg.get("from")), xyz(seg.get("to"))) else { continue };
        let name = seg.get("tool_name").and_then(Value::as_str).unwrap_or("");
        let dia = tools.get(name).and_then(|t| num(t.get("dia_mm"))).unwrap_or(10.0);
        for p in segment_points(seg, kind, a, b, dia) {
            f.carve(p[0], p[1], dia / 2.0, p[2]);
        }
    }
    f
}

/// Where the tool goes while a given set of clamps is on: 4 mm cells, with the largest radius and
/// the lowest tip.
#[derive(Default)]
struct Swept(std::collections::HashMap<Vec<String>, std::collections::HashMap<(i64, i64), ([f64; 3], f64)>>);

impl Swept {
    fn add(&mut self, active: &[&Clamp], p: [f64; 3], r: f64) {
        let key: Vec<String> = active.iter().map(|c| c.name.clone()).collect();
        let e = self.0.entry(key).or_default().entry(((p[0] / 4.0) as i64, (p[1] / 4.0) as i64)).or_insert((p, r));
        e.0[2] = e.0[2].min(p[2]);
        e.1 = e.1.max(r);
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
    vf: f64, // mm/min
    samples: usize,
    cutting: usize,
    max_fxy: f64,
    max_down: f64,
    max_up: f64,
    max_torque: f64,
    clamps: Vec<String>,
    no_clamp: usize,
    checks: [CheckAcc; 5],
    /// The largest cut per direction (8) and region of the part (3 x 3): by force, and by force
    /// times height, which tips the part.
    cases: std::collections::BTreeMap<(u8, u8, u8, u8), (Case, u64)>,
    vib: Option<VibAcc>,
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
    let mat = cutting_material(&format!("{fam} {inp}"));
    let mat_name = mat.name;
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
    let mut vibration_ok = true;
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
        let default_n = num(mill.get("clamp_force_kn")).unwrap_or(o.strap_kn) * 1000.0;
        for c in clamp_items {
            // the list also holds the clamps' studs and the supports under the part
            if c.get("is_stud").and_then(Value::as_bool) == Some(true)
                || c.get("mount").and_then(Value::as_str) == Some("under_support")
            {
                continue;
            }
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
                force_n: num(c.get("force_kn")).map_or(default_n, |kn| kn * 1000.0),
                installed: c.get("installed_at_segment").and_then(Value::as_u64),
                released: c.get("released_at_segment").and_then(Value::as_u64),
            });
        }
        let tools = s.get("tools").cloned().unwrap_or(Value::Null);
        let segs = s.get("segments").and_then(Value::as_array).cloned().unwrap_or_default();
        let pins: Vec<Pin> = mill
            .pointer("/subplate/pins")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|q| {
                let (z0, z1) = (num(q.get("z_bottom"))?, num(q.get("z_top"))?);
                Some(Pin { x: num(q.get("x"))?, y: num(q.get("y"))?, dia: num(q.get("dia"))?, height: (z1 - z0.max(field.zmin)).max(0.0) })
            })
            .collect();
        // a pin carries the smaller of its own shear strength and the bearing of the hole wall
        let pin_cap: Vec<f64> = pins
            .iter()
            .map(|q| (o.pin_shear_mpa * PI / 4.0 * q.dia * q.dia).min(mat.yield_mpa * q.dia * q.height))
            .collect();
        // jaws close along Y; the part is centred in them along X
        let vise = is_vise.then(|| {
            let mid = (bounds[0] + bounds[1]) / 2.0;
            let half = (o.jaw_width_mm / 2.0).min((bounds[1] - bounds[0]) / 2.0);
            let base = num(mill.get("parallels_top_z_mm")).unwrap_or(field.zmin).max(field.zmin);
            let top = num(mill.get("jaw_top_z_mm")).unwrap_or(base + 5.0).max(base + 0.1);
            ((mid - half, mid + half), (bounds[2], bounds[3]), (base, top))
        });
        let vise_n = num(mill.get("clamp_force_kn")).unwrap_or(o.vise_kn) * 1000.0;
        let finished = finished_field(&field, &segs, &tools);
        let mut swept = Swept::default();
        let mut single_kn: std::collections::BTreeMap<String, f64> = Default::default();
        let supports = Supports::from_mill(mill, bounds, field.zmin, vise.map(|v| v.0));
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
                    vf: if vf > 0.0 { vf } else { fz * rpm * flutes as f64 },
                    ..Default::default()
                });
                per_op.len() - 1
            });
            let op = &mut per_op[oi];
            let pts = segment_points(seg, kind, a, b, dia);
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
                let holder = match vise {
                    Some((x, y, z)) => Holder::Vise { force_n: vise_n, x, y, z },
                    None if !pins.is_empty() => Holder::Pins { pins: &pins, cap_n: &pin_cap, clamps: &active },
                    None => Holder::Straps(&active),
                };
                if hit {
                    op.cutting += 1;
                    if matches!(holder, Holder::Straps(c) if c.is_empty()) {
                        op.no_clamp += 1;
                    }
                }
                let part = Part { bounds, bottom: field.zmin, w, gx, gy };
                let mean_n = match vise {
                    Some(_) => vise_n,
                    None => active.iter().map(|c| c.force_n).sum::<f64>() / active.len().max(1) as f64,
                };
                let mut fz_peak = 0.0f64;
                let pad_top = active.iter().map(|c| field.at(c.px, c.py)).fold(f64::NEG_INFINITY, f64::max).max(field.zmin);
                if !active.is_empty() {
                    swept.add(&active, p, dia / 2.0);
                }
                for l in &loads {
                    let fxy = l.fx.hypot(l.fy);
                    if fxy + l.fz.abs() < 1e-3 {
                        continue;
                    }
                    op.max_fxy = op.max_fxy.max(fxy);
                    op.max_down = op.max_down.max(-l.fz);
                    op.max_up = op.max_up.max(l.fz);
                    op.max_torque = op.max_torque.max(l.torque.abs());
                    fz_peak = fz_peak.max(l.fz.abs());
                    let case = Case {
                        force: [l.fx, l.fy, l.fz],
                        torque_nm: l.torque,
                        at: p,
                        bounds,
                        bottom: field.zmin,
                        top: pad_top,
                        weight_n: w,
                        cg: (gx, gy),
                    };
                    if !matches!(holder, Holder::Straps(c) if c.is_empty()) {
                        let third = |v: f64, a: f64, b: f64| ((v - a) / (b - a).max(1.0) * 3.0).floor().clamp(0.0, 2.0) as u8;
                        let way = ((l.fy.atan2(l.fx) / (PI / 4.0)).round() as i64).rem_euclid(8) as u8;
                        let size = |c: &Case| c.force[0].hypot(c.force[1]) + c.force[2].max(0.0);
                        let tip = |c: &Case| size(c) * (c.at[2] - c.bottom).max(0.0);
                        let (i, j) = (third(p[0], bounds[0], bounds[1]), third(p[1], bounds[2], bounds[3]));
                        for (k, score) in [(0, &size as &dyn Fn(&Case) -> f64), (1, &tip)] {
                            let e = op.cases.entry((k, way, i, j)).or_insert((case, idx));
                            if score(&case) > score(&e.0) {
                                *e = (case, idx);
                            }
                        }
                    }
                    let u = utilisation(&holder, &part, l, p, o, 1.0);
                    for (i, acc) in op.checks.iter_mut().enumerate() {
                        if i < CONTACT && u[i] > acc.util {
                            // for one holding the force needed grows with the utilisation
                            *acc = CheckAcc {
                                util: u[i],
                                need_kn: needed_factor(&holder, &part, l, p, o, i)
                                    .filter(|_| mean_n > 0.0)
                                    .map(|k| k * mean_n / 1000.0),
                                at: p,
                                seg: idx,
                            };
                        }
                    }
                }
                if fz_peak > 0.0 && op.rpm > 0.0 {
                    if let Some(un) = supports.under(p, bounds) {
                        // mean stock left between the support and the tool: the floor right under
                        // the cutter (outside a profile) carries nothing
                        let path: Vec<f64> = (0..8)
                            .map(|k| {
                                let f = (k as f64 + 0.5) / 8.0;
                                let x = (un.from.0 + (p[0] - un.from.0) * f).clamp(bounds[0] + 0.1, bounds[1] - 0.1);
                                let y = (un.from.1 + (p[1] - un.from.1) * f).clamp(bounds[2] + 0.1, bounds[3] - 0.1);
                                if finished.at(x, y) - field.zmin > 0.5 { (field.at(x, y) - field.zmin).max(0.0) } else { 0.0 }
                            })
                            .collect();
                        // cutting through: the skin below is scrap, the wall beside the cutter bends
                        let thick = if p[2] - field.zmin <= 0.5 {
                            field.wall_near(&finished, p[0], p[1], dia / 2.0 + 1.0)
                        } else {
                            path.iter().sum::<f64>() / 8.0
                        };
                        if thick > 0.2 {
                            let mut v = vibration(un, thick, fz_peak, op.rpm / 60.0 * flutes as f64, mat, o);
                            v.at = p;
                            if op.vib.as_ref().map_or(true, |b| v.amp_mm > b.amp_mm) {
                                op.vib = Some(v);
                            }
                        }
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
        for op in &mut per_op {
            if op.cutting == 0 {
                continue;
            }
            let holder = if is_vise {
                "vise".to_string()
            } else if !pins.is_empty() {
                format!("{} pin(s), {} clamp(s)", pins.len(), op.clamps.len())
            } else {
                format!("{} clamp(s)", op.clamps.len())
            };
            let cases: Vec<Case> = op.cases.values().map(|c| c.0).collect();
            let on: Vec<&Clamp> = clamps.iter().filter(|c| op.clamps.contains(&c.name)).collect();
            let contacts = !cases.is_empty() && (!on.is_empty() || vise.is_some() || !pins.is_empty());
            if contacts {
                let (util, k, least) = contact_figures(if vise.is_some() { 1 } else { on.len() }, &cases, o, |c| match vise {
                    Some((x, y, z)) => vec![vise_grip(vise_n, x, y, z, true), vise_grip(vise_n, x, y, z, false)],
                    None if !pins.is_empty() => {
                        let at: Vec<_> = pins.iter().zip(&pin_cap).map(|(q, cap)| (q.x, q.y, c.bottom + q.height / 2.0, *cap)).collect();
                        vec![pin_grip(&at, &presses(&on), c)]
                    }
                    None => vec![strap_grip(&presses(&on), c)],
                });
                let (at, seg) = op.cases.values().nth(k).map(|(c, seg)| (c.at, *seg)).unwrap_or_default();
                let need_kn = least.as_ref().map(|f| f.iter().fold(0.0, |a: f64, b| a.max(*b)) / 1000.0);
                op.checks[CONTACT] = CheckAcc { util, need_kn, at, seg };
                let names: Vec<&str> = if vise.is_some() { vec!["vise"] } else { on.iter().map(|c| c.name.as_str()).collect() };
                for (name, f) in names.iter().zip(least.iter().flatten()) {
                    let e = single_kn.entry(name.to_string()).or_insert(0.0);
                    *e = e.max(*f);
                }
            }
            let checks: Vec<Value> = CHECKS
                .iter()
                .zip(&op.checks)
                .filter(|(name, _)| (**name != "lift" || op.max_up > 0.0) && (**name != "contacts" || contacts))
                .map(|(name, c)| {
                    json!({
                        "check": name,
                        "utilisation": if c.util.is_finite() { json!((c.util * 100.0).round() / 100.0) } else { json!("no holding") },
                        "ok": c.util <= 1.0,
                        "needed_kn_per_clamp": c.need_kn.map(|v| (v * 100.0).round() / 100.0),
                        "holder": holder,
                        "worst_at": [ (c.at[0]*10.0).round()/10.0, (c.at[1]*10.0).round()/10.0, (c.at[2]*100.0).round()/100.0 ],
                        "worst_segment": c.seg,
                    })
                })
                .collect();
            let u = op.checks.iter().map(|c| c.util).fold(0.0, f64::max);
            worst = worst.max(u);
            let vib = op.vib.as_ref().map(|v| {
                let ok = v.amp_mm <= o.vibration_limit_mm;
                vibration_ok &= ok;
                json!({
                    "ok": ok,
                    "amplitude_mm": (v.amp_mm * 1000.0).round() / 1000.0,
                    "static_mm": (v.static_mm * 1000.0).round() / 1000.0,
                    "natural_hz": v.natural_hz.round(),
                    "tooth_pass_hz": v.tooth_hz.round(),
                    "unsupported": v.kind,
                    "length_mm": (v.length * 10.0).round() / 10.0,
                    "thickness_mm": (v.thickness * 10.0).round() / 10.0,
                    "worst_at": [ (v.at[0]*10.0).round()/10.0, (v.at[1]*10.0).round()/10.0, (v.at[2]*100.0).round()/100.0 ],
                })
            });
            let r1 = |v: f64| (v * 10.0).round() / 10.0;
            let more = (u > 1.0 && vise.is_none() && pins.is_empty() && !cases.is_empty())
                .then(|| more_clamps(&on, &clamps, &cases, &swept, &finished, bounds, o));
            ops_out.push(json!({
                "add_clamps": more,
                "setup": op.setup,
                "setup_title": op.setup_title,
                "step": op.step_title,
                "op_kind": op.op_kind,
                "line": op.line,
                "tool": op.tool,
                "rpm": op.rpm,
                "fz_mm": op.fz,
                "feed_mm_min": op.vf.round(),
                "workholding": wh_type,
                "active_clamps": op.clamps,
                "cutting_samples": op.cutting,
                "cutting_with_no_clamp": op.no_clamp,
                "peak_side_n": r1(op.max_fxy),
                "peak_down_n": r1(op.max_down),
                "peak_lift_n": r1(op.max_up),
                "peak_torque_nm": r1(op.max_torque),
                "worst_utilisation": if u.is_finite() { json!((u * 100.0).round() / 100.0) } else { json!("no holding") },
                "ok": u <= 1.0 && op.no_clamp == 0,
                "checks": checks,
                "vibration": vib,
            }));
        }
        setups_out.push(json!({
            "least_clamp_forces_kn": single_kn.iter().map(|(k, f)| (k.clone(), json!((f / 10.0).ceil() / 100.0))).collect::<serde_json::Map<_, _>>(),
            "setup": setup_idx,
            "title": title,
            "workholding_type": wh_type,
            "clamps": clamps.iter().map(|c| json!({"name": c.name, "pad": [c.px, c.py], "force_kn": c.force_n / 1000.0, "installed_at_segment": c.installed, "released_at_segment": c.released})).collect::<Vec<_>>(),
            "vise_force_kn": is_vise.then_some(vise_n / 1000.0),
            "pin_capacity_kn": pin_cap.iter().map(|c| (c / 10.0).round() / 100.0).collect::<Vec<_>>(),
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
        "vibration_ok": vibration_ok,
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
            "jaw_width_mm": o.jaw_width_mm,
            "pin_shear_mpa": o.pin_shear_mpa,
            "damping": o.damping,
            "vibration_limit_mm": o.vibration_limit_mm,
            "spindle": "M03 clockwise",
            "note": "strap_clamp_kn and vise_kn are used where the program gives no force_kn / clamp_force_kn."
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

/// Clamp force (kN per clamp) at which every check of an operation row passes; `None` when more
/// force does not help (no clamp, or pins at their limit).
fn needed_kn(op: &Value) -> Option<f64> {
    let mut need = 0.0f64;
    for c in op["checks"].as_array().into_iter().flatten() {
        match c["needed_kn_per_clamp"].as_f64() {
            Some(n) => need = need.max(n),
            None if c["ok"] == true => {}
            None => return None,
        }
    }
    Some(need)
}

/// Plain-text report of [`check_holding`].
pub fn holding_report_text(r: &Value) -> String {
    let mut s = String::new();
    let a = &r["assumptions"];
    s.push_str(&format!(
        "Holding check ({}): friction {}, safety factor {}\n",
        r["material"].as_str().unwrap_or(""), a["friction"], a["safety_factor"]
    ));
    for st in r["setups"].as_array().into_iter().flatten() {
        let kn = |v: &Value| format!("{}", (v.as_f64().unwrap_or(0.0) * 100.0).round() / 100.0);
        let mut forces: Vec<String> = vec![];
        for c in st["clamps"].as_array().into_iter().flatten() {
            let f = format!("{} kN", kn(&c["force_kn"]));
            if !forces.contains(&f) {
                forces.push(f);
            }
        }
        let held_by = if !st["vise_force_kn"].is_null() {
            format!("vise {} kN", kn(&st["vise_force_kn"]))
        } else if st["pin_capacity_kn"].as_array().is_some_and(|p| !p.is_empty()) {
            let p: Vec<String> = st["pin_capacity_kn"].as_array().into_iter().flatten().map(kn).collect();
            format!("pins carry {} kN; hold-down clamps: {}", p.join(" / "), if forces.is_empty() { "none".into() } else { forces.join(" / ") })
        } else {
            format!("each clamp {}", if forces.is_empty() { "-".into() } else { forces.join(" / ") })
        };
        s.push_str(&format!(
            "\n== Setup {}: {} ({}, part {} N, {})\n",
            st["setup"], st["title"].as_str().unwrap_or(""), st["workholding_type"].as_str().unwrap_or(""), st["part_weight_n"], held_by
        ));
        s.push_str("  line  stage  op               tool      clamps  side N  down N  lift N  T N·m  slide  twist   tip  lift  contact  need kN  bend mm  verdict\n");
        for op in r["operations"].as_array().into_iter().flatten().filter(|o| o["setup"] == st["setup"]) {
            let get = |name: &str| -> String {
                op["checks"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .find(|c| c["check"] == name)
                    .map(|c| c["utilisation"].as_f64().map(|v| format!("{:.2}", v)).unwrap_or("none".into()))
                    .unwrap_or("-".into())
            };
            let v = &op["vibration"];
            let bend = v["amplitude_mm"].as_f64().map(|a| format!("{a:.3}")).unwrap_or("-".into());
            let mut verdict = if op["ok"].as_bool().unwrap_or(false) {
                "ok"
            } else if op["cutting_with_no_clamp"].as_u64().unwrap_or(0) > 0 {
                "NO CLAMP"
            } else if st["pin_capacity_kn"].as_array().is_some_and(|p| !p.is_empty())
                && op["active_clamps"].as_array().is_some_and(Vec::is_empty)
            {
                "NOT HELD DOWN"
            } else {
                "MOVES"
            }
            .to_string();
            if v["ok"] == false {
                verdict.push_str(if v["amplitude_mm"].as_f64() > v["static_mm"].as_f64().map(|x| 2.0 * x) { ", VIBRATES" } else { ", BENDS" });
            }
            s.push_str(&format!(
                "  {:>4}  {:<5}  {:<16} {:<9} {:>6}  {:>6.0}  {:>6.0}  {:>6.0}  {:>5.1}  {:>5}  {:>5}  {:>4}  {:>4}  {:>7}  {:>7}  {:>7}  {}\n",
                op["line"], stage_tag(op["step"].as_str().unwrap_or("")), op["op_kind"].as_str().unwrap_or(""), op["tool"].as_str().unwrap_or(""),
                op["active_clamps"].as_array().map(|a| a.len()).unwrap_or(0),
                op["peak_side_n"].as_f64().unwrap_or(0.0), op["peak_down_n"].as_f64().unwrap_or(0.0),
                op["peak_lift_n"].as_f64().unwrap_or(0.0), op["peak_torque_nm"].as_f64().unwrap_or(0.0),
                get("sliding"), get("twisting"), get("tipping"), get("lift"), get("contacts"),
                needed_kn(op).map(|n| format!("{n:.2}")).unwrap_or("-".into()), bend, verdict
            ));
        }
    }
    for st in r["setups"].as_array().into_iter().flatten() {
        let Some(m) = st["least_clamp_forces_kn"].as_object().filter(|m| !m.is_empty()) else { continue };
        s.push_str(&format!("\nSetup {}, least force of each clamp:\n", st["setup"]));
        for (name, kn) in m {
            s.push_str(&format!("  {name}: at least {kn} kN\n"));
        }
    }
    let mut first = true;
    for op in r["operations"].as_array().into_iter().flatten() {
        let lines = add_clamps_text(&op["add_clamps"]);
        if !lines.is_empty() {
            if std::mem::take(&mut first) {
                s.push_str("\nPlaces for more clamps (compile again to check them against the toolpath):\n");
            }
            s.push_str(&format!(" line {} {}:\n{}\n", op["line"], stage_tag(op["step"].as_str().unwrap_or("")), lines.join("\n")));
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
        if r["ok"].as_bool().unwrap_or(false) { "All features held." } else { "Some features are not held: see MOVES / NO CLAMP / NOT HELD DOWN." }
    ));
    if r["vibration_ok"] == false {
        s.push_str(&format!(
            "Some features bend the unsupported part by more than {} mm: see BENDS / VIBRATES. Support it under the cut or change the speed.\n",
            a["vibration_limit_mm"]
        ));
    }
    s
}

/// Lowest feed per tooth [`hold_by_feed`] goes down to (mm): below it the edge rubs.
const MIN_FEED_PER_TOOTH_MM: f64 = 0.02;

/// Result of [`hold_by_feed`].
#[derive(Clone, Debug)]
pub struct HoldFix {
    /// The program, with lower feeds where features moved.
    pub source: String,
    /// Holding report of `source`.
    pub report: Value,
    /// Holding report of the program as it came in.
    pub before: Value,
    /// One row per changed line: `line`, `feed_from`, `feed_to`, `factor`.
    pub changes: Vec<Value>,
    /// One row per feature that still moves: what it needs.
    pub open: Vec<Value>,
}

/// The `feed:` number of the operation that starts on `line` (1-based): byte range and value.
fn feed_field(source: &str, line: i64) -> Option<(std::ops::Range<usize>, f64)> {
    let start: usize = source.split_inclusive('\n').take((line - 1).max(0) as usize).map(str::len).sum();
    let b = source.as_bytes();
    let (mut i, mut depth, mut opened) = (start, 0i32, false);
    while i < b.len() {
        if b[i] == b'\n' && !opened {
            break; // no operation starts on this line
        }
        match b[i] {
            b'/' if b.get(i + 1) == Some(&b'/') => {
                while i < b.len() && b[i] != b'\n' {
                    i += 1;
                }
                continue;
            }
            b'"' => {
                i += 1;
                while i < b.len() && b[i] != b'"' {
                    i += 1;
                }
            }
            b'{' => {
                depth += 1;
                opened = true;
            }
            b'}' => depth -= 1,
            b'f' if depth == 1 && source[i..].starts_with("feed") && !b[i - 1].is_ascii_alphanumeric() && b[i - 1] != b'_' => {
                let rest = source[i + 4..].trim_start();
                if let Some(v) = rest.strip_prefix(':') {
                    let v = v.trim_start();
                    let at = source.len() - v.len();
                    let n = v.find(|c: char| !(c.is_ascii_digit() || c == '.')).unwrap_or(v.len());
                    return v[..n].parse().ok().map(|f| (at..at + n, f));
                }
            }
            _ => {}
        }
        if opened && depth <= 0 {
            break;
        }
        i += 1;
    }
    None
}

/// Just after the `{` of the operation that starts on `line`.
fn operation_body(source: &str, line: i64) -> Option<usize> {
    let start: usize = source.split_inclusive('\n').take((line - 1).max(0) as usize).map(str::len).sum();
    let text = source[start..].lines().next()?;
    Some(start + text.split("//").next()?.find('{')? + 1)
}

/// Lower the feed of every feature that moves until it holds (or the chip gets too thin), checking
/// the changed program each time. `compile` turns ClearNC source into the compiled JSON.
pub fn hold_by_feed(
    source: &str,
    o: &HoldingOptions,
    mut compile: impl FnMut(&str) -> Result<Value, String>,
) -> Result<HoldFix, String> {
    let mut src = source.to_string();
    let before = check_holding(&compile(&src)?, o);
    let mut report = before.clone();
    let mut changes: std::collections::BTreeMap<i64, (f64, f64)> = Default::default();
    for _ in 0..4 {
        // the worst row of each source line decides its feed (a line can run in several stages)
        let mut factor: std::collections::BTreeMap<i64, f64> = Default::default();
        for op in report["operations"].as_array().into_iter().flatten() {
            let (Some(u), Some(line), Some(fz)) = (op["worst_utilisation"].as_f64(), op["line"].as_i64(), op["fz_mm"].as_f64()) else {
                continue;
            };
            if u <= 1.0 || fz <= MIN_FEED_PER_TOOTH_MM {
                continue;
            }
            let mc = report["assumptions"]["mc"].as_f64().unwrap_or(0.25);
            let f = (0.98 / u).powf(1.0 / (1.0 - mc)).max(MIN_FEED_PER_TOOTH_MM / fz);
            let e = factor.entry(line).or_insert(1.0);
            *e = e.min(f);
        }
        let mut edits: Vec<(std::ops::Range<usize>, i64, f64, f64)> = factor
            .iter()
            .filter_map(|(line, f)| {
                // No `feed:` in the operation means ClearNC picked it: write the lower one in.
                let (at, feed) = feed_field(&src, *line).or_else(|| {
                    let at = operation_body(&src, *line)?;
                    let used = report["operations"]
                        .as_array()?
                        .iter()
                        .filter(|op| op["line"].as_i64() == Some(*line))
                        .filter_map(|op| op["feed_mm_min"].as_f64())
                        .fold(0.0, f64::max);
                    (used > 0.0).then_some((at..at, used))
                })?;
                let scaled = feed * f;
                let new = if scaled >= 10.0 { scaled.floor() } else { (scaled * 1000.0).floor() / 1000.0 };
                (new > 0.0 && new < feed).then_some((at, *line, feed, new))
            })
            .collect();
        if edits.is_empty() {
            break;
        }
        edits.sort_by_key(|e| std::cmp::Reverse(e.0.start));
        let mut next = src.clone();
        for (at, _, _, new) in &edits {
            // on the opening line, so that line numbers stay the same
            let text = if at.is_empty() { format!(" feed: {new} mm/min,") } else { format!("{new}") };
            next.replace_range(at.clone(), &text);
        }
        let next_report = check_holding(&compile(&next)?, o);
        src = next;
        report = next_report;
        for (_, line, feed, new) in edits {
            changes.entry(line).and_modify(|c| c.1 = new).or_insert((feed, new));
        }
        if report["ok"] == true {
            break;
        }
    }
    let open = report["operations"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|op| op["ok"] == false)
        .map(|op| {
            let n = op["active_clamps"].as_array().map_or(0, Vec::len);
            let need = needed_kn(op);
            let have = report["setups"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|s| s["setup"] == op["setup"])
                .flat_map(|s| s["clamps"].as_array().into_iter().flatten())
                .filter(|c| op["active_clamps"].as_array().is_some_and(|a| a.contains(&c["name"])))
                .filter_map(|c| c["force_kn"].as_f64())
                .fold(f64::INFINITY, f64::min);
            let clamps = need.filter(|_| n > 0 && have.is_finite() && have > 0.0).map(|k| (k * n as f64 / have).ceil() as u64);
            json!({
                "line": op["line"], "step": op["step"], "op_kind": op["op_kind"],
                "worst_utilisation": op["worst_utilisation"],
                "needed_kn_per_clamp": need,
                "needed_clamps_at_this_force": clamps,
                "add_clamps": op["add_clamps"],
            })
        })
        .collect();
    let changes = changes
        .into_iter()
        .map(|(line, (from, to))| json!({"line": line, "feed_from": from, "feed_to": to, "factor": (to / from * 1000.0).round() / 1000.0}))
        .collect();
    Ok(HoldFix { source: src, report, before, changes, open })
}

/// The proposed clamps of an operation row, one line each, as they go into `keep_out`.
fn add_clamps_text(more: &Value) -> Vec<String> {
    let rows = more["clamps"].as_array().map_or(&[][..], Vec::as_slice);
    if more.is_null() {
        return vec![];
    }
    if rows.is_empty() {
        return vec!["  no free place at the edge of the part where one more clamp would help".to_string()];
    }
    let mut out: Vec<String> = rows
        .iter()
        .map(|c| format!("  add {}  (then {} of the limit)", c["clearnc"].as_str().unwrap_or(""), c["worst_utilisation_with_it"]))
        .collect();
    if more["holds"] == false {
        out.push("  that helps but is not enough".to_string());
    }
    out
}

/// Plain-text summary of what [`hold_by_feed`] changed and what is still open.
pub fn hold_fix_text(f: &HoldFix) -> Vec<String> {
    let mut out: Vec<String> = f
        .changes
        .iter()
        .map(|c| format!("line {}: feed lowered from {} to {} so the clamps hold the part", c["line"], c["feed_from"], c["feed_to"]))
        .collect();
    for w in &f.open {
        let need = match (w["needed_kn_per_clamp"].as_f64(), w["needed_clamps_at_this_force"].as_u64()) {
            (Some(kn), Some(n)) => format!("needs {kn:.1} kN per clamp, or {n} clamps of the present force"),
            (Some(kn), None) => format!("needs {kn:.1} kN of clamp force"),
            _ => "needs a clamp that holds the part down".to_string(),
        };
        out.push(format!("line {} ({}) still moves the part: {need}", w["line"], stage_tag(w["step"].as_str().unwrap_or(""))));
        out.extend(add_clamps_text(&w["add_clamps"]));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const PART: Part = Part { bounds: [-100.0, 100.0, -50.0, 50.0], bottom: -20.0, w: 30.0, gx: 0.0, gy: 0.0 };

    fn clamp(px: f64, py: f64, force_n: f64) -> Clamp {
        Clamp { name: "c".into(), px, py, force_n, installed: None, released: None }
    }
    fn side(fx: f64, fy: f64) -> Load {
        Load { fx, fy, fz: 0.0, torque: 0.0 }
    }

    #[test]
    fn far_cut_twists_harder_than_a_near_one() {
        let (a, b) = (clamp(-80.0, 0.0, 10_000.0), clamp(-60.0, 0.0, 10_000.0));
        let active = [&a, &b];
        let h = Holder::Straps(&active);
        let o = HoldingOptions::default();
        let near = utilisation(&h, &PART, &side(0.0, 1000.0), [-70.0, 0.0, 0.0], &o, 1.0);
        let far = utilisation(&h, &PART, &side(0.0, 1000.0), [100.0, 0.0, 0.0], &o, 1.0);
        assert!((near[SLIDE] - far[SLIDE]).abs() < 1e-9);
        assert!(far[TWIST] > 2.0 * near[TWIST]);
    }

    #[test]
    fn needed_force_brings_the_check_to_its_limit() {
        let (a, b) = (clamp(-90.0, 0.0, 2_000.0), clamp(90.0, 0.0, 4_000.0));
        let active = [&a, &b];
        let h = Holder::Straps(&active);
        let o = HoldingOptions::default();
        let (l, p) = (side(300.0, 1500.0), [80.0, 40.0, 0.0]);
        assert!(utilisation(&h, &PART, &l, p, &o, 1.0)[TWIST] > 1.0);
        let k = needed_factor(&h, &PART, &l, p, &o, TWIST).unwrap();
        assert!((utilisation(&h, &PART, &l, p, &o, k)[TWIST] - 1.0).abs() < 1e-3);
    }

    #[test]
    fn vise_holds_better_across_the_jaws_than_along_them() {
        let h = Holder::Vise { force_n: 20_000.0, x: (-75.0, 75.0), y: (-50.0, 50.0), z: (-20.0, -10.0) };
        let o = HoldingOptions::default();
        let along = utilisation(&h, &PART, &side(2000.0, 0.0), [0.0, 0.0, 0.0], &o, 1.0);
        let across = utilisation(&h, &PART, &side(0.0, 2000.0), [0.0, 0.0, 0.0], &o, 1.0);
        assert!(along[SLIDE] > 3.0 * across[SLIDE]);
        // higher above the jaws tips more
        let high = utilisation(&h, &PART, &side(0.0, 2000.0), [0.0, 0.0, 40.0], &o, 1.0);
        assert!(high[TIP] > across[TIP]);
    }

    #[test]
    fn pins_stop_sliding_but_not_lift() {
        let pins = [Pin { x: -44.0, y: 0.0, dia: 8.0, height: 14.0 }, Pin { x: 44.0, y: 0.0, dia: 8.0, height: 14.0 }];
        let cap = [12_000.0, 12_000.0];
        let h = Holder::Pins { pins: &pins, cap_n: &cap, clamps: &[] };
        let o = HoldingOptions::default();
        let l = Load { fx: 800.0, fy: 0.0, fz: 200.0, torque: 0.0 };
        let u = utilisation(&h, &PART, &l, [0.0, 0.0, -5.0], &o, 1.0);
        assert!(u[SLIDE] < 0.2 && u[TWIST] < 0.2);
        assert!(u[LIFT] > 1.0, "nothing holds the part down");
        assert_eq!(needed_factor(&h, &PART, &l, [0.0, 0.0, -5.0], &o, LIFT), None);
        // one pin alone lets the part turn
        let one = Holder::Pins { pins: &pins[..1], cap_n: &cap[..1], clamps: &[] };
        assert!(utilisation(&one, &PART, &l, [0.0, 30.0, -5.0], &o, 1.0)[TWIST].is_infinite());
    }

    #[test]
    fn overhang_matches_beam_theory_and_resonates_at_its_own_frequency() {
        let steel = cutting_material("carbon steel");
        let o = HoldingOptions::default();
        let u = Unsupported { kind: "overhang", length: 100.0, at: 100.0, width: 100.0, from: (0.0, 0.0) };
        // 100 x 10 steel cantilever, 100 long: F L³ / 3 E I = 0.02 mm at 1000 N
        let slow = vibration(u, 10.0, 1000.0, 1.0, steel, &o);
        assert!((slow.static_mm - 0.2).abs() < 1e-3, "{}", slow.static_mm);
        assert!((slow.natural_hz - 815.0).abs() < 15.0, "{}", slow.natural_hz);
        let at = vibration(u, 10.0, 1000.0, slow.natural_hz, steel, &o);
        assert!(at.amp_mm > 10.0 * slow.amp_mm);
    }

    #[test]
    fn supports_tell_span_from_overhang() {
        let s = Supports { x: None, y: Some(vec![(-30.0, -30.0), (30.0, 30.0)]) };
        let span = s.under([0.0, 10.0, 0.0], PART.bounds).unwrap();
        assert_eq!((span.kind, span.length, span.at), ("span", 60.0, 20.0));
        let over = s.under([0.0, 45.0, 0.0], PART.bounds).unwrap();
        assert_eq!((over.kind, over.length, over.at), ("overhang", 20.0, 15.0));
        assert!(Supports { x: None, y: None }.under([0.0, 0.0, 0.0], PART.bounds).is_none());
    }

    #[test]
    fn feed_field_reads_only_the_operation_on_that_line() {
        let src = "a\nslot { tool: t, // feed: 1\n  note: \"feed: 2\", entry: ramp(feed: 9)\n  feed: 350 mm/min }\nx { feed: 7 mm/min }\n";
        let src = src.replace("entry: ramp(feed: 9)", "plunge_feed: 9 mm/min");
        let (at, f) = feed_field(&src, 2).unwrap();
        assert_eq!((f, &src[at]), (350.0, "350"));
        assert_eq!(feed_field(&src, 5).unwrap().1, 7.0);
        assert!(feed_field(&src, 1).is_none());
    }

    const PLATE: &str = r#"
clearnc v1
program "Strap plate" { flavor: mill_3axis  units: metric  material: "SS304" }
stock { form: block  size: (300mm, 100mm, 20mm) }
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 40mm, center_cutting: true, material: coated_carbide }
}
contour slot_a { rect center: (0mm, 0mm), size: (150mm, 30mm), corner_rad: 8mm }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_force_kn: FORCE
    keep_out: [
      clamp(name: "end", center: (150mm, 0mm), size: (60mm, 40mm), z_top: 16mm, stud_z_top: 40mm, stud_offset: 30mm, stud_dia: 22mm, mirror: [x])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 50mm, clearance_z: 5mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em12, boundary: slot_a, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 40%, speed: 1800 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;

    fn compile(src: &str) -> Result<Value, String> {
        let v = serde_json::to_value(clearnc::compile_program_full(src, None, None, None, None, None)).unwrap();
        if v.pointer("/simulation/setups/0/mill").is_none() {
            return Err(v["validation"]["diagnostics"].to_string());
        }
        Ok(v)
    }

    #[test]
    fn program_clamp_force_is_used_and_studs_are_not_clamps() {
        let r = check_holding(&compile(&PLATE.replace("FORCE", "25")).unwrap(), &HoldingOptions::default());
        let clamps = r["setups"][0]["clamps"].as_array().unwrap();
        assert_eq!(clamps.len(), 2, "{clamps:?}");
        assert!(clamps.iter().all(|c| c["force_kn"] == 25.0), "{clamps:?}");
        assert_eq!(r["ok"], true, "{}", holding_report_text(&r));
    }

    #[test]
    fn weak_clamps_get_a_lower_feed_or_a_stated_need() {
        let o = HoldingOptions::default();
        let strong = PLATE.replace("FORCE", "25");
        let u = check_holding(&compile(&strong).unwrap(), &o)["worst_utilisation"].as_f64().unwrap();
        // clamps at two thirds of what the cut needs: the feed alone can make up for it
        let weak = PLATE.replace("FORCE", &format!("{:.2}", 25.0 * u / 1.5));
        let f = hold_by_feed(&weak, &o, compile).unwrap();
        assert_eq!(f.before["ok"], false);
        assert_eq!(f.report["ok"], true, "{}", holding_report_text(&f.report));
        assert_eq!(f.changes.len(), 1);
        assert!(f.changes[0]["feed_to"].as_f64().unwrap() < 400.0);
        assert!(f.source.contains(&format!("feed: {} mm/min", f.changes[0]["feed_to"].as_f64().unwrap())));
        // a program without a feed (ClearNC picks it, as in design2cnc's own programs)
        let auto = PLATE.replace("speed: 1800 rpm, feed: 400 mm/min, ", "");
        let u = check_holding(&compile(&auto.replace("FORCE", "25")).unwrap(), &o)["worst_utilisation"].as_f64().unwrap();
        let f = hold_by_feed(&auto.replace("FORCE", &format!("{:.2}", 25.0 * u / 1.3)), &o, compile).unwrap();
        assert_eq!(f.before["ok"], false);
        assert_eq!(f.report["ok"], true, "{}", holding_report_text(&f.report));
        assert!(f.source.contains(&format!("pocket {{ feed: {} mm/min,", f.changes[0]["feed_to"].as_f64().unwrap())));
        // clamps far too weak: say what force is needed
        let f = hold_by_feed(&PLATE.replace("FORCE", "0.2"), &o, compile).unwrap();
        assert_eq!(f.report["ok"], false);
        assert!(f.open[0]["needed_kn_per_clamp"].as_f64().unwrap() > 0.2);
        assert!(f.open[0]["needed_clamps_at_this_force"].as_u64().unwrap() > 2);
    }

    #[test]
    fn proposed_clamps_compile_and_hold() {
        let o = HoldingOptions::default();
        let u = check_holding(&compile(&PLATE.replace("FORCE", "25")).unwrap(), &o)["worst_utilisation"].as_f64().unwrap();
        // the two clamps give 60 % of what is needed
        let weak = PLATE.replace("FORCE", &format!("{:.2}", 25.0 * u * 0.6));
        let r = check_holding(&compile(&weak).unwrap(), &o);
        let more = &r["operations"][0]["add_clamps"];
        assert_eq!(more["holds"], true, "{r}");
        let lines: Vec<&str> = more["clamps"].as_array().unwrap().iter().map(|c| c["clearnc"].as_str().unwrap()).collect();
        let fixed = weak.replace("mirror: [x])", &format!("mirror: [x]),\n      {}", lines.join(",\n      ")));
        let v = compile(&fixed).unwrap();
        assert!(!v["validation"]["diagnostics"].to_string().contains("CNC-SIM02"), "{}", v["validation"]["diagnostics"]);
        let r = check_holding(&v, &o);
        assert_eq!(r["setups"][0]["clamps"].as_array().unwrap().len(), 2 + lines.len());
        assert_eq!(r["ok"], true, "{}", holding_report_text(&r));
        // each clamp by itself needs no more than the rated force
        let kn = r["setups"][0]["clamps"][0]["force_kn"].as_f64().unwrap();
        assert!(r["setups"][0]["least_clamp_forces_kn"].as_object().unwrap().values().all(|f| f.as_f64().unwrap() <= kn), "{r}");
    }

    /// The table agrees with ClearNC's own specific cutting force at a chip of a normal cut.
    #[test]
    fn force_table_agrees_with_clearnc() {
        for grade in ["6061-T6", "SS304", "4140", "EN8", "Ti-6Al-4V", "cast iron", "brass", "Delrin"] {
            let ours = cutting_material(grade);
            let theirs = clearnc::turning_geom::material_mechanics(grade).specific_cutting_force_n_mm2;
            let ratio = ours.kc(0.4) / theirs;
            assert!((0.7..=1.45).contains(&ratio), "{grade}: {ratio:.2}");
        }
    }
}
