//! The one table of material and cutting-force numbers.
//!
//! - `kc1`, `mc`: Kienzle force model, `kc(h) = kc1 * h^(-mc)` (N/mm², h = chip thickness in mm).
//!   Used by the holding check, which knows the chip at every point of the path.
//! - `kc_plan`: one fixed kc per CNC material group, used by the planner (roughing power and
//!   `milling_holding_force`). It is the Kienzle curve at a thick chip of about 0.5 mm, so it is
//!   low for the 0.02-0.1 mm chips of small end mills; [`thin_chip_factor`] gives the ratio.
//!
//! Handbook-level values; aluminium, stainless steel, carbon steel and titanium are compared with measured
//! cuts (docs/holding-check.md). Expect +/-25 %.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CuttingMaterial {
    pub name: &'static str,
    /// CNC material group of the planner (`CN-ST`, ...).
    pub group: &'static str,
    /// Specific cutting force at a 1 x 1 mm chip (N/mm²).
    pub kc1: f64,
    /// Kienzle chip-thickness exponent.
    pub mc: f64,
    /// Fixed kc of the planner for the group (N/mm²).
    pub kc_plan: f64,
    /// Density (kg/m³).
    pub rho: f64,
    /// Young's modulus (GPa).
    pub e_gpa: f64,
    /// Yield strength of the part material (MPa), for pin bearing.
    pub yield_mpa: f64,
}

const fn m(
    name: &'static str, group: &'static str, kc1: f64, mc: f64, kc_plan: f64, rho: f64, e_gpa: f64, yield_mpa: f64,
) -> CuttingMaterial {
    CuttingMaterial { name, group, kc1, mc, kc_plan, rho, e_gpa, yield_mpa }
}

pub const CUTTING_MATERIALS: [CuttingMaterial; 11] = [
    m("carbon steel", "CN-ST", 1700.0, 0.25, 2000.0, 7850.0, 200.0, 300.0),
    m("alloy steel", "CN-ST", 2100.0, 0.25, 2000.0, 7850.0, 205.0, 650.0),
    m("stainless steel", "CN-SS", 2000.0, 0.21, 2300.0, 7930.0, 193.0, 205.0),
    m("aluminium", "CN-AL", 700.0, 0.25, 800.0, 2700.0, 69.0, 240.0),
    m("copper alloy", "CN-CU", 780.0, 0.18, 1300.0, 8500.0, 100.0, 125.0),
    m("cast iron", "CN-ST", 1100.0, 0.28, 2000.0, 7200.0, 110.0, 200.0),
    m("titanium", "CN-HD", 1400.0, 0.23, 3000.0, 4430.0, 114.0, 830.0),
    // assumed: no source checked, and the one Inconel 718 milling set available is no use for calibration
    m("nickel alloy", "CN-HD", 2900.0, 0.25, 3000.0, 8190.0, 200.0, 1000.0),
    m("hardened steel", "CN-HD", 2900.0, 0.25, 3000.0, 7850.0, 205.0, 1200.0),
    m("plastic", "CN-PL", 150.0, 0.20, 300.0, 1400.0, 3.0, 60.0),
    m("glass-fibre laminate", "CN-GF", 350.0, 0.25, 600.0, 1850.0, 20.0, 250.0),
];

impl CuttingMaterial {
    /// Specific cutting force at chip thickness `h_mm` (N/mm²).
    pub fn kc(&self, h_mm: f64) -> f64 {
        self.kc1 * h_mm.max(1e-4).powf(-self.mc)
    }
}

/// `kc_plan` of a CNC material group.
pub fn kc_plan(group: &str) -> Option<f64> {
    CUTTING_MATERIALS.iter().find(|m| m.group == group).map(|m| m.kc_plan)
}

/// How much higher the Kienzle kc is than the planner's fixed kc at chip thickness `h_mm`.
pub fn thin_chip_factor(m: &CuttingMaterial, h_mm: f64) -> f64 {
    m.kc(h_mm) / m.kc_plan
}

/// Material by name, grade or family text (`"SUS304"`, `"stainless"`, `"AL6061-T6"`, `"EN8"`).
/// Unknown text is treated as carbon steel.
pub fn cutting_material(text: &str) -> &'static CuttingMaterial {
    let t = text.to_lowercase();
    let has = |words: &[&str]| words.iter().any(|w| t.contains(w));
    let name = if has(&["inconel", "nickel", "superalloy", "hastelloy", "monel", "waspaloy"]) {
        "nickel alloy"
    } else if has(&["stainless", "sus", "304", "316", "303", "17-4", "410", "420"]) {
        "stainless steel"
    } else if has(&["alumin", "6061", "7075", "2024", "5052", "6082"]) {
        "aluminium"
    } else if has(&["titan", "ti-6", "ti6"]) {
        "titanium"
    } else if has(&["hardened"]) {
        "hardened steel"
    } else if has(&["cast iron", "cast_iron", "ductile", "grey iron", "gray iron", "gg25", "ggg"]) {
        "cast iron"
    } else if has(&["brass", "bronze", "copper", "c36000"]) {
        "copper alloy"
    } else if has(&["fr4", "g10", "glass"]) {
        "glass-fibre laminate"
    } else if has(&["plastic", "pom", "nylon", "acetal", "delrin", "peek", "polymer", "ptfe"]) {
        "plastic"
    } else if has(&["alloy", "4140", "4340", "8620", "en24", "en19", "tool steel", "tool_steel", "h13", "p20"]) {
        "alloy steel"
    } else {
        "carbon steel"
    };
    CUTTING_MATERIALS.iter().find(|m| m.name == name).expect("name is in the table")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_plan_value_per_group() {
        for a in &CUTTING_MATERIALS {
            for b in &CUTTING_MATERIALS {
                if a.group == b.group {
                    assert_eq!(a.kc_plan, b.kc_plan, "{} / {}", a.name, b.name);
                }
            }
        }
        assert_eq!(kc_plan("CN-SS"), Some(2300.0));
        assert_eq!(kc_plan("CN-XX"), None);
    }

    #[test]
    fn planner_kc_is_the_curve_at_some_real_chip() {
        // the fixed value lies on the material's own curve somewhere between a 0.01 and a 1.5 mm chip
        for m in &CUTTING_MATERIALS {
            assert!(m.kc(0.01) >= m.kc_plan && m.kc(1.5) * 0.5 <= m.kc_plan, "{}", m.name);
        }
    }

    #[test]
    fn names_and_grades() {
        for (text, name) in [
            ("SUS304", "stainless steel"), ("AL6061-T6", "aluminium"), ("EN8", "carbon steel"),
            ("4140", "alloy steel"), ("Ti-6Al-4V", "titanium"), ("Inconel 718", "nickel alloy"), ("", "carbon steel"),
        ] {
            assert_eq!(cutting_material(text).name, name, "{text}");
        }
    }

    /// Mean force of six cuts in 6061-T6 measured on a dynamometer (NIST mds2-3023, setups 2 and 3).
    /// The table has to stay on the safe side, but not by more than half.
    #[test]
    fn aluminium_against_measured_cuts() {
        let al = cutting_material("6061-T6");
        // teeth, axial depth mm, engaged angle deg, feed per tooth mm, measured mean side force N
        for (teeth, ap, engaged, fz, measured) in [
            (3.0, 6.35, 60.0, 0.0254, 79.0),
            (3.0, 6.35, 60.0, 0.0762, 169.0),
            (3.0, 6.35, 60.0, 0.1524, 258.0),
            (8.0, 0.762, 180.0, 0.0254, 55.0),
            (8.0, 0.762, 180.0, 0.0508, 103.0),
            (8.0, 0.762, 180.0, 0.0889, 156.0),
        ] {
            let n = 2000;
            let (mut normal, mut feed) = (0.0, 0.0);
            for i in 0..n {
                let a = f64::to_radians(engaged) * (i as f64 + 0.5) / n as f64;
                let h = fz * a.sin();
                let (ft, fr) = (al.kc(h) * ap * h, 0.4 * al.kc(h) * ap * h);
                normal += ft * a.sin() + fr * a.cos();
                feed += -ft * a.cos() + fr * a.sin();
            }
            let share = teeth * engaged / 360.0 / n as f64;
            let ratio = f64::hypot(normal, feed) * share / measured;
            assert!((1.0..=1.5).contains(&ratio), "fz {fz}: {ratio:.2}");
        }
    }

    /// Orthogonal dry cuts, uncoated carbide, mean of the "ok" tests (ETH, arXiv 2209.04197, tables B.14 and
    /// B.15; up to 75 m/min): chip thickness mm, measured kc N/mm².
    #[test]
    fn steel_and_titanium_against_measured_cuts() {
        for (grade, low, high, cuts) in [
            ("Ck45 carbon steel", 0.9, 1.3, [(0.01, 4259.0), (0.02, 3632.0), (0.06, 2898.0), (0.1, 2972.0), (0.2, 2802.0)]),
            ("Ti-6Al-4V", 0.75, 1.2, [(0.01, 5172.0), (0.02, 3479.0), (0.06, 2409.0), (0.1, 2112.0), (0.2, 1760.0)]),
        ] {
            let m = cutting_material(grade);
            for (h, measured) in cuts {
                let ratio = m.kc(h) / measured;
                assert!((low..=high).contains(&ratio), "{grade} h {h}: {ratio:.2}");
            }
        }
    }

    /// Dry turning of AISI 304 with a coated insert (0.8 mm nose, 75° edge) on a Kistler 9121: IJIEC 6 (2015)
    /// 539-552, table 2. Speed m/min, feed mm/rev, depth mm, measured main force N. The slow cuts (as in
    /// milling 304) take the most force; faster ones less than the table.
    #[test]
    fn stainless_304_against_measured_cuts() {
        let m = cutting_material("SUS304");
        for (speed, f, a, measured) in [
            (60, 0.08, 0.25, 94.93), (60, 0.12, 0.50, 208.21), (60, 0.16, 0.75, 346.12), (60, 0.20, 1.00, 540.18),
            (90, 0.08, 0.50, 132.57), (90, 0.12, 0.25, 86.01), (90, 0.16, 1.00, 390.61), (90, 0.20, 0.75, 381.56),
            (150, 0.08, 1.00, 199.55), (150, 0.12, 0.75, 213.09), (150, 0.16, 0.50, 191.24), (150, 0.20, 0.25, 109.13),
        ] {
            // length of the edge in the cut: round nose, then the straight edge
            let (r, edge) = (0.8, f64::to_radians(75.0));
            let nose = r * (1.0 - edge.cos());
            let b = if a <= nose { r * f64::acos(1.0 - a / r) } else { r * edge + (a - nose) / edge.sin() };
            let ratio = m.kc(a * f / b) * a * f / measured;
            let high = if speed <= 60 { 1.2 } else { 1.6 };
            assert!((0.85..=high).contains(&ratio), "{speed} m/min f {f} a {a}: {ratio:.2}");
        }
    }
}
