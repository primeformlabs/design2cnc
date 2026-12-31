//! Forces at each single contact of a clamped part.
//!
//! The four checks in [`crate::clearnc_holding`] add the clamps together. Here every contact has
//! its own force: each clamp presses on top (and holds sideways by friction), the table presses back
//! under each clamp and at the corners of the part. A linear program looks for forces that balance
//! the cut, with friction inside its cone (a sixteen-sided one, on the safe side). As in the
//! screw-theory / LP work on fixtures (Chou 1989, Trappey & Liu 1992, Wu 1995).

/// One clamp: where it presses and how hard it can (N).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Press {
    pub x: f64,
    pub y: f64,
    pub force_n: f64,
}

/// The cut at one moment and the part it acts on. Work coordinates in mm, forces in N, the spindle
/// torque in N·m.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Case {
    pub force: [f64; 3],
    pub torque_nm: f64,
    pub at: [f64; 3],
    pub bounds: [f64; 4],
    pub bottom: f64,
    pub top: f64,
    pub weight_n: f64,
    pub cg: (f64, f64),
}

const SIDES: usize = 16;
/// Moments are taken in kN·dm, so that rows and columns are of the same size.
const DM: f64 = 0.01;

/// Force and moment about the origin of a unit force `f` at `p`.
fn wrench(p: [f64; 3], f: [f64; 3]) -> [f64; 6] {
    let r = [p[0] * DM, p[1] * DM, p[2] * DM];
    [f[0], f[1], f[2], r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]]
}

struct Rows {
    /// Columns of the contact forces: wrench, and the clamp or support they belong to.
    a: Vec<Vec<f64>>,
    b: Vec<f64>,
}

/// Equality rows (6 of balance, then friction and force limits with their slacks) for the columns
/// `[clamp forces][clamp friction][support forces][support friction]`, plus extra columns.
fn columns(clamps: &[Press], c: &Case, mu: f64) -> (Vec<[f64; 6]>, Vec<(usize, f64)>, usize) {
    // column wrenches; per column (cone row, coefficient); number of cone rows
    let mut cols = vec![];
    let mut cone = vec![];
    let ring = |p: [f64; 3], row: usize, cols: &mut Vec<[f64; 6]>, cone: &mut Vec<(usize, f64)>| {
        for k in 0..SIDES {
            let t = std::f64::consts::TAU * k as f64 / SIDES as f64;
            cols.push(wrench(p, [t.cos(), t.sin(), 0.0]));
            cone.push((row, 1.0));
        }
    };
    let mid = [(c.bounds[0] + c.bounds[1]) / 2.0, (c.bounds[2] + c.bounds[3]) / 2.0];
    for (i, k) in clamps.iter().enumerate() {
        cols.push(wrench([k.x - mid[0], k.y - mid[1], c.top - c.bottom], [0.0, 0.0, -1.0]));
        cone.push((i, -mu));
    }
    for (i, k) in clamps.iter().enumerate() {
        ring([k.x - mid[0], k.y - mid[1], c.top - c.bottom], i, &mut cols, &mut cone);
    }
    let mut rows = clamps.len();
    let b = c.bounds;
    let under = clamps.iter().map(|k| (k.x.clamp(b[0], b[1]), k.y.clamp(b[2], b[3])));
    for (x, y) in under.chain([(b[0], b[2]), (b[1], b[2]), (b[1], b[3]), (b[0], b[3])]) {
        let p = [x - mid[0], y - mid[1], 0.0];
        cols.push(wrench(p, [0.0, 0.0, 1.0]));
        cone.push((rows, -mu));
        ring(p, rows, &mut cols, &mut cone);
        rows += 1;
    }
    (cols, cone, rows)
}

fn load(c: &Case) -> ([f64; 6], [f64; 6]) {
    let mid = [(c.bounds[0] + c.bounds[1]) / 2.0, (c.bounds[2] + c.bounds[3]) / 2.0];
    let at = [c.at[0] - mid[0], c.at[1] - mid[1], c.at[2] - c.bottom];
    let mut cut = wrench(at, [c.force[0] / 1000.0, c.force[1] / 1000.0, c.force[2] / 1000.0]);
    cut[5] += c.torque_nm / 1000.0 * 10.0;
    let weight = wrench([c.cg.0 - mid[0], c.cg.1 - mid[1], 0.0], [0.0, 0.0, -c.weight_n / 1000.0]);
    (cut, weight)
}

/// How many times the cut the clamps at their full force can hold.
pub(crate) fn load_factor(clamps: &[Press], c: &Case, mu: f64) -> f64 {
    const MOST: f64 = 1000.0;
    let (cols, cone, cones) = columns(clamps, c, mu);
    let (cut, weight) = load(c);
    let n = clamps.len();
    // the clamp forces are given: only the other columns and the factor are free
    let free = cols.len() - n;
    let width = free + 1 + cones + 1;
    let mut r = Rows { a: vec![], b: vec![] };
    for k in 0..6 {
        let mut row = vec![0.0; width];
        for j in 0..free {
            row[j] = cols[n + j][k];
        }
        row[free] = cut[k];
        r.a.push(row);
        r.b.push(-weight[k] - (0..n).map(|i| cols[i][k] * clamps[i].force_n / 1000.0).sum::<f64>());
    }
    for q in 0..cones {
        let mut row = vec![0.0; width];
        for j in 0..free {
            if cone[n + j].0 == q {
                row[j] = cone[n + j].1;
            }
        }
        row[free + 1 + q] = 1.0;
        r.a.push(row);
        r.b.push(if q < n { mu * clamps[q].force_n / 1000.0 } else { 0.0 });
    }
    let mut row = vec![0.0; width];
    row[free] = 1.0;
    row[width - 1] = 1.0;
    r.a.push(row);
    r.b.push(MOST);
    let mut cost = vec![0.0; width];
    cost[free] = -1.0;
    minimise(r, &cost).map_or(0.0, |x| x[free])
}

/// The clamp forces (N) that hold `sf` times the cut with the largest one as small as possible, and
/// no clamp tighter than it has to be. `None` when no force holds the part.
pub(crate) fn least_forces(clamps: &[Press], c: &Case, mu: f64, sf: f64) -> Option<Vec<f64>> {
    let (cols, cone, cones) = columns(clamps, c, mu);
    let (cut, weight) = load(c);
    let n = clamps.len();
    if n == 0 {
        return None;
    }
    // columns, largest force, slack of the cones, slack of "force <= largest"
    let (m, top) = (cols.len(), cols.len());
    let width = m + 1 + cones + n;
    let mut r = Rows { a: vec![], b: vec![] };
    for k in 0..6 {
        let mut row = vec![0.0; width];
        for j in 0..m {
            row[j] = cols[j][k];
        }
        r.a.push(row);
        r.b.push(-weight[k] - sf * cut[k]);
    }
    for q in 0..cones {
        let mut row = vec![0.0; width];
        for j in 0..m {
            if cone[j].0 == q {
                row[j] = cone[j].1;
            }
        }
        row[m + 1 + q] = 1.0;
        r.a.push(row);
        r.b.push(0.0);
    }
    for i in 0..n {
        let mut row = vec![0.0; width];
        row[i] = 1.0;
        row[top] = -1.0;
        row[m + 1 + cones + i] = 1.0;
        r.a.push(row);
        r.b.push(0.0);
    }
    let mut cost = vec![0.0; width];
    cost[top] = 1.0;
    for i in 0..n {
        cost[i] = 0.01 / n as f64;
    }
    minimise(r, &cost).map(|x| x[..n].iter().map(|f| f * 1000.0).collect())
}

/// `min cost·x` with `a x = b`, `x >= 0`: two-phase simplex on a dense table.
fn minimise(mut r: Rows, cost: &[f64]) -> Option<Vec<f64>> {
    const EPS: f64 = 1e-9;
    let (m, n) = (r.b.len(), cost.len());
    // artificial columns n..n+m start in the basis
    for i in 0..m {
        if r.b[i] < 0.0 {
            r.b[i] = -r.b[i];
            r.a[i].iter_mut().for_each(|v| *v = -*v);
        }
        r.a[i].resize(n + m, 0.0);
        r.a[i][n + i] = 1.0;
    }
    let mut basis: Vec<usize> = (n..n + m).collect();
    for phase in 0..2 {
        let c = |j: usize| if phase == 0 { (j >= n) as u8 as f64 } else if j < n { cost[j] } else { 0.0 };
        let mut z: Vec<f64> = (0..n + m).map(|j| c(j) - (0..m).map(|i| c(basis[i]) * r.a[i][j]).sum::<f64>()).collect();
        let mut done = false;
        for step in 0..20_000 {
            // steepest column first; after a while the first one, which cannot cycle
            let free = (0..n).filter(|j| z[*j] < -EPS);
            let pick = if step < 2000 { free.min_by(|a, b| z[*a].total_cmp(&z[*b])) } else { free.into_iter().next() };
            let Some(j) = pick else {
                done = true;
                break;
            };
            let mut out: Option<(usize, f64)> = None;
            for i in 0..m {
                // an artificial column left in the basis at zero must not grow again
                if phase == 1 && basis[i] >= n && r.a[i][j].abs() > EPS {
                    out = Some((i, 0.0));
                    break;
                }
                if r.a[i][j] > EPS {
                    let t = r.b[i] / r.a[i][j];
                    if out.map_or(true, |(k, s)| t < s - 1e-12 || (t <= s + 1e-12 && basis[i] < basis[k])) {
                        out = Some((i, t));
                    }
                }
            }
            let (i, _) = out?; // unbounded
            let v = r.a[i][j];
            r.a[i].iter_mut().for_each(|x| *x /= v);
            r.b[i] /= v;
            let (pivot, at) = (r.a[i].clone(), r.b[i]);
            for k in 0..m {
                let f = r.a[k][j];
                if k != i && f != 0.0 {
                    r.a[k].iter_mut().zip(&pivot).for_each(|(x, p)| *x -= f * p);
                    r.b[k] = (r.b[k] - f * at).max(0.0);
                }
            }
            let f = z[j];
            z.iter_mut().zip(&pivot).for_each(|(x, p)| *x -= f * p);
            basis[i] = j;
        }
        if !done {
            return None;
        }
        if phase == 0 && (0..m).any(|i| basis[i] >= n && r.b[i] > 1e-7) {
            return None;
        }
    }
    let mut x = vec![0.0; n];
    for i in 0..m {
        if basis[i] < n {
            x[basis[i]] = r.b[i];
        }
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU: f64 = 0.15;

    fn plate(force: [f64; 3], at: [f64; 3]) -> Case {
        Case { force, torque_nm: 0.0, at, bounds: [-100.0, 100.0, -50.0, 50.0], bottom: 0.0, top: 20.0, weight_n: 0.0, cg: (0.0, 0.0) }
    }

    fn at(x: f64, y: f64) -> Press {
        Press { x, y, force_n: 10_000.0 }
    }

    /// Low side force at the middle of two equal clamps: friction above and below, 2 mu F each.
    #[test]
    fn a_push_between_two_clamps_is_held_by_friction_on_both_faces() {
        let c = plate([1000.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let k = load_factor(&[at(0.0, 40.0), at(0.0, -40.0)], &c, MU);
        assert!((k - 6.0).abs() < 0.01, "{k}"); // 2 * 0.15 * 20 kN = 6 kN
        let f = least_forces(&[at(0.0, 40.0), at(0.0, -40.0)], &c, MU, 2.5).unwrap();
        assert!(f.iter().all(|f| (f - 2500.0 / 0.6).abs() < 5.0), "{f:?}");
    }

    /// A push near one end needs more from the clamp there than from the one at the other end.
    #[test]
    fn a_push_near_one_clamp_loads_that_clamp_more() {
        let c = plate([0.0, 1000.0, 0.0], [80.0, 0.0, 0.0]);
        let (l, r) = (load_factor(&[at(80.0, 0.0)], &c, MU), load_factor(&[at(-80.0, 0.0)], &c, MU));
        assert!(l > 2.0 * r, "{l} {r}");
        let two = [Press { force_n: 2000.0, ..at(-80.0, 0.0) }, at(80.0, 0.0)];
        let other = [at(-80.0, 0.0), Press { force_n: 2000.0, ..at(80.0, 0.0) }];
        assert!(load_factor(&two, &c, MU) > load_factor(&other, &c, MU));
    }

    /// Lift outside a single clamp: it turns the part over the far edge; lever 180 mm against 100 mm,
    /// less the couple of the friction above and below (0.15 * 777 N * 20 mm).
    #[test]
    fn lift_far_from_the_clamp_needs_more_than_the_lift() {
        let c = plate([0.0, 0.0, 1000.0], [80.0, 0.0, 20.0]);
        let f = least_forces(&[at(0.0, 0.0)], &c, MU, 1.0).unwrap();
        assert!((f[0] - 1776.7).abs() < 1.0, "{f:?}");
    }

    #[test]
    fn no_clamp_holds_nothing_and_weight_alone_holds_a_little() {
        let mut c = plate([1000.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        assert_eq!(load_factor(&[], &c, MU), 0.0);
        assert!(least_forces(&[], &c, MU, 1.0).is_none());
        c.weight_n = 1000.0;
        assert!((load_factor(&[], &c, MU) - 0.15).abs() < 1e-3);
    }

    /// Pure twist: two clamps 160 mm apart. Friction at 80 mm above; below, the table can press at the
    /// corners too (112 mm), so between 480 and 240 + 335 N·m.
    #[test]
    fn a_twist_is_held_by_the_distance_between_the_clamps() {
        let mut c = plate([0.0; 3], [0.0; 3]);
        c.torque_nm = 100.0;
        let k = load_factor(&[at(80.0, 0.0), at(-80.0, 0.0)], &c, MU);
        assert!((4.8..5.76).contains(&k), "{k}");
    }

    /// Twelve random cases against an independent solution (scipy HiGHS, friction cones of 32 sides).
    /// Sixteen sides may be up to 2 % lower, never higher.
    #[test]
    fn agrees_with_an_independent_solver() {
        let cases: [(&[(f64, f64, f64)], [f64; 3], f64, [f64; 3], f64); 12] = [
            (&[(81.1, 45.0, 3442.0), (80.8, -45.0, 6233.0), (59.0, -45.0, 6092.0)], [89.0, -850.0, 456.0], 0.8, [-30.6, 26.0, 6.1], 1.9486),
            (&[(-65.9, -45.0, 6031.0)], [-534.0, -428.0, 451.0], -4.4, [-2.7, 43.3, 19.2], 0.9172),
            (&[(7.4, 45.0, 4769.0)], [-611.0, 846.0, 29.0], -7.7, [22.2, 24.9, 12.3], 1.3506),
            (&[(-82.9, 45.0, 7286.0), (-7.3, -45.0, 8413.0), (63.5, -45.0, 7929.0), (-43.2, -45.0, 7095.0)], [20.0, 455.0, -634.0], 6.4, [33.0, 25.8, 3.8], 18.7731),
            (&[(54.4, -45.0, 2816.0), (63.9, -45.0, 10613.0), (67.8, -45.0, 4740.0), (-88.7, -45.0, 8457.0), (39.6, -45.0, 4819.0)], [-513.0, 251.0, 549.0], 9.3, [-62.9, -1.6, 17.9], 8.7932),
            (&[(-13.9, 45.0, 2245.0), (31.2, 45.0, 11191.0), (58.8, -45.0, 8604.0), (-45.8, 45.0, 9685.0), (-51.9, 45.0, 2627.0)], [586.0, -604.0, -225.0], -3.7, [34.4, -28.9, 7.9], 12.6039),
            (&[(-89.0, 45.0, 6212.0), (-70.9, -45.0, 8332.0), (-21.5, -45.0, 8539.0), (-12.4, 45.0, 10673.0), (23.8, -45.0, 5418.0)], [79.0, -547.0, 893.0], -5.1, [-43.8, -38.4, 5.2], 16.9391),
            (&[(47.4, -45.0, 3287.0), (-22.3, 45.0, 6209.0), (29.7, 45.0, 7865.0), (61.1, -45.0, 9265.0), (-24.3, -45.0, 5677.0)], [-702.0, -534.0, -389.0], -3.7, [-33.7, 6.9, 19.4], 10.4613),
            (&[(49.4, -45.0, 9593.0), (17.5, 45.0, 11177.0), (34.1, -45.0, 2771.0)], [-21.0, -517.0, -661.0], 0.1, [51.3, -18.4, 15.4], 16.0392),
            (&[(4.6, 45.0, 11650.0), (-17.7, -45.0, 4952.0), (62.5, 45.0, 9336.0)], [-562.0, -194.0, -483.0], 6.8, [-19.8, 42.7, 12.5], 13.4240),
            (&[(34.9, 45.0, 5090.0)], [-188.0, 794.0, -538.0], 9.8, [46.5, -12.6, 12.8], 2.0046),
            (&[(-21.4, -45.0, 7038.0), (-87.0, -45.0, 6936.0), (84.9, 45.0, 9482.0)], [-103.0, -523.0, 729.0], -9.7, [-35.4, 44.9, 5.2], 9.6484),
        ];
        for (k, (clamps, force, torque_nm, p, expected)) in cases.iter().enumerate() {
            let c = Case { torque_nm: *torque_nm, weight_n: 30.0, ..plate(*force, *p) };
            let press: Vec<Press> = clamps.iter().map(|&(x, y, force_n)| Press { x, y, force_n }).collect();
            let got = load_factor(&press, &c, MU);
            assert!((0.98 * expected - 0.001..=expected * 1.001 + 0.001).contains(&got), "case {k}: {got} against {expected}");
        }
    }
}
