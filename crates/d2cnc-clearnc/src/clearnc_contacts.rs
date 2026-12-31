//! Forces at each single contact of a clamped part.
//!
//! For a vise the contacts are the corners of both jaw faces and the parallels; for dowel pins the
//! pins, the table and the hold-down clamps.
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

/// What sets the force across one contact.
#[derive(Clone, Copy, Debug, PartialEq)]
enum By {
    /// The clamp with this index: the forces of its contacts add up to the clamp force.
    Clamp(usize),
    /// Presses back as hard as needed (table, parallels, fixed jaw).
    Support,
    /// Dowel pin: any side force up to this limit (N).
    Pin(f64),
}

#[derive(Clone, Copy, Debug)]
struct Contact {
    p: [f64; 3],
    /// Direction of the force on the part (not used for a pin).
    push: [f64; 3],
    by: By,
}

/// Everything that touches the part, and the force of each clamp (N).
#[derive(Clone, Debug)]
pub(crate) struct Grip {
    contacts: Vec<Contact>,
    clamps: Vec<f64>,
    /// Pins take the side force before friction can: friction is then not counted.
    friction: bool,
}

const UP: [f64; 3] = [0.0, 0.0, 1.0];

fn corners(b: [f64; 4]) -> [(f64, f64); 4] {
    [(b[0], b[2]), (b[1], b[2]), (b[1], b[3]), (b[0], b[3])]
}

/// Clamps on top, table under each clamp and under the corners of the part.
pub(crate) fn strap_grip(clamps: &[Press], c: &Case) -> Grip {
    let b = c.bounds;
    let mut contacts: Vec<Contact> = clamps
        .iter()
        .enumerate()
        .map(|(i, k)| Contact { p: [k.x, k.y, c.top], push: [0.0, 0.0, -1.0], by: By::Clamp(i) })
        .collect();
    let under = clamps.iter().map(|k| (k.x.clamp(b[0], b[1]), k.y.clamp(b[2], b[3])));
    contacts.extend(under.chain(corners(b)).map(|(x, y)| Contact { p: [x, y, c.bottom], push: UP, by: By::Support }));
    Grip { contacts, clamps: clamps.iter().map(|k| k.force_n).collect(), friction: true }
}

/// Jaws that close along Y on `x` by `z` of the part, the part on parallels between them. The moving
/// jaw presses with the vise force, spread over its face as the cut asks; the fixed jaw presses back.
pub(crate) fn vise_grip(force_n: f64, x: (f64, f64), y: (f64, f64), z: (f64, f64), fixed_at_high_y: bool) -> Grip {
    let mut contacts = vec![];
    for (at, dir, fixed) in [(y.0, 1.0, !fixed_at_high_y), (y.1, -1.0, fixed_at_high_y)] {
        for (px, pz) in corners([x.0, x.1, z.0, z.1]) {
            contacts.push(Contact { p: [px, at, pz], push: [0.0, dir, 0.0], by: if fixed { By::Support } else { By::Clamp(0) } });
        }
    }
    for (px, py) in corners([x.0, x.1, y.0, y.1]) {
        contacts.push(Contact { p: [px, py, z.0], push: UP, by: By::Support });
    }
    Grip { contacts, clamps: vec![force_n], friction: true }
}

/// Dowel pins (x, y, height of the force, limit in N) that take all side force, with the clamps that
/// hold the part down on them.
pub(crate) fn pin_grip(pins: &[(f64, f64, f64, f64)], clamps: &[Press], c: &Case) -> Grip {
    let mut g = strap_grip(clamps, c);
    g.friction = false;
    g.contacts.extend(pins.iter().map(|&(x, y, z, cap)| Contact { p: [x, y, z], push: UP, by: By::Pin(cap) }));
    g
}

struct Rows {
    a: Vec<Vec<f64>>,
    b: Vec<f64>,
}

/// One column per force that can act at the contacts.
struct Column {
    wrench: [f64; 6],
    /// Row of the friction cone or pin limit, and the coefficient there.
    cone: Option<(usize, f64)>,
    /// The clamp whose force this is part of.
    clamp: Option<usize>,
}

/// The columns, and the right side of each cone / pin row (kN).
fn columns(g: &Grip, c: &Case, mu: f64) -> (Vec<Column>, Vec<f64>) {
    let mid = [(c.bounds[0] + c.bounds[1]) / 2.0, (c.bounds[2] + c.bounds[3]) / 2.0];
    let (mut cols, mut limits) = (vec![], vec![]);
    for k in &g.contacts {
        let p = [k.p[0] - mid[0], k.p[1] - mid[1], k.p[2] - c.bottom];
        let row = limits.len();
        let pin = matches!(k.by, By::Pin(_));
        let rubs = pin || (g.friction && mu > 0.0);
        if !pin {
            let clamp = if let By::Clamp(i) = k.by { Some(i) } else { None };
            cols.push(Column { wrench: wrench(p, k.push), cone: rubs.then_some((row, -mu)), clamp });
        }
        if rubs {
            for s in 0..SIDES {
                let (sin, cos) = (std::f64::consts::TAU * s as f64 / SIDES as f64).sin_cos();
                let dir = if k.push[1] != 0.0 { [cos, 0.0, sin] } else { [cos, sin, 0.0] };
                cols.push(Column { wrench: wrench(p, dir), cone: Some((row, 1.0)), clamp: None });
            }
            limits.push(if let By::Pin(cap) = k.by { cap / 1000.0 } else { 0.0 });
        }
    }
    (cols, limits)
}

/// The rows of balance, of the cones, and of the sum of each clamp, over `width` unknowns with the
/// slacks of the cones from `slack` on.
fn rows(cols: &[Column], limits: &[f64], clamps: usize, width: usize, slack: usize) -> Rows {
    let mut r = Rows { a: vec![], b: vec![] };
    for k in 0..6 {
        let mut row = vec![0.0; width];
        for (j, col) in cols.iter().enumerate() {
            row[j] = col.wrench[k];
        }
        r.a.push(row);
        r.b.push(0.0);
    }
    for (q, limit) in limits.iter().enumerate() {
        let mut row = vec![0.0; width];
        for (j, col) in cols.iter().enumerate() {
            if let Some((_, v)) = col.cone.filter(|x| x.0 == q) {
                row[j] = v;
            }
        }
        row[slack + q] = 1.0;
        r.a.push(row);
        r.b.push(*limit);
    }
    for i in 0..clamps {
        r.a.push((0..width).map(|j| if j < cols.len() && cols[j].clamp == Some(i) { 1.0 } else { 0.0 }).collect());
        r.b.push(0.0);
    }
    r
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
pub(crate) fn load_factor(g: &Grip, c: &Case, mu: f64) -> f64 {
    const MOST: f64 = 1000.0;
    let (cols, limits) = columns(g, c, mu);
    let (cut, weight) = load(c);
    // forces, factor, slacks of the cones, slack of the largest factor
    let m = cols.len();
    let width = m + 1 + limits.len() + 1;
    let mut r = rows(&cols, &limits, g.clamps.len(), width, m + 1);
    for k in 0..6 {
        r.a[k][m] = cut[k];
        r.b[k] = -weight[k];
    }
    for (i, f) in g.clamps.iter().enumerate() {
        r.b[6 + limits.len() + i] = f / 1000.0;
    }
    let mut row = vec![0.0; width];
    row[m] = 1.0;
    row[width - 1] = 1.0;
    r.a.push(row);
    r.b.push(MOST);
    let mut cost = vec![0.0; width];
    cost[m] = -1.0;
    minimise(r, &cost).map_or(0.0, |x| x[m])
}

/// The clamp forces (N) that hold `sf` times the cut with the largest one as small as possible, and
/// no clamp tighter than it has to be. `None` when no force holds the part.
pub(crate) fn least_forces(g: &Grip, c: &Case, mu: f64, sf: f64) -> Option<Vec<f64>> {
    let (cols, limits) = columns(g, c, mu);
    let (cut, weight) = load(c);
    let n = g.clamps.len();
    if n == 0 {
        return None;
    }
    // forces, clamp forces, largest of them, slacks of the cones, slacks of "force <= largest"
    let m = cols.len();
    let top = m + n;
    let width = top + 1 + limits.len() + n;
    let mut r = rows(&cols, &limits, n, width, top + 1);
    for k in 0..6 {
        r.b[k] = -weight[k] - sf * cut[k];
    }
    for i in 0..n {
        r.a[6 + limits.len() + i][m + i] = -1.0;
        let mut row = vec![0.0; width];
        row[m + i] = 1.0;
        row[top] = -1.0;
        row[top + 1 + limits.len() + i] = 1.0;
        r.a.push(row);
        r.b.push(0.0);
    }
    let mut cost = vec![0.0; width];
    cost[top] = 1.0;
    for i in 0..n {
        cost[m + i] = 0.01 / n as f64;
    }
    minimise(r, &cost).map(|x| x[m..m + n].iter().map(|f| f * 1000.0).collect())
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
        let k = load_factor(&strap_grip(&[at(0.0, 40.0), at(0.0, -40.0)], &c), &c, MU);
        assert!((k - 6.0).abs() < 0.01, "{k}"); // 2 * 0.15 * 20 kN = 6 kN
        let f = least_forces(&strap_grip(&[at(0.0, 40.0), at(0.0, -40.0)], &c), &c, MU, 2.5).unwrap();
        assert!(f.iter().all(|f| (f - 2500.0 / 0.6).abs() < 5.0), "{f:?}");
    }

    /// A push near one end needs more from the clamp there than from the one at the other end.
    #[test]
    fn a_push_near_one_clamp_loads_that_clamp_more() {
        let c = plate([0.0, 1000.0, 0.0], [80.0, 0.0, 0.0]);
        let (l, r) = (load_factor(&strap_grip(&[at(80.0, 0.0)], &c), &c, MU), load_factor(&strap_grip(&[at(-80.0, 0.0)], &c), &c, MU));
        assert!(l > 2.0 * r, "{l} {r}");
        let two = [Press { force_n: 2000.0, ..at(-80.0, 0.0) }, at(80.0, 0.0)];
        let other = [at(-80.0, 0.0), Press { force_n: 2000.0, ..at(80.0, 0.0) }];
        assert!(load_factor(&strap_grip(&two, &c), &c, MU) > load_factor(&strap_grip(&other, &c), &c, MU));
    }

    /// Lift outside a single clamp: it turns the part over the far edge; lever 180 mm against 100 mm,
    /// less the couple of the friction above and below (0.15 * 777 N * 20 mm).
    #[test]
    fn lift_far_from_the_clamp_needs_more_than_the_lift() {
        let c = plate([0.0, 0.0, 1000.0], [80.0, 0.0, 20.0]);
        let f = least_forces(&strap_grip(&[at(0.0, 0.0)], &c), &c, MU, 1.0).unwrap();
        assert!((f[0] - 1776.7).abs() < 1.0, "{f:?}");
    }

    #[test]
    fn no_clamp_holds_nothing_and_weight_alone_holds_a_little() {
        let mut c = plate([1000.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        assert_eq!(load_factor(&strap_grip(&[], &c), &c, MU), 0.0);
        assert!(least_forces(&strap_grip(&[], &c), &c, MU, 1.0).is_none());
        c.weight_n = 1000.0;
        assert!((load_factor(&strap_grip(&[], &c), &c, MU) - 0.15).abs() < 1e-3);
    }

    /// Pure twist: two clamps 160 mm apart. Friction at 80 mm above; below, the table can press at the
    /// corners too (112 mm), so between 480 and 240 + 335 N·m.
    #[test]
    fn a_twist_is_held_by_the_distance_between_the_clamps() {
        let mut c = plate([0.0; 3], [0.0; 3]);
        c.torque_nm = 100.0;
        let k = load_factor(&strap_grip(&[at(80.0, 0.0), at(-80.0, 0.0)], &c), &c, MU);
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
            let got = load_factor(&strap_grip(&press, &c), &c, MU);
            assert!((0.98 * expected - 0.001..=expected * 1.001 + 0.001).contains(&got), "case {k}: {got} against {expected}");
        }
    }

    fn vise(force_n: f64) -> Grip {
        vise_grip(force_n, (-75.0, 75.0), (-50.0, 50.0), (0.0, 20.0), true)
    }

    /// 20 kN vise: 2 mu N = 6 kN along the jaws and upward (weight zero).
    #[test]
    fn a_vise_holds_by_friction_along_the_jaws_and_upward() {
        for force in [[1000.0, 0.0, 0.0], [0.0, 0.0, 1000.0]] {
            let c = plate(force, [0.0, 0.0, 10.0]);
            let k = load_factor(&vise(20_000.0), &c, MU);
            assert!((k - 6.0).abs() < 0.05, "{force:?} {k}");
            let f = least_forces(&vise(1.0), &c, MU, 2.5).unwrap();
            assert!((f[0] - 2500.0 / 0.3).abs() < 100.0, "{f:?}");
        }
    }

    /// Across the jaws the fixed one stops the part at any force; the moving one gives way at the vise
    /// force (and the little that friction on the parallels adds).
    #[test]
    fn only_the_moving_jaw_gives_way() {
        let push = |fy: f64| load_factor(&vise(20_000.0), &plate([0.0, fy, 0.0], [0.0, 0.0, 10.0]), MU);
        assert!(push(1000.0) > 100.0, "{}", push(1000.0));
        assert!((20.0..21.0).contains(&push(-1000.0)), "{}", push(-1000.0));
    }

    /// High above a shallow grip the vise holds far less than at the jaws.
    #[test]
    fn a_vise_holds_less_high_above_the_jaws() {
        let at = |z: f64| load_factor(&vise(20_000.0), &plate([0.0, 1000.0, 0.0], [0.0, 0.0, z]), MU);
        // moment about the fixed jaw's top edge: 20 kN * 20 mm + 0.15 * 20 kN * 100 mm = 700 N m, lever 80 mm
        assert!((at(100.0) - 700.0 / 80.0).abs() < 0.6, "{}", at(100.0));
    }

    /// Two pins 100 mm apart, 5 kN each: 10 kN sideways, 5 kN * 100 mm of twist, nothing upward.
    #[test]
    fn pins_hold_sideways_and_against_turning_only() {
        let pins = [(-50.0, 0.0, 0.0, 5000.0), (50.0, 0.0, 0.0, 5000.0)];
        let hold = |c: &Case| load_factor(&pin_grip(&pins, &[at(0.0, 0.0)], c), c, MU);
        assert!((hold(&plate([0.0, 1000.0, 0.0], [0.0, 0.0, 0.0])) - 10.0).abs() < 0.01);
        let mut c = plate([0.0; 3], [0.0; 3]);
        c.torque_nm = 100.0;
        assert!((hold(&c) - 5.0).abs() < 0.01);
        let up = plate([0.0, 0.0, 1000.0], [0.0, 0.0, 0.0]);
        assert!((hold(&up) - 10.0).abs() < 0.01);
        assert_eq!(load_factor(&pin_grip(&pins, &[], &up), &up, MU), 0.0);
    }
}
