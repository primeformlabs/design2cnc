//! A line through a hole is not covered, also when both its ends lie on the edge of the hole.
//! (A roughing row crossed a raised pad because of this.)

use d2cnc_shapely::{Cap, Geometry, Join};

fn arc(cx: f64, cy: f64, r: f64, from: f64) -> Vec<(f64, f64)> {
    (0..=30).map(|i| (from + 3.0 * i as f64).to_radians()).map(|a| (cx + r * a.cos(), cy + r * a.sin())).collect()
}

#[test]
fn a_chord_across_a_hole_is_not_covered() {
    let mut pad = arc(30.0, 20.0, 10.0, 0.0);
    pad.extend(arc(-30.0, 20.0, 10.0, 90.0));
    pad.extend(arc(-30.0, -20.0, 10.0, 180.0));
    pad.extend(arc(30.0, -20.0, 10.0, 270.0));
    let pad = Geometry::polygon(&pad, &[]).unwrap();
    let sheet = Geometry::polygon(&[(-58.0, -48.0), (58.0, -48.0), (58.0, 48.0), (-58.0, 48.0)], &[]).unwrap();
    let mut wrong = vec![];
    for quad in [3, 8, 32, 64] {
        let open = sheet.difference(&pad.buffer(8.001, quad, Cap::Round, Join::Round, 5.0).unwrap()).unwrap();
        for i in 0..75 {
            let y = -37.0 + i as f64;
            let row = Geometry::line_string(&[(-58.0, y), (58.0, y)]).unwrap().intersection(&open).unwrap();
            let xs: Vec<f64> = row.geoms().unwrap().iter().flat_map(|g| g.coords().unwrap()).map(|c| c.0).collect();
            let l = xs.iter().copied().filter(|x| *x < 0.0).fold(f64::MIN, f64::max);
            let r = xs.iter().copied().filter(|x| *x > 0.0).fold(f64::MAX, f64::min);
            for (a, b) in [((l, y), (r, y)), ((r, y), (l, y))] {
                if open.covers(&Geometry::line_string(&[a, b]).unwrap()).unwrap() {
                    wrong.push((quad, y));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{} chords through the pad called covered: {wrong:?}", wrong.len());
}

#[test]
fn lines_beside_the_hole_and_along_its_edge_are_covered() {
    let hole = vec![(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)];
    let open = Geometry::polygon(&[(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)], &[hole]).unwrap();
    for line in [
        vec![(-20.0, 0.0), (-10.0, 0.0)],
        vec![(-15.0, -10.0), (15.0, -10.0)],                 // along the edge of the hole
        vec![(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0)],   // along the outside
        vec![(-20.0, 0.0), (0.0, -20.0)],                    // past the corner of the hole
    ] {
        assert!(open.covers(&Geometry::line_string(&line).unwrap()).unwrap(), "{line:?}");
    }
    assert!(!open.covers(&Geometry::line_string(&[(-10.0, 0.0), (10.0, 0.0)]).unwrap()).unwrap());
    assert!(!open.covers(&Geometry::line_string(&[(-15.0, 0.0), (25.0, 0.0)]).unwrap()).unwrap());
}

/// The outline of the pad in examples/arc_flip_check, offset by the 8 mm cutter, and the row that cut the pad.
/// The ends of the row are computed on the outline, as the row planner does.
#[test]
fn a_row_with_its_ends_on_the_outline_is_not_covered() {
    let (a, b) = ((-39.67693495750427, -35.17700803279877), (-39.24243497848511, -35.44540798664093));
    let hole = vec![a, b, (-b.0, b.1), (-a.0, a.1), (48.0, 0.0), (-a.0, 40.0), (a.0, 40.0), (-48.0, 0.0)];
    let open = Geometry::polygon(&[(-58.0, -48.0), (58.0, -48.0), (58.0, 48.0), (-58.0, 48.0)], &[hole]).unwrap();
    let mut wrong = 0;
    for i in 1..200 {
        let y = a.1 + (b.1 - a.1) * i as f64 / 200.0;
        let x = a.0 + (y - a.1) / (b.1 - a.1) * (b.0 - a.0);
        for (l, r) in [((x, y), (-x, y)), ((-x, y), (x, y))] {
            let row = Geometry::line_string(&[l, r]).unwrap();
            wrong += (open.covers(&row).unwrap() || open.contains(&row).unwrap() || row.within(&open).unwrap()) as i32;
        }
    }
    assert_eq!(wrong, 0);
}
