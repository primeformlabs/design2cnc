use sc_py::PyFloat;

pub const RADIAL_ALLOWANCE_MM: f64 = 2.0;
pub const DEFAULT_BAR_DIAMETERS_MM: &[f64] = &[
    10.0, 12.0, 16.0, 20.0, 25.0, 32.0, 40.0, 50.0, 63.0, 75.0, 80.0, 90.0, 100.0, 110.0, 125.0,
    150.0, 200.0,
];

// py: lathe_cam/bar_stock.py::required_bar_diameter @ f97515256898
pub fn required_bar_diameter(part_diameter_mm: f64, radial_allowance_mm: f64) -> f64 {
    part_diameter_mm + 2.0 * radial_allowance_mm
}

// py: lathe_cam/bar_stock.py::listed_bar_diameters @ 9555f17750e5
pub fn listed_bar_diameters(available: Option<&[f64]>) -> Vec<f64> {
    let values = available.unwrap_or(DEFAULT_BAR_DIAMETERS_MM);
    let mut out: Vec<f64> = values
        .iter()
        .copied()
        .filter(|d| d.is_finite() && *d > 0.0)
        .collect();
    out.sort_by_key(|&d| PyFloat(d));
    out
}

// py: lathe_cam/bar_stock.py::select_bar_diameter @ a7024a9a85c5
pub fn select_bar_diameter(required_mm: f64, available: Option<&[f64]>) -> Option<f64> {
    listed_bar_diameters(available)
        .into_iter()
        .find(|&d| d + 1e-6 >= required_mm)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_bar_diameters_cover_standard_metric_shop_range() {
        assert_eq!(
            DEFAULT_BAR_DIAMETERS_MM,
            &[
                10.0, 12.0, 16.0, 20.0, 25.0, 32.0, 40.0, 50.0, 63.0, 75.0, 80.0, 90.0, 100.0,
                110.0, 125.0, 150.0, 200.0,
            ]
        );
        // Small precision bars
        assert_eq!(select_bar_diameter(9.5, None), Some(10.0));
        assert_eq!(select_bar_diameter(12.0, None), Some(12.0));
        // Previously blocked >63 mm standard metric bars
        assert_eq!(select_bar_diameter(64.0, None), Some(75.0));
        assert_eq!(select_bar_diameter(66.4, None), Some(75.0));
        assert_eq!(select_bar_diameter(88.0, None), Some(90.0));
        assert_eq!(select_bar_diameter(199.0, None), Some(200.0));
        assert_eq!(select_bar_diameter(200.5, None), None);
    }

    #[test]
    fn explicit_shop_bar_override_is_preserved() {
        let shop_bars = [20.0, 25.0, 32.0, 40.0, 50.0, 63.0];
        assert_eq!(select_bar_diameter(64.0, Some(&shop_bars)), None);
        assert_eq!(select_bar_diameter(50.0, Some(&shop_bars)), Some(50.0));
    }
}
